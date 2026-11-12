//======================================================================
//                      Gimbal[云台控制]
//      驱动相应电机使云台陀螺仪达到RoboControl的Pitch，Yaw目标角度
//======================================================================

#include "Gimbal.h"
#include "Aim.h"
#include "Compensation.h"
#include "Function.h"
#include "INS.h"
#include "Motor_DAMIAO_Driver.h"
#include "Motor_DM_read.h"
#include "Motor_LINGKONG_Driver.h"
#include "Remote_Control.h"
#include "RoboControl.h"
#include "chirp_pid_test.h"
#include "motor_init.h"
#include <math.h>

#if GIMBAL_MOTOR_TEST && LEG_CHIRP_TEST
#error                                                                         \
    "GIMBAL_MOTOR_TEST 要云台任务在跑：先把 Chassis.h 的 LEG_CHIRP_TEST 改成 0"
#endif

#include "FreeRTOS.h"
#include "task.h"

#ifndef NAN
#define NAN (__builtin_nanf(""))
#endif

/*===| 云台控制数据结构体 |===*/
/* 发射机构电机（Fric1/Fric2/Trigger）暂未接入新电机框架的设备表，
   但 Shoot.c 的活动函数（Shoot_Single 等）仍会解引用这三个指针。
   旧工程它们指向真实电机数据；现在指向静态哑数据，保证解引用安全、
   读数恒 0。后续接入发射机构时在 g_motor_devices[] 补设备并改回指针。 */
static Motor_Data_StructTypeDef s_shoot_dummy_data[3];
Gimbal_Control_StructTypeDef Gimbal_Control_Struct = {
    .Yaw = {.dev = &g_motor_devices[MOTOR_IDX_GIMBAL_YAW],
            .mode = JOINT_MODE_CASCADE},
    .Pitch1 = {.dev = &g_motor_devices[MOTOR_IDX_GIMBAL_PITCH1],
               .mode = JOINT_MODE_CASCADE},
    .Pitch2 = {.dev = &g_motor_devices[MOTOR_IDX_GIMBAL_PITCH2],
               .mode = JOINT_MODE_CASCADE},
    .J4 = {.dev = &g_motor_devices[MOTOR_IDX_GIMBAL_J4],
           .mode = JOINT_MODE_CASCADE},
    .J5 =
        {
            .dev = &g_motor_devices[MOTOR_IDX_GIMBAL_J5],
            .mode = JOINT_MODE_CASCADE,
        },
    .J6 = {.dev = &g_motor_devices[MOTOR_IDX_GIMBAL_J6],
           .mode = JOINT_MODE_CASCADE},
    .J7 = {.dev = &g_motor_devices[MOTOR_IDX_GIMBAL_J7],
           .mode = JOINT_MODE_CASCADE},
    .Clap = {.dev = &g_motor_devices[MOTOR_IDX_GIMBAL_CLAP],
             .mode = JOINT_MODE_CASCADE},
    .Fric1 = &s_shoot_dummy_data[0],
    .Fric2 = &s_shoot_dummy_data[1],
    .Trigger = &s_shoot_dummy_data[2],
};
/*===| 重力补偿数据结构体 |===*/
Link_StructTypeDef Gimbal_gravity_Struct[Joint_NUM + 1];

/* 先暂停旧重力补偿的在线应用，仍保留 gravity_calc/Torque_Conversion 的
   计算结果供调试器和日志观察。需要恢复时只改这个变量，建议在停机或
   安全姿态下切换，避免给电机指令造成阶跃。 */
volatile uint8_t Gimbal_Gravity_Feedforward_Enabled = 0U;

static inline float Gimbal_Gravity_Feedforward(uint8_t joint_index) {
  if (Gimbal_Gravity_Feedforward_Enabled == 0U || joint_index >= Joint_NUM)
    return 0.0f;
  return Gimbal_gravity_Struct[joint_index].Joint_torque_output;
}

/*===| 旧 PID 参数换算到具体型号（Motor_DMAIAO_Type.h 的 MOTOR_DM_DJI_K_X）|===
 *      PID_Init 里仍写旧工程整定的数，乘上换算系数后输出和用 DM_DJI 时一致：
 *        速度环输出从 ±16384 原始值改成 N·m：全部参数 × KT
 *        速度读数比例变了的关节（Pitch：VMAX 45，J5：VMAX 10）：
 *          角度环输出是速度目标，全部参数 × KV；速度环 Kp、Ki、Kd、Kf 再 ÷ KV
 *      KT 用整定旧参数时电机里的 TMAX：J4 当时是 5，寄存器改成 10 后
 *      按 5 换算，物理力矩不变 |===*/
#define YAW_KT MOTOR_DM_DJI_K_T(20.0f)
#define PITCH_KT MOTOR_DM_DJI_K_T(54.0f)
#define J4_KT MOTOR_DM_DJI_K_T(5.0f)
#define J5_KT MOTOR_DM_DJI_K_T(28.0f)
#define J6_KT MOTOR_DM_DJI_K_T(10.0f)
#define CLAP_KT MOTOR_DM_DJI_K_T(5.0f)
#define PITCH_KV MOTOR_DM_DJI_K_V(MOTOR_DM_8009_V_LIMIT)
#define J5_KV MOTOR_DM_DJI_K_V(MOTOR_DM_4340_V_LIMIT)
/* J7（MG4010E）：旧参数输出的是转矩电流原始值，现在 set_value 收 N·m，
   全部 × 每个原始值对应的 N·m，下发的原始值不变 */
#define J7_KT (MOTOR_LK_MG4010E_T_MAX / MOTOR_LK_MG4010E_RAW_MAX)

#define GIMBAL_CONTROL_DT 0.002f

#if GIMBAL_MOTOR_TEST
/* 当前先辨识 Pitch2（设备 8）；角度均为 Total_Angle_Rad 的物理角度[rad]。
   第一阶段先跑两段：2~8 Hz 与 6~50 Hz；速度取 Pitch2
   摩擦辨识有正反向配对的最低档 0.10 rad/s（显式 55°
   行程，扣准入/尾段预算后每趟约 8.40 s）。0.1~0.5 Hz 改用 SINE
   跟踪单独看，不并进开环 L（行程和分析分辨率都不够，见 plan/test.md 第 6 节）。
 */
#define GIMBAL_TEST_PITCH1_TARGET (-120.0f * DEG_TO_RAD)
#define GIMBAL_TEST_POSE_SPEED                                                 \
  (10.0f * DEG_TO_RAD) /* 保持关节的斜坡速度[rad/s] */
#define GIMBAL_TEST_POSE_TOL (4.0f * DEG_TO_RAD) /* 默认就位容差[rad] */
#define GIMBAL_TEST_POSE_SPEED_TOL (1.0f * RPM_TO_RAD_S) /* 静止判据[rad/s] */
#define GIMBAL_TEST_POSE_SETTLE_S 0.5f /* 全组就位后连续 0.5 s 才算稳定 */
#define GIMBAL_TEST_POSE_DEBOUNCE_S                                            \
  0.02f /* 位置/速度不合格连续 20 ms 才上报                        \
         */
#define GIMBAL_TEST_STALE_S 0.05f /* 反馈 50 ms 不刷新算断线 */

/* 0：匀速往返 + 摩擦/惯量辨识；1：填入辨识参数后闭环扫频。 */
#define GIMBAL_TEST_USE_LOOP 0U

/* 通用目标范围/实际保护范围；LOOP 另用内缩的显式端点保证跟踪余量。 */
#define PITCH2_TEST_SAFE_MIN (-75.0f * DEG_TO_RAD)
#define PITCH2_TEST_SAFE_MAX (-10.0f * DEG_TO_RAD)
#define PITCH2_TEST_LIMIT_MIN (-78.0f * DEG_TO_RAD)
#define PITCH2_TEST_LIMIT_MAX (-7.0f * DEG_TO_RAD)

volatile uint8_t Gimbal_Test_Ready;
volatile uint8_t Gimbal_Test_Aborted;
volatile uint32_t Gimbal_Test_Block_Mask;
Motor_Test_Rig_TypeDef Gimbal_Test_Rig;

/* 达妙电机多一条状态码检查：协议归驱动，夹具只认"健康/不健康"。
   J7 的状态码含义不同，槽位里不挂这个检查。 */
static uint32_t Gimbal_Test_Dm_State(const motor_device_t *dev) {
  return dev->data.Error == MOTOR_DM_STATE_ENABLED ? 0U : 1U;
}

/* 槽位表 = 单关节测试的策略：测哪个关节、别的关节停在哪、各自的容差和额外检查。
   夹具只按这张表做检查、斜坡和门控；改被测对象就改这一行的 Role。
   Goal 为 NAN 的槽位在使能那一拍锁存当前位置保持。 */
static const Motor_Test_Slot_TypeDef Gimbal_Test_Slots[] = {
    /* {关节, 目标指针, 角色, 参与阻塞, 保持目标, 就位容差, 静止判据, 额外检查}
     */
    {&Gimbal_Control_Struct.Yaw, &Gimbal_Control_Struct.Yaw_Target,
     MOTOR_TEST_SLOT_HOLD, 1U, NAN, 0.0f, 0.0f, Gimbal_Test_Dm_State},
    {&Gimbal_Control_Struct.Pitch1, &Gimbal_Control_Struct.Pitch1_Target,
     MOTOR_TEST_SLOT_HOLD, 1U, GIMBAL_TEST_PITCH1_TARGET, 0.0f, 0.0f,
     Gimbal_Test_Dm_State},
    /* 被测关节：目标由 Motor_Test 生成，夹具只做健康检查、不写 Target。 */
    {&Gimbal_Control_Struct.Pitch2, NULL, MOTOR_TEST_SLOT_DUT, 1U, NAN, 0.0f,
     0.0f, Gimbal_Test_Dm_State},
    {&Gimbal_Control_Struct.J4, &Gimbal_Control_Struct.J4_Target,
     MOTOR_TEST_SLOT_HOLD, 1U, NAN, 0.0f, 0.0f, Gimbal_Test_Dm_State},
    /* J5 也是保持关节：必须覆盖 RoboControl 的外部目标，否则测试时兼容/遥控
       目标会直接送进 J5 位置环。 */
    {&Gimbal_Control_Struct.J5, &Gimbal_Control_Struct.J5_Target,
     MOTOR_TEST_SLOT_HOLD, 1U, NAN, 0.0f, 0.0f, Gimbal_Test_Dm_State},
    {&Gimbal_Control_Struct.J6, &Gimbal_Control_Struct.J6_Target,
     MOTOR_TEST_SLOT_HOLD, 1U, NAN, 0.0f, 0.0f, Gimbal_Test_Dm_State},
    /* J7 的状态码含义与其它达妙电机不同，不挂额外检查。 */
    {&Gimbal_Control_Struct.J7, &Gimbal_Control_Struct.J7_Target,
     MOTOR_TEST_SLOT_HOLD, 1U, NAN, 0.0f, 0.0f, NULL},
    /* Clap 只保持使能时的位置，不参与阻塞：它离线/失能/故障不挡单关节测试。 */
    {&Gimbal_Control_Struct.Clap, &Gimbal_Control_Struct.Clap_Target,
     MOTOR_TEST_SLOT_HOLD, 0U, NAN, 0.0f, 0.0f, NULL},
};

/* 应用层的准备检查（覆盖 srv 里的弱默认）：只决定"谁算使能、什么档位算请求"，
   其余算法在 Motor_Test_Rig_Step 里。改电机种类只改上面的槽位表。 */
uint8_t Motor_Test_Prepare(void) {
  uint8_t enabled = RoboControl_Struct.Robo_Enable != 0U;
  uint8_t requested = enabled && Remote.Mode == Remote_Mode_S;
  uint8_t req = Motor_Test_Rig_Step(&Gimbal_Test_Rig, enabled, requested);
  /* 对外三个变量保留给调试器和旧调用点。 */
  Gimbal_Test_Ready = Gimbal_Test_Rig.Ready;
  Gimbal_Test_Aborted = Gimbal_Test_Rig.Aborted;
  Gimbal_Test_Block_Mask = Gimbal_Test_Rig.Block_Mask;
  /* 异常中止后保持 FAULT，必须退回 N/C 档才能再测；请求一旦开始就保持到退档。
   */
  return req;
}

#endif

static inline float Angle_Limit(float angle, float min, float max) {
  if (angle > max)
    angle = max;
  else if (angle < min)
    angle = min;
  return angle;
}

/* 达妙寄存器读取模式（Motor_DM_read.h 的 MOTOR_DM_READ_MODE）下停用云台控制，
   本任务改为上电读一次寄存器 */
/* 腿 1 扫频测试（Chassis.h 的 LEG_CHIRP_TEST）期间停用，由 app_freertos.c 的
   弱定义空任务顶上 */
#if !LEG_CHIRP_TEST
//#if !MOTOR_DM_READ_MODE
void Gimbal_Task(void *argument) {
  osDelay(300);

  /*===| 上电瞬间用当前实际位置初始化 PID 目标，避免电机猛转 |===*/
  RoboControl_Struct.Robo_Target_Yaw =
      Gimbal_Control_Struct.Yaw.dev->data.Total_Angle_Rad;
  RoboControl_Struct.Robo_Target_Pitch1 =
      Gimbal_Control_Struct.Pitch1.dev->data.Total_Angle_Rad;
  RoboControl_Struct.Robo_Target_Pitch2 =
      Gimbal_Control_Struct.Pitch2.dev->data.Total_Angle_Rad;
  RoboControl_Struct.Robo_Target_J4 =
      Gimbal_Control_Struct.J4.dev->data.Total_Angle_Rad;
  RoboControl_Struct.Robo_Target_J5 =
      Gimbal_Control_Struct.J5.dev->data.Total_Angle_Rad;
  RoboControl_Struct.Robo_Target_J6 =
      Gimbal_Control_Struct.J6.dev->data.Total_Angle_Rad;
  RoboControl_Struct.Robo_Target_J7 =
      Gimbal_Control_Struct.J7.dev->data.Total_Angle_Rad;
  RoboControl_Struct.Robo_Target_Clap =
      Gimbal_Control_Struct.Clap.dev->data.Total_Angle_Rad;

  /*===| 云台 PID：rad -> rad/s -> N·m，dt 使用 s |===
   * 旧位置环增益 ×6；旧速度环增益 ×RAD_S_TO_RPM。
   * Ki 额外 ×1000（旧公式按 ms）；Kd 额外 ×2 ms（旧公式未除 dt）。
   * 位置环输出限幅从 RPM 转成 rad/s；力矩输出限幅保持不变。 */
  //                                                P     I      D F
  //                                                I_MAX   O_MAX
  joint_init_position(&Gimbal_Control_Struct.Yaw, (4) * 6.0f, 0,
                      (10) * (6.0f * GIMBAL_CONTROL_DT), 0, 0,
                      (80) * RPM_TO_RAD_S);
  joint_init_speed(&Gimbal_Control_Struct.Yaw, (230 * YAW_KT) * RAD_S_TO_RPM, 0,
                   0, 0, 8000 * YAW_KT, 16000 * YAW_KT);
  joint_init_position(&Gimbal_Control_Struct.Pitch1, (3 * PITCH_KV) * 6.0f, 0,
                      (2 * PITCH_KV) * (6.0f * GIMBAL_CONTROL_DT), 0, 0,
                      (40 * PITCH_KV) * RPM_TO_RAD_S);
  joint_init_speed(&Gimbal_Control_Struct.Pitch1,
                   (200 * PITCH_KT / PITCH_KV) * RAD_S_TO_RPM, 0, 0,
                   (100 * PITCH_KT / PITCH_KV) * RAD_S_TO_RPM, 2000 * PITCH_KT,
                   12000 * PITCH_KT);

  joint_init_position(&Gimbal_Control_Struct.Pitch2, 2.5133f, 0, 0, 0, 0, 2);
  // kp(3) * 6.0f kd(2) * (6.0f * GIMBAL_CONTROL_DT) ki(0) * 0.0f o
  /* 速度环 i_max 8 -> 10：静置托举就要 8~10 N·m，8 会被吃满、退化成固定偏置；
     out_max 54 -> 40：54 是 8009 的编码量程 TMAX，不是限幅，软件永远不会饱和，
     Sat_Count 一直是 0，看不到真实饱和。 */
  joint_init_speed(&Gimbal_Control_Struct.Pitch2, 7.810389f, 8.57048978f, 0, 0,
                   10, 40);
  // kp(200 * PITCH_KT / PITCH_KV) * RAD_S_TO_RPM ki(0) * 0.0f kd(100 * PITCH_KT
  // / PITCH_KV) * RAD_S_TO_RPM
  joint_friction_params_t P2_friction = {
      .Fc_Nm = 0.4760f,
      .Fs_Nm = 0.9812f,
      .Vs_RadS = 0.7559f,
      .Fv_NmPerRadS = 0.3823f,
      .Max_Nm = 5.0f,
      .Veps_RadS = 0.01f,
  };
  joint_init_friction(&Gimbal_Control_Struct.Pitch2, &P2_friction);

  joint_init_position(&Gimbal_Control_Struct.J4, (6) * 6.0f, 0,
                      (1) * (6.0f * GIMBAL_CONTROL_DT), 0, 0,
                      (40) * RPM_TO_RAD_S);
  // kp(6) * 6.0f kd(1) * (6.0f * GIMBAL_CONTROL_DT) ki(0) * 0.0f o
  joint_init_speed(&Gimbal_Control_Struct.J4, (200 * J4_KT) * RAD_S_TO_RPM, 0,
                   0, (80 * J4_KT) * RAD_S_TO_RPM, 2000 * J4_KT, 14000 * J4_KT);
  // kp (200 * J4_KT) * RAD_S_TO_RPM ki(0) * 0.0f kd(80 * J4_KT) * RAD_S_TO_RPM

  joint_init_position(&Gimbal_Control_Struct.J5, (6.283185f), 0, 0, 0, 0, 3);
  joint_init_speed(&Gimbal_Control_Struct.J5, (8.980116f), 24.635133, 0, 0,
                   5.0f, 28.0f);
  joint_friction_params_t J5_friction = {
      .Fc_Nm = 0.7415f,
      .Fs_Nm = 0.9654f,
      .Vs_RadS = 0.1884f,
      .Fv_NmPerRadS = 0.0f,
      .Max_Nm = 5.0f,
      .Veps_RadS = 0.01f,
  };
  joint_init_friction(&Gimbal_Control_Struct.J5, &J5_friction);

  joint_init_position(&Gimbal_Control_Struct.J6, (3) * 6.0f, 0, 0, 0, 0,
                      (20) * RPM_TO_RAD_S);
  joint_init_speed(&Gimbal_Control_Struct.J6, (50 * J6_KT) * RAD_S_TO_RPM, 0, 0,
                   (50 * J6_KT) * RAD_S_TO_RPM, 8000 * J6_KT, 14000 * J6_KT);
  joint_init_position(&Gimbal_Control_Struct.J7, (7) * 6.0f, 0, 0, 0, 0,
                      (40) * RPM_TO_RAD_S);
  joint_init_speed(&Gimbal_Control_Struct.J7, (20 * J7_KT) * RAD_S_TO_RPM, 0, 0,
                   (10 * J7_KT) * RAD_S_TO_RPM, 500 * J7_KT, 1400 * J7_KT);
  joint_init_position(&Gimbal_Control_Struct.Clap, (5) * 6.0f, 0,
                      (50) * (6.0f * GIMBAL_CONTROL_DT), 0, 0,
                      (40) * RPM_TO_RAD_S);
  joint_init_speed(&Gimbal_Control_Struct.Clap, (20 * CLAP_KT) * RAD_S_TO_RPM,
                   (0.3f * CLAP_KT) * (1000.0f * RAD_S_TO_RPM), 0,
                   (30 * CLAP_KT) * RAD_S_TO_RPM, 8000 * CLAP_KT,
                   12000 * CLAP_KT);

  /*===| 重力补偿参数初始化 |===*/
  link_init(Gimbal_gravity_Struct);

#if GIMBAL_MOTOR_TEST
  /* Pitch2：配置、轨迹、反馈和 USB 日志均使用 SI。速度档为
     0.02~0.80 rad/s，先从低速开始确认该关节的基本闭环稳定性。 */
  static const float pitch2_speeds_rad_s[] = {
      0.02f, 0.04f, 0.06f, 0.10f, 0.15f, 0.20f, 0.30f, 0.40f, 0.50f, 0.80f};
  _Static_assert(sizeof(pitch2_speeds_rad_s) / sizeof(pitch2_speeds_rad_s[0]) <=
                     MOTOR_TEST_RAMP_SPEED_MAX,
                 "Pitch2 speed table exceeds Motor_Test.Ramp_Speeds capacity");
#if GIMBAL_TEST_USE_LOOP
  /* 将匀速辨识结果填入 Pitch2 的 PID/摩擦参数后切换到闭环扫频。 */
  Motor_Test_Loop_Init(&Motor_Test, &Gimbal_Control_Struct.Pitch2,
                       GIMBAL_CONTROL_DT);
#else
  Motor_Test_Ramp_Init(&Motor_Test, &Gimbal_Control_Struct.Pitch2,
                       GIMBAL_CONTROL_DT);
#endif
  Motor_Test.Safe_Min = PITCH2_TEST_SAFE_MIN;
  Motor_Test.Safe_Max = PITCH2_TEST_SAFE_MAX;
  Motor_Test.Limit_Min = PITCH2_TEST_LIMIT_MIN;
  Motor_Test.Limit_Max = PITCH2_TEST_LIMIT_MAX;
  Motor_Test.Ramp_Speed_Num =
      sizeof(pitch2_speeds_rad_s) / sizeof(pitch2_speeds_rad_s[0]);
  for (uint8_t i = 0; i < Motor_Test.Ramp_Speed_Num; i++)
    Motor_Test.Ramp_Speeds[i] = pitch2_speeds_rad_s[i];
  Motor_Test.Ramp_Speed = 5.0f * DEG_TO_RAD;
  Motor_Test.Ramp_Accel = 1.0f; /* 1 rad/s²，降低准备和回程扰动 */
  Motor_Test.Ramp_Passes = 4U;
  Motor_Test.Ramp_Pass_Time = 15.0f;
  Motor_Test.Ramp_Dwell = 0.75f;
  /* 正弦跟踪：q_ref = -A*cos(2πft)，参数见下方 Sine_* 配置。
     N 档先回到中心，S 档请求后移到负峰值停稳，再开始正弦。 */
  Motor_Test.Target = 0.0f;
  Motor_Test.Target_From_Enable =
      Motor_Test.Test == MOTOR_TEST_TYPE_SINE ? 0U : 1U;
  Motor_Test.Sine_Amp = 30.0f * DEG_TO_RAD;
  Motor_Test.Sine_Freq = 0.5f;
  Motor_Test.Sine_Cycles = 20U;
  if (Motor_Test.Test == MOTOR_TEST_TYPE_SINE) {
    Motor_Test.Settle_Tol = 2.0f * DEG_TO_RAD;
    Motor_Test.Settle_Speed = 1.0f * RPM_TO_RAD_S;
    Motor_Test.Settle_Time = 0.5f;
  }
  /* 闭环扫频，两段跑：
     段1 2~8 Hz、0.10 rad/s —— 显式 55° 行程约 8.40 s；
       0.10 rad/s 是 Pitch2 摩擦辨识里有正反向配对的最低档，再低会掉进低速死区。
     段2 6~50 Hz、0.20 rad/s —— 约 3.50 s；高频覆盖必须按质量报告验收。
     参数在开始测试那一拍锁存成 Run_*，换段时改这里再退 N 档重进即可，
     不会和正在走的轨迹打架。Duration 只是上限，实际被匀速段长度截短。 */
  Motor_Test.Loop_Speed = 0.10f;
  Motor_Test.Loop_Passes = 4U;
  Motor_Test.Loop_Track_Guard = 5.0f * DEG_TO_RAD;
  if (Motor_Test.Test == MOTOR_TEST_TYPE_LOOP) {
    /* 固定准备位置与首趟方向；实际角度始终通过轨迹平滑到达。 */
    Motor_Test.Target_From_Enable = 0U;
    Motor_Test.Target = -70.0f * DEG_TO_RAD;
    Motor_Test.Loop_Use_Explicit_Range = 1U;
    Motor_Test.Loop_Start_Angle = -70.0f * DEG_TO_RAD;
    Motor_Test.Loop_End_Angle = -15.0f * DEG_TO_RAD;
    Motor_Test.Loop_Settle_Tol = 1.0f * DEG_TO_RAD;
    Motor_Test.Loop_Settle_Speed =
        0.05f; /* 覆盖约 0.033 rad/s 的静止量化档位 */
    Motor_Test.Loop_Settle_Time = 0.25f;
    Motor_Test.Loop_Settle_Timeout = 30.0f;
    Motor_Test.Loop_Cruise_Tol = 0.05f;
    Motor_Test.Loop_Lead_Time = 0.5f;
    Motor_Test.Loop_Cruise_Timeout = 1.0f;
    Motor_Test.F0 = 2.0f;
    Motor_Test.F1 = 8.0f;
    Motor_Test.Amp = 0.25f;
    Motor_Test.Duration = 20.0f; /* 上限：实际按匀速段长度缩短 */
    Motor_Test.Type = CHIRP_LOG;
    /* 兼容其它模式共用的到位参数；LOOP 以独立 Loop_Settle_* 为最终准入。 */
    Motor_Test.Settle_Tol = Motor_Test.Loop_Settle_Tol;
    Motor_Test.Settle_Speed = Motor_Test.Loop_Settle_Speed;
  }

  /* 夹具：槽位表在上面的 GIMBAL_MOTOR_TEST 段里，这里只填默认值和周期。 */
  Motor_Test_Rig_Init(
      &Gimbal_Test_Rig, &Motor_Test, Gimbal_Test_Slots,
      (uint8_t)(sizeof(Gimbal_Test_Slots) / sizeof(Gimbal_Test_Slots[0])),
      GIMBAL_CONTROL_DT);
  Gimbal_Test_Rig.Move_Speed = GIMBAL_TEST_POSE_SPEED;
  Gimbal_Test_Rig.Pos_Tol = GIMBAL_TEST_POSE_TOL;
  Gimbal_Test_Rig.Speed_Tol = GIMBAL_TEST_POSE_SPEED_TOL;
  Gimbal_Test_Rig.Settle_Time = GIMBAL_TEST_POSE_SETTLE_S;
  Gimbal_Test_Rig.Debounce_Time = GIMBAL_TEST_POSE_DEBOUNCE_S;
  Gimbal_Test_Rig.Stale_Time = GIMBAL_TEST_STALE_S;
#endif

  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(2); /* 500Hz，每轮更新全部电机 */

  for (;;) {
    Gimbal_Control_Struct.J5.dev->data.J5_Control_Angle_Rad =
        GIMBAL_J5_LEGACY_ANGLE(
            Gimbal_Control_Struct.J5.dev->data.Total_Angle_Rad) *
        4.0f;
    motor_update_debug_units(&Gimbal_Control_Struct.J5.dev->data);

    /*===| 得到云台控制参数 ===*/
    Gimbal_Control_Struct.Gimbal_State = RoboControl_Struct.Gimbal_State;

    //      Acc_Slow(RoboControl_Struct.Robo_Target_Yaw,
    //      &Gimbal_Control_Struct.Yaw_Target,      30.0f,0.001f);
    //      Acc_Slow(RoboControl_Struct.Robo_Target_Pitch1,
    //      &Gimbal_Control_Struct.Pitch1_Target,   100.0f,0.001f);
    //      Acc_Slow(RoboControl_Struct.Robo_Target_Pitch2,
    //      &Gimbal_Control_Struct.Pitch2_Target,   100.0f,0.001f);
    //		Acc_Slow(RoboControl_Struct.Robo_Target_J4,
    //&Gimbal_Control_Struct.J4_Target,       100.0f,0.001f);
    //		Acc_Slow(RoboControl_Struct.Robo_Target_J5,
    //&Gimbal_Control_Struct.J5_Target,       100.0f,0.001f);
    //		Acc_Slow(RoboControl_Struct.Robo_Target_J6,
    //&Gimbal_Control_Struct.J6_Target,       100.0f,0.001f);
    //		Acc_Slow(RoboControl_Struct.Robo_Target_J7,
    //&Gimbal_Control_Struct.J7_Target,       100.0f,0.001f);
    //		Acc_Slow(RoboControl_Struct.Robo_Target_Clap,
    //&Gimbal_Control_Struct.Clap_Target,       200.0f,0.001f);

    Gimbal_Control_Struct.Yaw_Target = RoboControl_Struct.Robo_Target_Yaw;
    Gimbal_Control_Struct.Pitch1_Target = RoboControl_Struct.Robo_Target_Pitch1;
    Gimbal_Control_Struct.Pitch2_Target = RoboControl_Struct.Robo_Target_Pitch2;
    Gimbal_Control_Struct.J4_Target = RoboControl_Struct.Robo_Target_J4;
    Gimbal_Control_Struct.J5_Target = RoboControl_Struct.Robo_Target_J5;
    Gimbal_Control_Struct.J6_Target = RoboControl_Struct.Robo_Target_J6;
    Gimbal_Control_Struct.J7_Target = RoboControl_Struct.Robo_Target_J7;
    Gimbal_Control_Struct.Clap_Target = RoboControl_Struct.Robo_Target_Clap;
#if GIMBAL_MOTOR_TEST
    /* 测试姿态在本任务内维护，遥控器正常的目标更新不会覆盖它。 */
    uint8_t test_req = Motor_Test_Prepare();
#endif

    /*===| 得到Yaw与底盘正方向的偏移角度[-π ~ +π rad] |===*/
    Gimbal_Control_Struct.Yaw_Err =
        Gimbal_Control_Struct.Yaw.dev->data.Angle_Rad - Gimbal_Median_Yaw_Rad;
    if (Gimbal_Control_Struct.Yaw_Err >= CONTROL_PI)
      Gimbal_Control_Struct.Yaw_Err =
          CONTROL_TWO_PI - Gimbal_Control_Struct.Yaw_Err;
    if (Gimbal_Control_Struct.Yaw_Err <= -CONTROL_PI)
      Gimbal_Control_Struct.Yaw_Err =
          CONTROL_TWO_PI + Gimbal_Control_Struct.Yaw_Err;
    RoboControl_Struct.Yaw_Err = Gimbal_Control_Struct.Yaw_Err;

    /*===| 串级PID（设备失能时 joint_calc 自己清积分）|===*/
    joint_calc(&Gimbal_Control_Struct.Yaw, Gimbal_Control_Struct.Yaw_Target);
    joint_calc(&Gimbal_Control_Struct.Pitch1,
               Gimbal_Control_Struct.Pitch1_Target);
#if GIMBAL_MOTOR_TEST
    /* 被测关节的串级 PID 在 Motor_Test_Step 中刷新，避免本拍重复计算。 */
    if (Motor_Test.Joint != &Gimbal_Control_Struct.Pitch2)
      joint_calc(&Gimbal_Control_Struct.Pitch2,
                 Gimbal_Control_Struct.Pitch2_Target);
#else
    joint_calc(&Gimbal_Control_Struct.Pitch2,
               Gimbal_Control_Struct.Pitch2_Target);
#endif
    joint_calc(&Gimbal_Control_Struct.J4, Gimbal_Control_Struct.J4_Target);
#if GIMBAL_MOTOR_TEST
    if (Motor_Test.Joint != &Gimbal_Control_Struct.J5)
      joint_calc(&Gimbal_Control_Struct.J5, Gimbal_Control_Struct.J5_Target);
#else
    joint_calc(&Gimbal_Control_Struct.J5, Gimbal_Control_Struct.J5_Target);
#endif
    joint_calc(&Gimbal_Control_Struct.J6, Gimbal_Control_Struct.J6_Target);
    joint_calc(&Gimbal_Control_Struct.J7, Gimbal_Control_Struct.J7_Target);
    joint_calc(&Gimbal_Control_Struct.Clap, Gimbal_Control_Struct.Clap_Target);

    /*===| 重力补偿各关节电机力矩计算 |===*/
    gravity_calc(Gimbal_gravity_Struct);
    Torque_Conversion(Gimbal_gravity_Struct);

    if (Gimbal_Control_Struct.Yaw.dev->data.If_Online == 0) {
      Gimbal_Control_Struct.Yaw.speed_pid.Output_Max = 0;
    } else {
      Gimbal_Control_Struct.Yaw.speed_pid.Output_Max = 16000 * YAW_KT;
    }

    /*===| 每 2ms 发送全部电机的控制值 |===*/
    if (RoboControl_Struct.IF_Seting_Zero) {
      // FDCAN2
      motor_set_zero(Gimbal_Control_Struct.Yaw.dev);
      //            Motor_DM_CMD_SetZero(&Gimbal_Pitch1_CAN,Gimbal_Pitch1_Send_CAN_ID);
      //            //FDCAN3
      //            Motor_DM_CMD_SetZero(&Gimbal_J5_CAN,Gimbal_J5_Send_CAN_ID);
      //            Motor_DM_CMD_SetZero(&Gimbal_J6_CAN,Gimbal_J6_Send_CAN_ID);
      //            osDelay(10);
      //            //FDCAN2
      //            Motor_DM_CMD_SetZero(&Gimbal_Pitch2_CAN,Gimbal_Pitch2_Send_CAN_ID);
      //            Motor_DM_CMD_SetZero(&Gimbal_J4_CAN,Gimbal_J4_Send_CAN_ID);
      //            //FDCAN3
      //            Motor_LK_CMD_SetZero(&Gimbal_J7_CAN,Gimbal_J7_Send_CAN_ID);
      //            Motor_DM_CMD_SetZero(&Gimbal_Clap_CAN,Gimbal_Clap_Send_CAN_ID);

      osDelay(100);
      RoboControl_Struct.IF_Seting_Zero = 0;
    } else if (RoboControl_Struct.Robo_Enable) {
      // FDCAN2
      motor_set_value(Gimbal_Control_Struct.Yaw.dev,
                      RoboControl_Struct.Smooth_Start_K *
                              Gimbal_Control_Struct.Yaw.output +
                          Gimbal_Gravity_Feedforward(0));
      motor_set_value(Gimbal_Control_Struct.Pitch1.dev,
                      RoboControl_Struct.Smooth_Start_K *
                              Gimbal_Control_Struct.Pitch1.output +
                          Gimbal_Gravity_Feedforward(1));
#if GIMBAL_MOTOR_TEST
      if (Motor_Test.Joint != &Gimbal_Control_Struct.Pitch2)
#endif
        motor_set_value(Gimbal_Control_Struct.Pitch2.dev,
                        RoboControl_Struct.Smooth_Start_K *
                                Gimbal_Control_Struct.Pitch2.output +
                            Gimbal_Gravity_Feedforward(2));

      // FDCAN3
      /* J4 旧寄存器 TMAX = 5：旧版超过 ±16384 原始值（±5 N·m）被驱动截住。
         寄存器改成 10 后驱动截在 ±10 N·m，这里补截旧满量程保持一致 */
      float j4_torque =
          RoboControl_Struct.Smooth_Start_K * Gimbal_Control_Struct.J4.output +
          Gimbal_Gravity_Feedforward(3);
      Limit_float(&j4_torque, MOTOR_DM_DJI_T_LIMIT * J4_KT,
                  -MOTOR_DM_DJI_T_LIMIT * J4_KT);
      motor_set_value(Gimbal_Control_Struct.J4.dev, j4_torque);
#if GIMBAL_MOTOR_TEST
      /* 记录当前实际应用的重力前馈；默认暂停时该值为 0。 */
      Motor_Test.Feedforward = Motor_Test.Joint == &Gimbal_Control_Struct.Pitch2
                                   ? Gimbal_Gravity_Feedforward(2)
                                   : Gimbal_Gravity_Feedforward(4);
      Motor_Test_Step(&Motor_Test, test_req);
      /* 当前被测对象是 Pitch2，因此 J5 继续走正常控制；保留条件以便
         以后将 Motor_Test 切回 J5 时避免重复发送。 */
      if (Motor_Test.Joint != &Gimbal_Control_Struct.J5)
        motor_set_value(Gimbal_Control_Struct.J5.dev,
                        RoboControl_Struct.Smooth_Start_K *
                                Gimbal_Control_Struct.J5.output +
                            Gimbal_Gravity_Feedforward(4));
#else
      motor_set_value(Gimbal_Control_Struct.J5.dev,
                      RoboControl_Struct.Smooth_Start_K *
                              Gimbal_Control_Struct.J5.output +
                          Gimbal_Gravity_Feedforward(4));
#endif
      motor_set_value(Gimbal_Control_Struct.J6.dev,
                      RoboControl_Struct.Smooth_Start_K *
                              Gimbal_Control_Struct.J6.output +
                          Gimbal_Gravity_Feedforward(5));
      motor_set_value(Gimbal_Control_Struct.J7.dev,
                      RoboControl_Struct.Smooth_Start_K *
                              Gimbal_Control_Struct.J7.output +
                          Gimbal_Gravity_Feedforward(6));
      motor_set_value(Gimbal_Control_Struct.Clap.dev,
                      RoboControl_Struct.Smooth_Start_K *
                          Gimbal_Control_Struct.Clap.output);
    } else {
      // 失能期间也逐台发帧，保持达妙电机反馈更新
      motor_set_value(Gimbal_Control_Struct.Yaw.dev, 0);
      motor_set_value(Gimbal_Control_Struct.Pitch1.dev, 0);
#if GIMBAL_MOTOR_TEST
      if (Motor_Test.Joint != &Gimbal_Control_Struct.Pitch2)
#endif
        motor_set_value(Gimbal_Control_Struct.Pitch2.dev, 0);
      motor_set_value(Gimbal_Control_Struct.J4.dev, 0);
#if GIMBAL_MOTOR_TEST
      /* 失能时也要调：Motor_Test 每拍 2ms，驱动对失能设备只发 0 力矩 */
      Motor_Test_Step(&Motor_Test, 0U);
      if (Motor_Test.Joint != &Gimbal_Control_Struct.J5)
        motor_set_value(Gimbal_Control_Struct.J5.dev, 0);
#else
      motor_set_value(Gimbal_Control_Struct.J5.dev, 0);
#endif
      motor_set_value(Gimbal_Control_Struct.J6.dev, 0);
      motor_set_value(Gimbal_Control_Struct.J7.dev, 0);
      motor_set_value(Gimbal_Control_Struct.Clap.dev, 0);
    }

    motor_commit_all(MOTOR_GROUP_GIMBAL);

    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}
#endif /* !LEG_CHIRP_TEST */
//#else
/**
 * @brief 读取模式下的云台任务：等电机上电后读一次全部达妙单机的寄存器，之后空转
 * @note  结果在 g_dm_range[MOTOR_IDX_XXX]，读完的台数在 g_dm_read_done
 */
// volatile int g_dm_read_done = -1; // -1 = 还没读完

// void Gimbal_Task(void *argument) {
//(void)argument;
// osDelay(300); /* 等电机上电，和原云台任务一致 */

// g_dm_read_done = Motor_DM_Read_All();

// for (;;)
// osDelay(1000);
//}
//#endif /* !MOTOR_DM_READ_MODE */
