//======================================================================
//                      Gimbal[云台控制]
//      驱动相应电机使云台陀螺仪达到RoboControl的Pitch，Yaw目标角度
//======================================================================

#include "Gimbal.h"
#include "Aim.h"
#include "Function.h"
#include "INS.h"
#include "Inertia_scheduling.h"
#include "Motor_DAMIAO_Driver.h"
#include "Motor_DM_read.h"
#include "Motor_LINGKONG_Driver.h"
#include "Remote_Control.h"
#include "RoboControl.h"
#include "arm_feedforward.h"
#include "chirp_pid_test.h"
#include "motor_init.h"
#include "polynomial_fitting.h"
#include <math.h>
#include <stdint.h>

#if (GIMBAL_MOTOR_TEST || GIMBAL_RNEA_TEST || GIMBAL_GRAVITY_FLOAT_TEST) &&    \
    LEG_CHIRP_TEST
#error                                                                         \
    "GIMBAL_MOTOR_TEST / GIMBAL_RNEA_TEST / GIMBAL_GRAVITY_FLOAT_TEST 要云台任务在跑：先把 Chassis.h 的 LEG_CHIRP_TEST 改成 0"
#endif

#include "FreeRTOS.h"
#include "task.h"

#ifndef NAN
#define NAN (__builtin_nanf(""))
#endif

/* Timing contract: fast joints run every 1 ms. The J4 test guard is checked
 * every 1 ms, while FDCAN3 500 Hz joints are staggered across even (J4/J5)
 * and odd (J6/J7/Clap) 1 ms ticks. */
#define GIMBAL_CONTROL_PERIOD_MS 1U
#define GIMBAL_CONTROL_DT (0.001f * GIMBAL_CONTROL_PERIOD_MS)
#define GIMBAL_SLOW_DIVIDER 2U
#define GIMBAL_SLOW_DT (GIMBAL_CONTROL_DT * GIMBAL_SLOW_DIVIDER)
#define GIMBAL_RNEA_STALE_MS 20U
#define GIMBAL_RNEA_STALE_CYCLES                                               \
  (GIMBAL_RNEA_STALE_MS / GIMBAL_CONTROL_PERIOD_MS)
/* Preserve the current numeric PID conversion factors when changing rates.
 * This is a gain conversion reference, not the runtime integration period. */
#define GIMBAL_PID_CONVERSION_DT 0.001f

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
/* RNEA and calibration logs use the same software-zero joint coordinates.
 * Keep model/scaled/applied outputs visible to the debugger. */
arm_ff_config_t Gimbal_RNEA_Config;
arm_ff_state_t Gimbal_RNEA_State;
volatile float Gimbal_RNEA_Execution_us;
/* Gimbal_Task 一轮执行耗时统计（不含 vTaskDelayUntil 阻塞时间） */
volatile uint32_t task_cycles_total = 0;
volatile uint32_t task_cycles_count = 0;
volatile float task_time_avg_us = 0.0f;
volatile float task_time_max_us = 0.0f;
/* A1/A2/B keep their original plant by default; normal control uses RNEA. */
volatile uint8_t Gimbal_Gravity_Feedforward_Enabled =
    GIMBAL_MOTOR_TEST ? 0U : 1U;
/* J4 / J6
 * 线束静态力矩补偿开关（1=启用多项式前馈，0=关闭）；正常模式与测试共用。
 */
volatile uint8_t Gimbal_J4_Harness_Feedforward_Enabled = 1U;
volatile uint8_t Gimbal_J6_Harness_Feedforward_Enabled = 1U;

static inline float Gimbal_Gravity_Feedforward(uint8_t joint_index) {
  if (Gimbal_Gravity_Feedforward_Enabled == 0U ||
      Gimbal_RNEA_State.valid == 0U || joint_index >= RNEA_NV)
    return 0.0f;
  return Gimbal_RNEA_State.torque[joint_index];
}

static inline float Gimbal_J4_Harness_Feedforward(void) {
  if (Gimbal_J4_Harness_Feedforward_Enabled == 0U)
    return 0.0f;
  const motor_device_t *dev = Gimbal_Control_Struct.J4.dev;
  if (dev == NULL || dev->data.Position_Initialized == 0U)
    return 0.0f;
  float q = Gimbal_Control_Struct.J4.position_fb != NULL
                ? *Gimbal_Control_Struct.J4.position_fb
                : dev->data.Total_Angle_Rad;
  return Poly_Fit_J4_Harness_Torque(q);
}

static inline float Gimbal_J6_Harness_Feedforward(void) {
  if (Gimbal_J6_Harness_Feedforward_Enabled == 0U)
    return 0.0f;
  const motor_device_t *dev = Gimbal_Control_Struct.J6.dev;
  if (dev == NULL || dev->data.Position_Initialized == 0U)
    return 0.0f;
  float q = Gimbal_Control_Struct.J6.position_fb != NULL
                ? *Gimbal_Control_Struct.J6.position_fb
                : dev->data.Total_Angle_Rad;
  return Poly_Fit_J6_Harness_Torque(q);
}

/* Bound the combined PID/friction/RNEA request to the existing joint limit.
 * A failed trajectory/control calculation must not leave feedforward active. */
static float Gimbal_Torque_Request(const joint_t *joint, float pid_torque,
                                   float feedforward) {
  if (joint->control_valid == 0U || joint->dev->enabled == 0U ||
      !isfinite(pid_torque) || !isfinite(feedforward))
    return 0.0f;
  float limit = fabsf(joint->speed_pid.Output_Max);
  if (!isfinite(limit))
    return 0.0f;
  return fmaxf(-limit, fminf(limit, pid_torque + feedforward));
}

static void Gimbal_Update_RNEA(void) {
  joint_t *joints[RNEA_NQ] = {
      &Gimbal_Control_Struct.Yaw,    &Gimbal_Control_Struct.Pitch1,
      &Gimbal_Control_Struct.Pitch2, &Gimbal_Control_Struct.J4,
      &Gimbal_Control_Struct.J5,     &Gimbal_Control_Struct.J6,
      &Gimbal_Control_Struct.J7};
  float joint_q[RNEA_NQ], v_ref[RNEA_NV] = {0}, a_ref[RNEA_NV] = {0};
  static uint32_t last_count[RNEA_NQ];
  static uint8_t missed_cycles[RNEA_NQ];
  uint8_t valid_mask = 0U;
  uint32_t begin = DWT->CYCCNT;
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  const uint32_t snapshot_cycle = DWT->CYCCNT;
  for (unsigned i = 0; i < RNEA_NQ; ++i) {
    const motor_device_t *dev = joints[i]->dev;
    /* The driver has already applied Zero_Offset_Rad, exactly as in CSV q. */
    joint_q[i] = dev->data.Total_Angle_Rad;
    /* Offline/disabled joints still define the arm posture, but never use
       an uninitialized or old position. 20 ms is twenty nominal control cycles.
     */
    if (dev->feedback_count != last_count[i]) {
      last_count[i] = dev->feedback_count;
      missed_cycles[i] = 0U;
    } else if (missed_cycles[i] < 255U) {
      ++missed_cycles[i];
    }
    /* If_Online is consumed/cleared by error_solve_Task, so it is not a
       persistent validity flag. Count freshness also prevents a stale DWT
       timestamp becoming apparently fresh after the cycle counter wraps. */
    if (dev->data.Position_Initialized != 0U && dev->feedback_count != 0U &&
        missed_cycles[i] < GIMBAL_RNEA_STALE_CYCLES &&
        (uint32_t)(snapshot_cycle - dev->feedback_cycle) <
            (SystemCoreClock / 1000U) * GIMBAL_RNEA_STALE_MS)
      valid_mask |= (uint8_t)(1U << i);
  }
  if (primask == 0U)
    __enable_irq();
  for (unsigned i = 0; i < RNEA_NQ; ++i) {
    if (joints[i]->trajectory_enabled != 0U && joints[i]->control_valid != 0U &&
        joints[i]->dev->enabled != 0U) {
      v_ref[i] = joints[i]->trajectory_velocity_ff;
      a_ref[i] = joints[i]->trajectory_acceleration_ref;
    }
  }
  Arm_FF_Update(&Gimbal_RNEA_Config, &Gimbal_RNEA_State, joint_q, v_ref, a_ref,
                valid_mask,
                Gimbal_Gravity_Feedforward_Enabled != 0U &&
                    RoboControl_Struct.Robo_Enable != 0U &&
                    RoboControl_Struct.IF_Seting_Zero == 0U,
                GIMBAL_CONTROL_DT);
  Gimbal_RNEA_Execution_us = (float)(uint32_t)(DWT->CYCCNT - begin) *
                             (1000000.0f / (float)SystemCoreClock);
}

static void Gimbal_Update_Inertia_Scheduling(void) {
  if (Gimbal_Control_Struct.J4.inertia_sched_enabled == 0U)
    return;

  joint_t *joints[INERTIA_SCHED_NQ] = {
      &Gimbal_Control_Struct.Yaw,    &Gimbal_Control_Struct.Pitch1,
      &Gimbal_Control_Struct.Pitch2, &Gimbal_Control_Struct.J4,
      &Gimbal_Control_Struct.J5,     &Gimbal_Control_Struct.J6,
      &Gimbal_Control_Struct.J7};
  float joint_q[INERTIA_SCHED_NQ] = {0};
  static uint32_t last_count[INERTIA_SCHED_NQ];
  static uint8_t missed_cycles[INERTIA_SCHED_NQ];
  uint8_t wrist_valid_mask = 0U;

  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  const uint32_t snapshot_cycle = DWT->CYCCNT;
  for (unsigned i = 0; i < INERTIA_SCHED_NQ; ++i) {
    const motor_device_t *dev = joints[i]->dev;
    if (dev == NULL)
      continue;
    joint_q[i] = dev->data.Total_Angle_Rad;
    if (dev->feedback_count != last_count[i]) {
      last_count[i] = dev->feedback_count;
      missed_cycles[i] = 0U;
    } else if (missed_cycles[i] < 255U) {
      ++missed_cycles[i];
    }
    /* J4 链路反射惯量仅取决于远端腕关节 J5/J6/J7 (索引 4..6)。
       本函数按 500 Hz 慢环调用，missed_cycles 上限按 GIMBAL_SLOW_DIVIDER 折算，
       使失联超时窗口与 1 kHz RNEA 同为 20 ms。 */
    if (i >= 4U && dev->data.Position_Initialized != 0U &&
        dev->feedback_count != 0U &&
        missed_cycles[i] < (GIMBAL_RNEA_STALE_CYCLES / GIMBAL_SLOW_DIVIDER) &&
        (uint32_t)(snapshot_cycle - dev->feedback_cycle) <
            (SystemCoreClock / 1000U) * GIMBAL_RNEA_STALE_MS) {
      wrist_valid_mask |= (uint8_t)(1U << (i - 4U));
    }
  }
  if (primask == 0U)
    __enable_irq();

  if (wrist_valid_mask != 0x07U) {
    Gimbal_Control_Struct.J4.inertia_state.valid = 0U;
    return;
  }

  float q_model[INERTIA_SCHED_NQ] = {0};
  for (unsigned i = 4U; i < INERTIA_SCHED_NQ; ++i) {
    float scale = Gimbal_RNEA_Config.model_per_encoder[i];
    if (!isfinite(scale) || scale == 0.0f)
      scale = 1.0f;
    float zero = isfinite(Gimbal_RNEA_Config.model_encoder_zero[i])
                     ? Gimbal_RNEA_Config.model_encoder_zero[i]
                     : 0.0f;
    q_model[i] = (joint_q[i] - zero) * scale;
  }

  float m_diag[INERTIA_SCHED_NQ] = {0};
  if (Inertia_Sched_Eval_Arm_Diag(q_model, m_diag) != 0) {
    Gimbal_Control_Struct.J4.inertia_state.valid = 0U;
    return;
  }

  (void)joint_update_inertia_scheduling(&Gimbal_Control_Struct.J4, m_diag[3],
                                        GIMBAL_SLOW_DT);
}

/* 统一单关节静态前馈来源：RNEA 重力矩 + J4/J6 线束弹性矩；
   正常控制与测试模式共用此函数，避免前馈在多处各算一套。 */
static inline float Gimbal_Joint_Feedforward(uint8_t joint_index) {
  float ff = Gimbal_Gravity_Feedforward(joint_index);
  if (joint_index == 3U) {
    float h = Gimbal_J4_Harness_Feedforward();
#if defined(GIMBAL_GRAVITY_FLOAT_TEST) && GIMBAL_GRAVITY_FLOAT_TEST
    h *= Gimbal_RNEA_State.engage_gain;
#endif
    ff += h;
  } else if (joint_index == 5U) {
    float h = Gimbal_J6_Harness_Feedforward();
#if defined(GIMBAL_GRAVITY_FLOAT_TEST) && GIMBAL_GRAVITY_FLOAT_TEST
    h *= Gimbal_RNEA_State.engage_gain;
#endif
    ff += h;
  }
  return ff;
}

#if GIMBAL_MOTOR_TEST
static inline float Gimbal_Test_Joint_Feedforward(const joint_t *joint) {
  const joint_t *const rnea_joints[RNEA_NQ] = {
      &Gimbal_Control_Struct.Yaw,    &Gimbal_Control_Struct.Pitch1,
      &Gimbal_Control_Struct.Pitch2, &Gimbal_Control_Struct.J4,
      &Gimbal_Control_Struct.J5,     &Gimbal_Control_Struct.J6,
      &Gimbal_Control_Struct.J7};
  for (uint8_t i = 0U; i < RNEA_NQ; i++) {
    if (joint == rnea_joints[i])
      return Gimbal_Joint_Feedforward(i);
  }
  return 0.0f;
}
#endif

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
/* PITCH_KV 钉死在整定这套 Pitch1 旧参数时 8009 的 VMAX=45，不跟
   MOTOR_DM_8009_V_LIMIT 走： 8009 寄存器 VMAX 降到 10 后，若 KV 跟着变，Pitch1
   角度环 Kp 会从 27 降到 6 s⁻¹， 速度环 Kp 会涨 4.5
   倍，闭环特性完全变了。钉死后物理增益不变 */
#define PITCH_KV MOTOR_DM_DJI_K_V(45.0f)
#define J5_KV MOTOR_DM_DJI_K_V(MOTOR_DM_4340_V_LIMIT)
/* J7（MG4010E）：旧参数输出的是转矩电流原始值，现在 set_value 收 N·m，
   全部 × 每个原始值对应的 N·m，下发的原始值不变 */
#define J7_KT (MOTOR_LK_MG4010E_T_MAX / MOTOR_LK_MG4010E_RAW_MAX)

#if GIMBAL_NORMAL_USB_LOG && !GIMBAL_MOTOR_TEST
#include "joint_diag_log.h"
volatile uint8_t Gimbal_Normal_Log_Enabled = 1U;
static joint_diag_log_t s_normal_log;

static int Gimbal_Diag_Set_Value(uint8_t joint_index, motor_device_t *dev,
                                 float command) {
  return Joint_Diag_Log_Submit(&s_normal_log, joint_index, dev, command);
}
#else
#define Gimbal_Diag_Set_Value(joint_index, dev, command)                       \
  motor_set_value((dev), (command))
#endif

#if GIMBAL_MOTOR_TEST
/* 当前辨识 J4。控制/日志使用软件零点后的 Total_Angle_Rad。
   固定姿态和 J4 的保护边界仍按旧标定坐标记录，统一由
   Gimbal_Test_Init_Angles 转换，不能在这里重复扣软件零点。
   第一阶段先跑两段：2~8 Hz 与 6~50 Hz；速度取 J4 的 500 Hz 控制周期。
   摩擦辨识有正反向配对的最低档 0.10 rad/s。0.1~0.5 Hz 改用 SINE
   跟踪单独看，不并进开环 L（行程和分析分辨率都不够，见 plan/test.md 第 6 节）。
 */
#define GIMBAL_TEST_PITCH1_RAW_TARGET (-100.0f * DEG_TO_RAD)
#define GIMBAL_TEST_PITCH2_RAW_TARGET (-45.0f * DEG_TO_RAD)
#define GIMBAL_TEST_J4_RAW_TARGET (-60.0f * DEG_TO_RAD)
#define GIMBAL_TEST_ZERO_RAW_TARGET (0.0f)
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
#define GIMBAL_TEST_USE_LOOP 1U

/* 旧零点下标定的物理范围；转换时整体平移，保持实际保护边界和行程不变。
   LOOP ±60° 落在 vofa_j4_03 标定域 [-64.2°, +64.2°] 内，并为 10° 跟踪保护留出到
   ±80° 的余量。 */
#define J4_TEST_RAW_SAFE_MIN (-60.0f * DEG_TO_RAD)
#define J4_TEST_RAW_SAFE_MAX (60.0f * DEG_TO_RAD)
#define J4_TEST_RAW_LIMIT_MIN (-80.0f * DEG_TO_RAD)
#define J4_TEST_RAW_LIMIT_MAX (80.0f * DEG_TO_RAD)

volatile uint8_t Gimbal_Test_Ready;
volatile uint8_t Gimbal_Test_Aborted;
volatile uint32_t Gimbal_Test_Block_Mask;
Motor_Test_Rig_TypeDef Gimbal_Test_Rig;

/* 达妙电机多一条状态码检查：协议归驱动，夹具只认"健康/不健康"。
   J7 的状态码含义不同，槽位里不挂这个检查。 */
static uint32_t Gimbal_Test_Dm_State(const motor_device_t *dev) {
  return dev->data.Error == MOTOR_DM_STATE_ENABLED ? 0U : 1U;
}

/* 原始槽位表的有限 Goal 使用旧零点；NAN 表示捕获当前控制反馈，不再偏移。
   槽位表 = 单关节测试的策略：测哪个关节、别的关节停在哪、各自的容差和额外检查。
   夹具只按这张表做检查、斜坡和门控；改被测对象就改这一行的 Role。
   Goal 为 NAN 的槽位在使能那一拍锁存当前位置保持。 */
static const Motor_Test_Slot_TypeDef Gimbal_Test_Raw_Slots[] = {
    /* {关节, 目标指针, 角色, 参与阻塞, 保持目标, 就位容差, 静止判据, 额外检查}
     */
    {&Gimbal_Control_Struct.Yaw, &Gimbal_Control_Struct.Yaw.q_target,
     MOTOR_TEST_SLOT_HOLD, 1U, GIMBAL_TEST_ZERO_RAW_TARGET, 5.0f, 5.0f,
     Gimbal_Test_Dm_State},
    {&Gimbal_Control_Struct.Pitch1, &Gimbal_Control_Struct.Pitch1.q_target,
     MOTOR_TEST_SLOT_HOLD, 1U, GIMBAL_TEST_PITCH1_RAW_TARGET, 5.0f, 5.0f,
     Gimbal_Test_Dm_State},
    {&Gimbal_Control_Struct.Pitch2, &Gimbal_Control_Struct.Pitch2.q_target,
     MOTOR_TEST_SLOT_HOLD, 1U, GIMBAL_TEST_PITCH2_RAW_TARGET, 5.0f, 5.0f,
     Gimbal_Test_Dm_State},
    /* 被测关节：目标由 Motor_Test 生成，夹具只做健康检查、不写 Target。 */
    {&Gimbal_Control_Struct.J4, NULL, MOTOR_TEST_SLOT_DUT, 1U, NAN, 0.0f, 0.0f,
     Gimbal_Test_Dm_State},
    /* J5 也是保持关节：必须覆盖 RoboControl 的外部目标，否则测试时兼容/遥控
       目标会直接送进 J5 位置环。 */
    {&Gimbal_Control_Struct.J5, &Gimbal_Control_Struct.J5.q_target,
     MOTOR_TEST_SLOT_HOLD, 1U, GIMBAL_TEST_ZERO_RAW_TARGET, 5.0f, 5.0f,
     Gimbal_Test_Dm_State},
    {&Gimbal_Control_Struct.J6, &Gimbal_Control_Struct.J6.q_target,
     MOTOR_TEST_SLOT_HOLD, 1U, GIMBAL_TEST_ZERO_RAW_TARGET, 5.0f, 5.0f,
     Gimbal_Test_Dm_State},
    /* J7 的状态码含义与其它达妙电机不同，不挂额外检查。 */
    {&Gimbal_Control_Struct.J7, &Gimbal_Control_Struct.J7.q_target,
     MOTOR_TEST_SLOT_HOLD, 1U, GIMBAL_TEST_ZERO_RAW_TARGET, 0.0f, 0.0f, NULL},
    /* Clap 只保持使能时的位置，不参与阻塞：它离线/失能/故障不挡单关节测试。 */
    {&Gimbal_Control_Struct.Clap, &Gimbal_Control_Struct.Clap.q_target,
     MOTOR_TEST_SLOT_HOLD, 0U, GIMBAL_TEST_ZERO_RAW_TARGET, 0.0f, 0.0f, NULL},
};

/* 运行时槽位独立保存转换结果，重新初始化也不会把零点重复扣除。 */
static Motor_Test_Slot_TypeDef
    Gimbal_Test_Slots[sizeof(Gimbal_Test_Raw_Slots) /
                      sizeof(Gimbal_Test_Raw_Slots[0])];

static float Gimbal_Test_Control_Angle(const joint_t *joint,
                                       float raw_angle_rad) {
  return raw_angle_rad - joint->dev->data.Zero_Offset_Rad;
}

static void Gimbal_Test_Init_Angles(void) {
  const joint_t *dut = Motor_Test.Joint;
  Motor_Test.Safe_Min = Gimbal_Test_Control_Angle(dut, J4_TEST_RAW_SAFE_MIN);
  Motor_Test.Safe_Max = Gimbal_Test_Control_Angle(dut, J4_TEST_RAW_SAFE_MAX);
  Motor_Test.Limit_Min = Gimbal_Test_Control_Angle(dut, J4_TEST_RAW_LIMIT_MIN);
  Motor_Test.Limit_Max = Gimbal_Test_Control_Angle(dut, J4_TEST_RAW_LIMIT_MAX);
  /* J4 的 -80° 是固定测试姿态和安全边界。正式运动端点内缩到 ±70°，
     给 5° 跟踪保护和制动误差留下明确余量。 */
  Motor_Test.Loop_Start_Angle =
      Gimbal_Test_Control_Angle(dut, J4_TEST_RAW_SAFE_MIN);
  Motor_Test.Loop_End_Angle =
      Gimbal_Test_Control_Angle(dut, J4_TEST_RAW_SAFE_MAX);

  /* SINE 的中心必须容纳完整 ±Sine_Amp；SWEEP 捕获已修正零点的反馈。
     RAMP/LOOP 先把 J4 放到用户指定的 -80° 姿态，正式扫频再从内缩的
     -70° 端点开始，夹具确认到位停稳后才放行测试。 */
  Motor_Test.Target = 0.5f * (Motor_Test.Safe_Min + Motor_Test.Safe_Max);
  Motor_Test.Target_From_Enable = Motor_Test.Test == MOTOR_TEST_TYPE_SWEEP;
  if (Motor_Test.Test == MOTOR_TEST_TYPE_RAMP ||
      Motor_Test.Test == MOTOR_TEST_TYPE_LOOP)
    Motor_Test.Target =
        Gimbal_Test_Control_Angle(dut, GIMBAL_TEST_J4_RAW_TARGET);

  for (unsigned i = 0U;
       i < sizeof(Gimbal_Test_Slots) / sizeof(Gimbal_Test_Slots[0]); i++) {
    Gimbal_Test_Slots[i] = Gimbal_Test_Raw_Slots[i];
    if (isfinite(Gimbal_Test_Slots[i].Goal))
      Gimbal_Test_Slots[i].Goal = Gimbal_Test_Control_Angle(
          Gimbal_Test_Slots[i].Joint, Gimbal_Test_Raw_Slots[i].Goal);
  }
}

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

#if GIMBAL_RNEA_TEST
RNEA_Test_TypeDef Gimbal_RNEA_Test;

static uint32_t Gimbal_RNEA_Dm_State(const motor_device_t *dev) {
  uint8_t expect =
      (dev->enabled != 0U) ? MOTOR_DM_STATE_ENABLED : MOTOR_DM_STATE_DISABLED;
  return (dev->data.Error == expect) ? 0U : (uint32_t)(dev->data.Error + 1U);
}

static void Gimbal_RNEA_Test_Init(void) {
  const RNEA_Test_Slot_TypeDef slots[RNEA_TEST_AXIS_COUNT] = {
      {&Gimbal_Control_Struct.Yaw, &Gimbal_Control_Struct.Yaw.q_target,
       Gimbal_RNEA_Dm_State},
      {&Gimbal_Control_Struct.Pitch1, &Gimbal_Control_Struct.Pitch1.q_target,
       Gimbal_RNEA_Dm_State},
      {&Gimbal_Control_Struct.Pitch2, &Gimbal_Control_Struct.Pitch2.q_target,
       Gimbal_RNEA_Dm_State},
      {&Gimbal_Control_Struct.J4, &Gimbal_Control_Struct.J4.q_target,
       Gimbal_RNEA_Dm_State},
      {&Gimbal_Control_Struct.J5, &Gimbal_Control_Struct.J5.q_target,
       Gimbal_RNEA_Dm_State},
      {&Gimbal_Control_Struct.J6, &Gimbal_Control_Struct.J6.q_target,
       Gimbal_RNEA_Dm_State},
      {&Gimbal_Control_Struct.J7, &Gimbal_Control_Struct.J7.q_target, NULL},
  };
  (void)RNEA_Test_Init(&Gimbal_RNEA_Test, slots, GIMBAL_CONTROL_DT);
}
#endif

static inline float Angle_Limit(float angle, float min, float max) {
  if (angle > max)
    angle = max;
  else if (angle < min)
    angle = min;
  return angle;
}

static inline void Gimbal_Set_Joint_Target(joint_t *j, float target) {
  if (j == NULL || !isfinite(target))
    return;
  if (j->limit_enabled != 0U && isfinite(j->q_min) && isfinite(j->q_max) &&
      j->q_min < j->q_max) {
    target = Angle_Limit(target, j->q_min, j->q_max);
  }
  j->q_target = target;
}

#if defined(GIMBAL_GRAVITY_FLOAT_TEST) && GIMBAL_GRAVITY_FLOAT_TEST
/* 纯重力手推漂浮测试可调阻尼与单向软限位墙参数（默认全 0，即纯重力+线束补偿）。
 */
volatile float Gimbal_Float_Viscous_Damping[7] = {0.0f, 0.0f, 0.0f, 0.0f,
                                                  0.0f, 0.0f, 0.0f};
volatile float Gimbal_Float_Limit_Stiffness[7] = {0.0f, 0.0f, 0.0f, 0.0f,
                                                  0.0f, 0.0f, 0.0f};
volatile float Gimbal_Float_Limit_Damping[7] = {0.0f, 0.0f, 0.0f, 0.0f,
                                                0.0f, 0.0f, 0.0f};

static void Gimbal_Sync_Float_Targets(void) {
  joint_t *const joints[8] = {
      &Gimbal_Control_Struct.Yaw,    &Gimbal_Control_Struct.Pitch1,
      &Gimbal_Control_Struct.Pitch2, &Gimbal_Control_Struct.J4,
      &Gimbal_Control_Struct.J5,     &Gimbal_Control_Struct.J6,
      &Gimbal_Control_Struct.J7,     &Gimbal_Control_Struct.Clap};
  for (uint8_t i = 0U; i < 8U; i++) {
    joint_t *j = joints[i];
    if (j->dev == NULL || j->dev->data.Position_Initialized == 0U)
      continue;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    float q = j->dev->data.Total_Angle_Rad;
    if (primask == 0U)
      __enable_irq();
    Gimbal_Set_Joint_Target(j, q);
  }
}
#endif

/* 达妙寄存器读取模式（Motor_DM_read.h 的 MOTOR_DM_READ_MODE）下停用云台控制，
   本任务改为上电读一次寄存器 */
/* 腿 1 扫频测试（Chassis.h 的 LEG_CHIRP_TEST）期间停用，由 app_freertos.c 的
   弱定义空任务顶上 */
#if !LEG_CHIRP_TEST
//#if !MOTOR_DM_READ_MODE
/* 将尚未完成初始目标同步的关节一次性对齐到首帧实测角度（按软限位限幅），
 * 防止晚到达帧或编码器跨零初始角度把越界目标带入位置环。 */
static void Gimbal_Sync_Uninit_Targets(uint8_t *synced_mask) {
  struct {
    joint_t *joint;
    float *target;
    float *target_last;
    float min_rad;
    float max_rad;
  } const map[8] = {
      {&Gimbal_Control_Struct.Yaw, &RoboControl_Struct.Robo_Target_Yaw,
       &RoboControl_Struct.Robo_Target_Yaw_Last, GIMBAL_YAW_MIN_RAD,
       GIMBAL_YAW_MAX_RAD},
      {&Gimbal_Control_Struct.Pitch1, &RoboControl_Struct.Robo_Target_Pitch1,
       &RoboControl_Struct.Robo_Target_Pitch1_Last, GIMBAL_PITCH1_MIN_RAD,
       GIMBAL_PITCH1_MAX_RAD},
      {&Gimbal_Control_Struct.Pitch2, &RoboControl_Struct.Robo_Target_Pitch2,
       &RoboControl_Struct.Robo_Target_Pitch2_Last, GIMBAL_PITCH2_MIN_RAD,
       GIMBAL_PITCH2_MAX_RAD},
      {&Gimbal_Control_Struct.J4, &RoboControl_Struct.Robo_Target_J4,
       &RoboControl_Struct.Robo_Target_J4_Last, GIMBAL_J4_MIN_RAD,
       GIMBAL_J4_MAX_RAD},
      {&Gimbal_Control_Struct.J5, &RoboControl_Struct.Robo_Target_J5,
       &RoboControl_Struct.Robo_Target_J5_Last, GIMBAL_J5_MIN_RAD,
       GIMBAL_J5_MAX_RAD},
      {&Gimbal_Control_Struct.J6, &RoboControl_Struct.Robo_Target_J6,
       &RoboControl_Struct.Robo_Target_J6_Last, GIMBAL_J6_MIN_RAD,
       GIMBAL_J6_MAX_RAD},
      {&Gimbal_Control_Struct.J7, &RoboControl_Struct.Robo_Target_J7,
       &RoboControl_Struct.Robo_Target_J7_Last, GIMBAL_J7_MIN_RAD,
       GIMBAL_J7_MAX_RAD},
      {&Gimbal_Control_Struct.Clap, &RoboControl_Struct.Robo_Target_Clap,
       &RoboControl_Struct.Robo_Target_Clap_Last, GIMBAL_CLAP_MIN_RAD,
       GIMBAL_CLAP_OPEN_RAD},
  };
  for (uint8_t i = 0U; i < 8U; i++) {
    uint8_t bit = (uint8_t)(1U << i);
    if ((*synced_mask & bit) != 0U)
      continue;
    const motor_device_t *dev = map[i].joint->dev;
    if (dev == NULL || dev->data.Position_Initialized == 0U)
      continue;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    float q = dev->data.Total_Angle_Rad;
    if (primask == 0U)
      __enable_irq();
    if (!isfinite(q))
      continue;
    float lo = map[i].min_rad;
    float hi = map[i].max_rad;
    if (map[i].joint->limit_enabled != 0U && isfinite(map[i].joint->q_min) &&
        isfinite(map[i].joint->q_max) &&
        map[i].joint->q_min < map[i].joint->q_max) {
      lo = map[i].joint->q_min;
      hi = map[i].joint->q_max;
    }
    q = Angle_Limit(q, lo, hi);
    primask = __get_PRIMASK();
    __disable_irq();
    *map[i].target_last = q;
    *map[i].target = q;
    map[i].joint->q_target = q;
    if (primask == 0U)
      __enable_irq();
    if (map[i].joint == &Gimbal_Control_Struct.Clap)
      RoboControl_Struct.clap_flag = (q >= GIMBAL_CLAP_MID_RAD) ? 1U : 0U;
    *synced_mask |= bit;
  }
}

void Gimbal_Task(void *argument) {
  osDelay(300);

  uint8_t target_synced_mask = 0U;

  /*===| 云台 PID：rad -> rad/s -> N·m，dt 使用 s |===
   * 旧位置环增益 ×6；旧速度环增益 ×RAD_S_TO_RPM。
   * Ki 额外 ×1000（旧公式按 ms）；Kd 保持当前换算数值，不随分频改变。
   * PID 积分/微分使用 DWT 实测 dt；Yaw/Pitch 每 1 ms，其余每 2 ms。
   * 位置环输出限幅从 RPM 转成 rad/s；力矩输出限幅保持不变。 */
  //                                                P     I      D F
  //                                                I_MAX   O_MAX
  /* Yaw：原速度环无 Ki，先按最保守估计加 0.50f（即使臂全伸 J≈1.18 kg·m²
   * 附加相角损失 < 5°）。 */
  joint_init_position(&Gimbal_Control_Struct.Yaw, (4) * 6.0f, 0,
                      (10) * (6.0f * GIMBAL_PID_CONVERSION_DT), 0, 0,
                      (80) * RPM_TO_RAD_S);
  joint_init_speed(&Gimbal_Control_Struct.Yaw, (230 * YAW_KT) * RAD_S_TO_RPM,
                   0.50f, 0, 0, 8000 * YAW_KT, 16000 * YAW_KT);
  joint_init_limits(&Gimbal_Control_Struct.Yaw, GIMBAL_YAW_MIN_RAD,
                    GIMBAL_YAW_MAX_RAD);
  /* Pitch1：DM8009 经 1:2 同步带驱动（电机转角=2×关节角、力矩放大 2 倍），
     不可按 40 N·m 额定设计：电机侧折算 J_eff≈0.144~0.384 kg·m²，现役 Kp≈4.20
     已处 1.7~4.6 Hz， 保守增设 Ki=1.50f（相角损失 < 2°），积分限幅 8.0
     N·m（关节侧 16 N·m），总输出限幅 18.0 N·m（关节侧 36 N·m）。 */
  joint_init_position(&Gimbal_Control_Struct.Pitch1, (3 * PITCH_KV) * 6.0f, 0,
                      (2 * PITCH_KV) * (6.0f * GIMBAL_PID_CONVERSION_DT), 0, 0,
                      (40 * PITCH_KV) * RPM_TO_RAD_S);
  joint_init_speed(&Gimbal_Control_Struct.Pitch1,
                   (200 * PITCH_KT / PITCH_KV) * RAD_S_TO_RPM, 1.50f, 0,
                   (100 * PITCH_KT / PITCH_KV) * RAD_S_TO_RPM, 8.0f, 18.0f);
  joint_init_limits(&Gimbal_Control_Struct.Pitch1, GIMBAL_PITCH1_MIN_RAD,
                    GIMBAL_PITCH1_MAX_RAD);

  joint_init_position(&Gimbal_Control_Struct.Pitch2, 2.5f, 0, 0, 0, 0, 2);
  // kp(3) * 6.0f kd(2) * (6.0f * GIMBAL_PID_CONVERSION_DT) ki(0) * 0.0f o
  /* Ki 保留以消除模型残差；积分上限 11 N·m，合并力矩上限 40 N·m。
     54 N·m 是协议编码量程；RNEA/摩擦加入后的总请求仍受 40 N·m 约束。 */
  joint_init_speed(&Gimbal_Control_Struct.Pitch2, 10.0f, 14.0f, 0, 0, 11.0f,
                   40.0f);
  // kp(200 * PITCH_KT / PITCH_KV) * RAD_S_TO_RPM ki(0) * 0.0f kd(100 * PITCH_KT
  // / PITCH_KV) * RAD_S_TO_RPM
  joint_friction_params_t P2_friction = {
      .Fc_Nm = 0.92163f,
      .Fs_Nm = 1.0341f,
      .Vs_RadS = 0.095435f,
      .Fv_NmPerRadS = 0.12831f,
      .Max_Nm = 5.0f,
      .Veps_RadS = 0.02f,
  };
  joint_init_friction(&Gimbal_Control_Struct.Pitch2, &P2_friction);
  /* 单位为 rad、rad/s、rad/s²；位置范围属于减去软件零点后的控制坐标。
   * v_max/a_max 仍是待实机验证的配置值；故障硬限位在软限位外留 5° 缓冲。 */
  joint_init_limits(&Gimbal_Control_Struct.Pitch2, GIMBAL_PITCH2_MIN_RAD,
                    GIMBAL_PITCH2_MAX_RAD);
  joint_init_fault_limits(&Gimbal_Control_Struct.Pitch2,
                          GIMBAL_PITCH2_MIN_RAD - 5.0f * DEG_TO_RAD,
                          GIMBAL_PITCH2_MAX_RAD + 5.0f * DEG_TO_RAD);
  joint_init_trajectory(&Gimbal_Control_Struct.Pitch2, 0.8f, 1.0f,
                        GIMBAL_CONTROL_DT);

  /* J4 PID/摩擦来自
   * scripts/out/j4_01_prelim/vofa_j4_03_friction.txt（J=0.012698 kg·m²）。 实测
   * J4 传输/控制滞后约 14~16 ms，取 scale=0.7 保守起步（裕度约 63°/13 dB）；
   * 候选：scale=1 (0.398578, 0.54670872, 3.141593)，scale=0.5 (0.199289,
   * 0.13667718, 1.570796)。 */
  joint_init_position(&Gimbal_Control_Struct.J4, 3.141593f, 0, 0, 0, 0, 2);
  // kp(6) * 6.0f kd(1) * (6.0f * GIMBAL_PID_CONVERSION_DT) ki(0) * 0.0f o
  joint_init_speed(&Gimbal_Control_Struct.J4, 0.252117f, 0.34581599f, 0, 0,
                   3.5f, MOTOR_DM_4310_T_LIMIT);
  /* 级联惯量调度：J_Armature=0.0086 kg·m² 使 q=0 处 J_eff=0.01265 kg·m² 与
     vofa_j4_03 辨识一致；随 J5/J6/J7 姿态按 M_44(q) 线性缩放速度环 Kp/Ki，
     并启用速度环抗饱和，外环 Kpp 与 Kf 保持不变。 */
  const Inertia_Sched_Params_TypeDef J4_inertia_sched = {
      .J_Armature = 0.0086f,
      .J_Ref = 0.0528f,
      .Alpha_Min = 0.25f,
      .Alpha_Max = 1.05f,
      .Kp_Base = 1.052177f,
      .Ki_Base = 1.443217f,
      .Kd_Base = 0.0f,
      .Filter_Tau_S = 0.02f,
  };
  joint_init_inertia_scheduling(&Gimbal_Control_Struct.J4, &J4_inertia_sched);
  // kp (200 * J4_KT) * RAD_S_TO_RPM ki(0) * 0.0f kd(80 * J4_KT) * RAD_S_TO_RPM
  joint_friction_params_t J4_friction = {
      .Fc_Nm = 0.096162f,
      .Fs_Nm = 0.11223f,
      .Vs_RadS = 0.36933f,
      .Fv_NmPerRadS = 0.014924f,
      .Max_Nm = 1.0f,
      .Veps_RadS = 0.02f,
  };
  joint_init_friction(&Gimbal_Control_Struct.J4, &J4_friction);
  joint_init_limits(&Gimbal_Control_Struct.J4, GIMBAL_J4_MIN_RAD,
                    GIMBAL_J4_MAX_RAD);
  joint_init_fault_limits(&Gimbal_Control_Struct.J4,
                          GIMBAL_J4_MIN_RAD - 12.0f * DEG_TO_RAD,
                          GIMBAL_J4_MAX_RAD + 12.0f * DEG_TO_RAD);
  joint_init_trajectory(&Gimbal_Control_Struct.J4, 1.0f, 1.0f, GIMBAL_SLOW_DT);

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
  joint_init_limits(&Gimbal_Control_Struct.J5, GIMBAL_J5_MIN_RAD,
                    GIMBAL_J5_MAX_RAD);

  /* J6 / J7：原速度环无 Ki，按最保守估计补入小积分消除静差（不破坏 500 Hz
   * 环路相位裕度）。 */
  joint_init_position(&Gimbal_Control_Struct.J6, (3) * 6.0f, 0, 0, 0, 0,
                      (20) * RPM_TO_RAD_S);
  joint_init_speed(&Gimbal_Control_Struct.J6, (50 * J6_KT) * RAD_S_TO_RPM,
                   0.20f, 0, (50 * J6_KT) * RAD_S_TO_RPM, 8000 * J6_KT,
                   14000 * J6_KT);
  joint_init_limits(&Gimbal_Control_Struct.J6, GIMBAL_J6_MIN_RAD,
                    GIMBAL_J6_MAX_RAD);
  joint_init_position(&Gimbal_Control_Struct.J7, (7) * 6.0f, 0, 0, 0, 0,
                      (40) * RPM_TO_RAD_S);
  joint_init_speed(&Gimbal_Control_Struct.J7, (20 * J7_KT) * RAD_S_TO_RPM,
                   0.05f, 0, (10 * J7_KT) * RAD_S_TO_RPM, 500 * J7_KT,
                   1400 * J7_KT);
  joint_init_limits(&Gimbal_Control_Struct.J7, GIMBAL_J7_MIN_RAD,
                    GIMBAL_J7_MAX_RAD);
  joint_init_position(&Gimbal_Control_Struct.Clap, (5) * 6.0f, 0,
                      (50) * (6.0f * GIMBAL_PID_CONVERSION_DT), 0, 0,
                      (40) * RPM_TO_RAD_S);
  joint_init_speed(&Gimbal_Control_Struct.Clap, (20 * CLAP_KT) * RAD_S_TO_RPM,
                   (0.3f * CLAP_KT) * (1000.0f * RAD_S_TO_RPM), 0,
                   (30 * CLAP_KT) * RAD_S_TO_RPM, 8000 * CLAP_KT,
                   12000 * CLAP_KT);
  /* Clap 未设软件零偏（Zero_Offset_Rad =
     0）：实测物理闭合止点约 91.5°、张开止点约 173.6°， 工作目标为
     100°（闭合）与 170°（张开），软限位设在 94°~170°。 */
  joint_init_limits(&Gimbal_Control_Struct.Clap, GIMBAL_CLAP_MIN_RAD,
                    GIMBAL_CLAP_MAX_RAD);

  /*===| 先配齐全部软限位，再用当前限幅实测角度初始化 PID 目标，避免电机猛转
   * |===*/
  Gimbal_Sync_Uninit_Targets(&target_synced_mask);

  /*===| 重力补偿参数初始化 |===*/
  Arm_FF_Init(&Gimbal_RNEA_Config, &Gimbal_RNEA_State);
  /* Pitch1 经 1:2 同步带传动（电机角度=2×关节角度、同步带将电机力矩放大 2
     倍）： 模型输入 q_model[1] = 0.5 * q_motor，输出前馈按 0.5
     折算回电机轴并取消旧 0.4 经验缩放； 电机侧前馈限幅保守设为 15 N·m（对应关节
     30 N·m，不按 40 N·m 额定设计）。 */
  Gimbal_RNEA_Config.model_per_encoder[1] = 0.5f;
  Gimbal_RNEA_Config.gravity_scale[1] = 1.0f;
  Gimbal_RNEA_Config.torque_limit[1] = 15.0f;

#if GIMBAL_MOTOR_TEST
  /* J4：配置、轨迹、反馈和 USB 日志均使用 SI。速度档沿用当前 P2
     流程，从低速开始确认 J4 的基本闭环稳定性。J4 属于 500 Hz 慢轴，
     测试状态机和 PID 每 2 ms 推进一步。 */
  static const float j4_speeds_rad_s[] = {0.02f, 0.06f, 0.08f, 0.10f, 0.20f,
                                          0.40f, 0.50f, 0.60f, 0.80f, 1.0f};
  _Static_assert(sizeof(j4_speeds_rad_s) / sizeof(j4_speeds_rad_s[0]) <=
                     MOTOR_TEST_RAMP_SPEED_MAX,
                 "J4 speed table exceeds Motor_Test.Ramp_Speeds capacity");
#if GIMBAL_TEST_USE_LOOP
  /* 将匀速辨识结果填入 J4 的 PID/摩擦参数后切换到闭环扫频。 */
  Motor_Test_Loop_Init(&Motor_Test, &Gimbal_Control_Struct.J4, GIMBAL_SLOW_DT);
#else
  Motor_Test_Ramp_Init(&Motor_Test, &Gimbal_Control_Struct.J4, GIMBAL_SLOW_DT);
#endif
  Motor_Test.Dt = GIMBAL_SLOW_DT;
  Gimbal_Test_Init_Angles();
  Motor_Test.Ramp_Speed_Num =
      sizeof(j4_speeds_rad_s) / sizeof(j4_speeds_rad_s[0]);
  for (uint8_t i = 0; i < Motor_Test.Ramp_Speed_Num; i++)
    Motor_Test.Ramp_Speeds[i] = j4_speeds_rad_s[i];
  Motor_Test.Ramp_Speed = 5.0f * DEG_TO_RAD;
  Motor_Test.Ramp_Accel = 1.0f; /* 请求加速度；实际由 Trajectory_occurs 限制 */
  /* 轨迹规划器第一次用于闭环扫频前先取保守上限；通过测试后再提高。
     所有点到点测试运动都统一调用 Trajectory_occurs。 */
  Motor_Test.Trajectory_V_Max = 1.0f;
  Motor_Test.Trajectory_A_Max = 1.0f;
  Motor_Test.Ramp_Passes = 4U;
  Motor_Test.Ramp_Pass_Time = 15.0f;
  Motor_Test.Ramp_Dwell = 0.75f;
  /* 正弦跟踪：q_ref = Target-A*cos(2πft)，中心取转换后的安全区中点。
     N 档先回到中心，S 档请求后移到负峰值停稳，再开始正弦。 */
  Motor_Test.Sine_Amp = 30.0f * DEG_TO_RAD;
  Motor_Test.Sine_Freq = 0.5f;
  Motor_Test.Sine_Cycles = 20U;
  if (Motor_Test.Test == MOTOR_TEST_TYPE_SINE) {
    Motor_Test.Settle_Tol = 2.0f * DEG_TO_RAD;
    Motor_Test.Settle_Speed = 1.0f * RPM_TO_RAD_S;
    Motor_Test.Settle_Time = 0.5f;
  }
  /* J4 闭环扫频分两段跑（依据 vofa_j4_03 辨识参数 J=0.0127 kg·m² 与
     vofa_j4_loop_01 失败复盘）： ±60° 行程内（2.094 rad，Cruise_Timeout=2
     s），小惯量轴必须限制注入幅值、提高巡航速度避开近零/过零： 段1 2~8 Hz
     ：Loop_Speed = 0.40f rad/s，Amp = 0.09f N·m（有效扫频约 2.74 s >= 4/F0 = 2
     s）； 段2 6~50 Hz ：Loop_Speed = 0.50f rad/s，Amp = 0.18f
     N·m（有效扫频约 1.59 s >= 4/F0 = 0.67 s）。 先验证 Amp = 0.0f（或直接跑段
     1）确认无超时、跟踪误差 < 1.5°；换段改 Loop_Speed/F0/F1/Amp 后退 N
     档重进即可。 */
  Motor_Test.Loop_Speed = 0.40f;
  Motor_Test.Loop_Passes = 8U;
  Motor_Test.Loop_Track_Guard = 10.0f * DEG_TO_RAD;
  if (Motor_Test.Test == MOTOR_TEST_TYPE_LOOP) {
    /* 固定准备位置与首趟方向；实际角度始终通过轨迹平滑到达。 */
    Motor_Test.Loop_Use_Explicit_Range = 1U;
    Motor_Test.Loop_Settle_Tol = 2.0f * DEG_TO_RAD;
    Motor_Test.Loop_Settle_Speed =
        0.05f; /* 覆盖约 0.033 rad/s 的静止量化档位 */
    Motor_Test.Loop_Settle_Time = 0.25f;
    Motor_Test.Loop_Settle_Timeout = 30.0f;
    /* 准入按滤波后的 Speed_Filt 判（τ = 0.1 s）；超时预算从扣掉的扫频时长里出。
     */
    Motor_Test.Loop_Cruise_Tol = 0.08f;
    Motor_Test.Loop_Lead_Time = 0.2f;
    Motor_Test.Loop_Cruise_Timeout = 2.0f;
    Motor_Test.F0 = 2.0f;
    Motor_Test.F1 = 8.0f;
    Motor_Test.Amp = 0.09f;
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
#if GIMBAL_RNEA_TEST
  Gimbal_RNEA_Test_Init();
#endif
#if defined(GIMBAL_GRAVITY_FLOAT_TEST) && GIMBAL_GRAVITY_FLOAT_TEST
  /* 纯重力测试：关闭动态惯量/科氏补偿、J4 惯量调度、在线轨迹与 Stribeck
   * 摩擦前馈 */
  Gimbal_RNEA_Config.dynamic_gain = 0.0f;
  joint_disable_inertia_scheduling(&Gimbal_Control_Struct.J4);
  joint_disable_trajectory(&Gimbal_Control_Struct.Pitch2);
  joint_disable_trajectory(&Gimbal_Control_Struct.J4);
  Gimbal_Control_Struct.Pitch2.friction_enabled = 0U;
  Gimbal_Control_Struct.J4.friction_enabled = 0U;
  Gimbal_Control_Struct.J5.friction_enabled = 0U;
#endif

  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(GIMBAL_CONTROL_PERIOD_MS);
  configASSERT(xFrequency > 0U);
  uint8_t slow_phase = 0U;

  for (;;) {
    uint32_t task_t0 = DWT->CYCCNT;
    const uint8_t slow_cycle_2 = (slow_phase == 0U);
    const uint8_t slow_cycle_odd = (slow_phase == 1U);
    slow_phase = (uint8_t)((slow_phase + 1U) % GIMBAL_SLOW_DIVIDER);

#if GIMBAL_MOTOR_TEST
    /* J4 is a 500 Hz joint, so its test state machine advances on slow cycles.
     */
    const uint8_t test_cycle = slow_cycle_2;
#endif
#if GIMBAL_NORMAL_USB_LOG && !GIMBAL_MOTOR_TEST
    if (slow_cycle_2)
      Joint_Diag_Log_Begin(&s_normal_log);
#endif
    if (target_synced_mask != 0xFFU)
      Gimbal_Sync_Uninit_Targets(&target_synced_mask);

    Gimbal_Control_Struct.J5.dev->data.J5_Control_Angle_Rad =
        GIMBAL_J5_LEGACY_ANGLE(
            Gimbal_Control_Struct.J5.dev->data.Total_Angle_Rad) *
        4.0f;
    motor_update_debug_units(&Gimbal_Control_Struct.J5.dev->data);

    /*===| 得到云台控制参数 |===*/
    Gimbal_Control_Struct.Gimbal_State = RoboControl_Struct.Gimbal_State;

#if GIMBAL_MOTOR_TEST
    /* 测试姿态在本任务内维护，遥控器正常的目标更新不会覆盖它。 */
    uint8_t test_req = Motor_Test_Prepare();
#elif GIMBAL_RNEA_TEST
    /* 多轴静态采数状态机与安全保护全权封装在 srv/rnea_test，直接接管 7 轴目标。
     */
    (void)RNEA_Test_Step(
        &Gimbal_RNEA_Test, RoboControl_Struct.Robo_Enable != 0U,
        (RoboControl_Struct.Robo_Enable != 0U && Remote.Mode == Remote_Mode_S));
    Gimbal_Set_Joint_Target(&Gimbal_Control_Struct.Clap,
                            RoboControl_Struct.Robo_Target_Clap);
#elif defined(GIMBAL_GRAVITY_FLOAT_TEST) && GIMBAL_GRAVITY_FLOAT_TEST
    /* 纯重力补偿漂浮测试不跟踪遥控位置目标，仅同步限幅后的当前实测位置 */
    Gimbal_Sync_Float_Targets();
#else
    Gimbal_Set_Joint_Target(&Gimbal_Control_Struct.Yaw,
                            RoboControl_Struct.Robo_Target_Yaw);
    Gimbal_Set_Joint_Target(&Gimbal_Control_Struct.Pitch1,
                            RoboControl_Struct.Robo_Target_Pitch1);
    Gimbal_Set_Joint_Target(&Gimbal_Control_Struct.Pitch2,
                            RoboControl_Struct.Robo_Target_Pitch2);
    Gimbal_Set_Joint_Target(&Gimbal_Control_Struct.J4,
                            RoboControl_Struct.Robo_Target_J4);
    Gimbal_Set_Joint_Target(&Gimbal_Control_Struct.J5,
                            RoboControl_Struct.Robo_Target_J5);
    Gimbal_Set_Joint_Target(&Gimbal_Control_Struct.J6,
                            RoboControl_Struct.Robo_Target_J6);
    Gimbal_Set_Joint_Target(&Gimbal_Control_Struct.J7,
                            RoboControl_Struct.Robo_Target_J7);
    Gimbal_Set_Joint_Target(&Gimbal_Control_Struct.Clap,
                            RoboControl_Struct.Robo_Target_Clap);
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

#if !(defined(GIMBAL_GRAVITY_FLOAT_TEST) && GIMBAL_GRAVITY_FLOAT_TEST)
    if (slow_cycle_2)
      Gimbal_Update_Inertia_Scheduling();
#else
    (void)&Gimbal_Update_Inertia_Scheduling;
#endif

      /*===| 串级PID（设备失能或无首帧反馈时 joint_calc 自己清积分并置 0）|===*/
#if defined(GIMBAL_GRAVITY_FLOAT_TEST) && GIMBAL_GRAVITY_FLOAT_TEST
    joint_calc_gravity_float(
        &Gimbal_Control_Struct.Yaw, Gimbal_Float_Viscous_Damping[0],
        Gimbal_Float_Limit_Stiffness[0], Gimbal_Float_Limit_Damping[0]);
    joint_calc_gravity_float(
        &Gimbal_Control_Struct.Pitch1, Gimbal_Float_Viscous_Damping[1],
        Gimbal_Float_Limit_Stiffness[1], Gimbal_Float_Limit_Damping[1]);
    joint_calc_gravity_float(
        &Gimbal_Control_Struct.Pitch2, Gimbal_Float_Viscous_Damping[2],
        Gimbal_Float_Limit_Stiffness[2], Gimbal_Float_Limit_Damping[2]);
    if (slow_cycle_2) {
      joint_calc_gravity_float(
          &Gimbal_Control_Struct.J4, Gimbal_Float_Viscous_Damping[3],
          Gimbal_Float_Limit_Stiffness[3], Gimbal_Float_Limit_Damping[3]);
      joint_calc_gravity_float(
          &Gimbal_Control_Struct.J5, Gimbal_Float_Viscous_Damping[4],
          Gimbal_Float_Limit_Stiffness[4], Gimbal_Float_Limit_Damping[4]);
    }
    if (slow_cycle_odd) {
      joint_calc_gravity_float(
          &Gimbal_Control_Struct.J6, Gimbal_Float_Viscous_Damping[5],
          Gimbal_Float_Limit_Stiffness[5], Gimbal_Float_Limit_Damping[5]);
      joint_calc_gravity_float(
          &Gimbal_Control_Struct.J7, Gimbal_Float_Viscous_Damping[6],
          Gimbal_Float_Limit_Stiffness[6], Gimbal_Float_Limit_Damping[6]);
      joint_calc_gravity_float(&Gimbal_Control_Struct.Clap, 0.0f, 0.0f, 0.0f);
    }
#else
    joint_calc(&Gimbal_Control_Struct.Yaw);
    joint_calc(&Gimbal_Control_Struct.Pitch1);
    /* Pitch2 是保持关节，始终由普通位置轨迹控制。J4 的串级 PID
       在下面的 Motor_Test_Step 中刷新，避免本拍重复计算。 */
    joint_calc(&Gimbal_Control_Struct.Pitch2);
    if (slow_cycle_2) {
#if GIMBAL_MOTOR_TEST
      if (Motor_Test.Joint != &Gimbal_Control_Struct.J4)
#endif
        joint_calc(&Gimbal_Control_Struct.J4);
      joint_calc(&Gimbal_Control_Struct.J5);
    }
    if (slow_cycle_odd) {
      joint_calc(&Gimbal_Control_Struct.J6);
      joint_calc(&Gimbal_Control_Struct.J7);
      joint_calc(&Gimbal_Control_Struct.Clap);
    } // 500hz（FDCAN3 奇偶拍错峰）
#endif

    /*===| 重力补偿各关节电机力矩计算 |===*/
    Gimbal_Update_RNEA();

    if (Gimbal_Control_Struct.Yaw.dev->data.If_Online == 0) {
      Gimbal_Control_Struct.Yaw.speed_pid.Output_Max = 0;
    } else {
      Gimbal_Control_Struct.Yaw.speed_pid.Output_Max = 16000 * YAW_KT;
    }

    /* 锁存 7 轴实际应用的公共前馈（重力 + J4 线束），日志与提交使用同一数值。
     */
    const float ff_applied[7] = {
        Gimbal_Control_Struct.Yaw.control_valid != 0U
            ? Gimbal_Joint_Feedforward(0)
            : 0.0f,
        Gimbal_Control_Struct.Pitch1.control_valid != 0U
            ? Gimbal_Joint_Feedforward(1)
            : 0.0f,
        Gimbal_Control_Struct.Pitch2.control_valid != 0U
            ? Gimbal_Joint_Feedforward(2)
            : 0.0f,
        Gimbal_Control_Struct.J4.control_valid != 0U
            ? Gimbal_Joint_Feedforward(3)
            : 0.0f,
        Gimbal_Control_Struct.J5.control_valid != 0U
            ? Gimbal_Joint_Feedforward(4)
            : 0.0f,
        Gimbal_Control_Struct.J6.control_valid != 0U
            ? Gimbal_Joint_Feedforward(5)
            : 0.0f,
        Gimbal_Control_Struct.J7.control_valid != 0U
            ? Gimbal_Joint_Feedforward(6)
            : 0.0f,
    };
#if GIMBAL_NORMAL_USB_LOG && !GIMBAL_MOTOR_TEST
    /* 偶数拍锁存 J4/J5 实际下发前馈，供奇数拍打包 500 Hz v4 日志使用 */
    static float diag_ff_j4 = 0.0f;
    static float diag_ff_j5 = 0.0f;
    static uint8_t diag_setting_zero = 0U;
    if (slow_cycle_2) {
      diag_setting_zero = RoboControl_Struct.IF_Seting_Zero;
      if (RoboControl_Struct.Robo_Enable != 0U &&
          RoboControl_Struct.IF_Seting_Zero == 0U) {
        diag_ff_j4 =
            Gimbal_Control_Struct.J4.control_valid != 0U ? ff_applied[3] : 0.0f;
        diag_ff_j5 =
            Gimbal_Control_Struct.J5.control_valid != 0U ? ff_applied[4] : 0.0f;
      } else {
        diag_ff_j4 = 0.0f;
        diag_ff_j5 = 0.0f;
      }
    } else if (RoboControl_Struct.IF_Seting_Zero != 0U) {
      diag_setting_zero = 1U;
    }
#endif
    /*===| Yaw/Pitch 每 1 ms；J4/J5 偶数拍、J6/J7/Clap 奇数拍每 2 ms 错峰下发
     * |===*/
    if (RoboControl_Struct.IF_Seting_Zero) {
      // FDCAN2
      motor_set_zero(Gimbal_Control_Struct.Yaw.dev);
      //            motor_set_zero(Gimbal_Control_Struct.Pitch1.dev);
      //            //FDCAN3
      //            motor_set_zero(Gimbal_Control_Struct.J5.dev);
      //            motor_set_zero(Gimbal_Control_Struct.J6.dev);
      //            osDelay(10);
      //            //FDCAN2
      //            motor_set_zero(Gimbal_Control_Struct.Pitch2.dev);
      //            motor_set_zero(Gimbal_Control_Struct.J4.dev);
      //            //FDCAN3
      //            motor_set_zero(Gimbal_Control_Struct.J7.dev);
      //            motor_set_zero(Gimbal_Control_Struct.Clap.dev);

      osDelay(100);
      /* Do not replay 100 missed 1 ms slots after the zero-setting pause. */
      xLastWakeTime = xTaskGetTickCount();
      RoboControl_Struct.IF_Seting_Zero = 0;
    } else if (RoboControl_Struct.Robo_Enable) {
      // FDCAN2
      Gimbal_Diag_Set_Value(
          0U, Gimbal_Control_Struct.Yaw.dev,
          Gimbal_Torque_Request(&Gimbal_Control_Struct.Yaw,
                                Gimbal_Control_Struct.Yaw.output,
                                ff_applied[0]));
      Gimbal_Diag_Set_Value(
          1U, Gimbal_Control_Struct.Pitch1.dev,
          Gimbal_Torque_Request(&Gimbal_Control_Struct.Pitch1,
                                Gimbal_Control_Struct.Pitch1.output,
                                ff_applied[1]));
      Gimbal_Diag_Set_Value(
          2U, Gimbal_Control_Struct.Pitch2.dev,
          Gimbal_Torque_Request(&Gimbal_Control_Struct.Pitch2,
                                Gimbal_Control_Struct.Pitch2.output,
                                ff_applied[2]));

#if GIMBAL_MOTOR_TEST
      if (test_cycle) {
        /* J4 owns its PID and submit: run it once at its 500 Hz control rate.
         */
        Motor_Test.Feedforward =
            Gimbal_Test_Joint_Feedforward(Motor_Test.Joint);
        Motor_Test_Step(&Motor_Test, test_req);
      }
#endif
      if (slow_cycle_2) {
#if GIMBAL_MOTOR_TEST
        if (Motor_Test.Joint != &Gimbal_Control_Struct.J4)
#endif
        {
          // FDCAN3 偶数拍：仅 J4 / J5（2 帧 <= 3 格硬 FIFO）
          /* J4 寄存器 TMAX 已同步为 10 N·m，直接按 speed_pid.Output_Max (10
           * N·m) 限幅下发 */
          Gimbal_Diag_Set_Value(
              3U, Gimbal_Control_Struct.J4.dev,
              Gimbal_Torque_Request(&Gimbal_Control_Struct.J4,
                                    Gimbal_Control_Struct.J4.output,
                                    ff_applied[3]));
        }

        Gimbal_Diag_Set_Value(
            4U, Gimbal_Control_Struct.J5.dev,
            Gimbal_Torque_Request(&Gimbal_Control_Struct.J5,
                                  Gimbal_Control_Struct.J5.output,
                                  ff_applied[4]));
      }
      if (slow_cycle_odd) {
        // FDCAN3 奇数拍：J6 / J7 / Clap（3 帧 <= 3 格硬 FIFO）
        Gimbal_Diag_Set_Value(
            5U, Gimbal_Control_Struct.J6.dev,
            Gimbal_Torque_Request(&Gimbal_Control_Struct.J6,
                                  Gimbal_Control_Struct.J6.output,
                                  ff_applied[5]));

#if defined(GIMBAL_GRAVITY_FLOAT_TEST) && GIMBAL_GRAVITY_FLOAT_TEST
        motor_set_value(Gimbal_Control_Struct.Clap.dev, 0.0f);
#else
        motor_set_value(Gimbal_Control_Struct.Clap.dev,
                        Gimbal_Torque_Request(&Gimbal_Control_Struct.Clap,
                                              Gimbal_Control_Struct.Clap.output,
                                              0.0f));
#endif
        Gimbal_Diag_Set_Value(
            6U, Gimbal_Control_Struct.J7.dev,
            Gimbal_Torque_Request(&Gimbal_Control_Struct.J7,
                                  Gimbal_Control_Struct.J7.output,
                                  ff_applied[6]));
      }
    } else {
      // 失能期间也逐台发帧，保持达妙电机反馈更新
      Gimbal_Diag_Set_Value(0U, Gimbal_Control_Struct.Yaw.dev, 0.0f);
      Gimbal_Diag_Set_Value(1U, Gimbal_Control_Struct.Pitch1.dev, 0.0f);
      Gimbal_Diag_Set_Value(2U, Gimbal_Control_Struct.Pitch2.dev, 0.0f);
#if GIMBAL_MOTOR_TEST
      /* Keep disabled DUT polling at its configured period, without duplicates.
       */
      if (test_cycle) {
        Motor_Test.Feedforward = 0.0f;
        Motor_Test_Step(&Motor_Test, 0U);
      }
#endif
      if (slow_cycle_2) {
#if GIMBAL_MOTOR_TEST
        if (Motor_Test.Joint != &Gimbal_Control_Struct.J4)
#endif
          Gimbal_Diag_Set_Value(3U, Gimbal_Control_Struct.J4.dev, 0.0f);
        Gimbal_Diag_Set_Value(4U, Gimbal_Control_Struct.J5.dev, 0.0f);
      }
      if (slow_cycle_odd) {
        Gimbal_Diag_Set_Value(5U, Gimbal_Control_Struct.J6.dev, 0.0f);

        motor_set_value(Gimbal_Control_Struct.Clap.dev, 0);
        Gimbal_Diag_Set_Value(6U, Gimbal_Control_Struct.J7.dev, 0.0f);
      }
    }

    /* Grouped camera/auxiliary motors retain their 500 Hz commit cadence. */
    if (slow_cycle_2)
      motor_commit_all(MOTOR_GROUP_GIMBAL);
#if GIMBAL_NORMAL_USB_LOG && !GIMBAL_MOTOR_TEST
    if (slow_cycle_odd) {
      const joint_diag_context_t diag = {
          .joints = {&Gimbal_Control_Struct.Yaw, &Gimbal_Control_Struct.Pitch1,
                     &Gimbal_Control_Struct.Pitch2, &Gimbal_Control_Struct.J4,
                     &Gimbal_Control_Struct.J5, &Gimbal_Control_Struct.J6,
                     &Gimbal_Control_Struct.J7},
          .ff_applied = {ff_applied[0], ff_applied[1], ff_applied[2],
                         diag_ff_j4, diag_ff_j5, ff_applied[5], ff_applied[6]},
          .robo_enabled = RoboControl_Struct.Robo_Enable,
          .setting_zero = diag_setting_zero,
          .gravity_enabled = Gimbal_Gravity_Feedforward_Enabled,
          .harness_enabled = (Gimbal_J4_Harness_Feedforward_Enabled != 0U ||
                              Gimbal_J6_Harness_Feedforward_Enabled != 0U)
                                 ? 1U
                                 : 0U,
          .rnea_valid = Gimbal_RNEA_State.valid,
          .j4_inertia_sched_enabled =
              Gimbal_Control_Struct.J4.inertia_sched_enabled,
      };
      Joint_Diag_Log_End(&s_normal_log, &diag, Gimbal_Normal_Log_Enabled);
    }
#endif

    /* 一轮任务耗时统计：DWT->CYCCNT 是 170MHz 计数器（见 main.c
       DWT_Init(170)），差值即本周期实际执行的时钟周期数（不含下面的
       vTaskDelayUntil 阻塞时间）。170 cycles = 1us。每 1000
       轮更新一次平均值/最大值，清 0 重计。 */
    {
      uint32_t cycles = DWT->CYCCNT - task_t0;
      float time_us = (float)cycles / 170.0f;

      if (time_us > task_time_max_us)
        task_time_max_us = time_us;

      task_cycles_total += cycles;
      if (++task_cycles_count >= 1000U) {
        task_time_avg_us = (float)task_cycles_total / 170.0f / 1000.0f;
        task_cycles_total = 0U;
        task_cycles_count = 0U;
        task_time_max_us = 0.0f;
      }
    }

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
