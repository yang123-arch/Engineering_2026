#ifndef __Gimbal__
#define __Gimbal__

#include "Motor_DMAIAO_Type.h"
#include "arm_feedforward.h"
#include "joint_calc.h"
#include "main.h"
#include "motor_core.h"
#include "motor_init.h"

/*===| J5 历史标定比例（与单位转换分离）|===
 *      旧驱动按 ±π 解码，读数是现在（按 ±12.5 rad 解码）的 π/12.5 倍。
 *      控制现在使用物理 rad；旧目标和位置环增益用 CONTROL_RATIO 转换。
 *      此历史比例只用于旧控制目标；RNEA 直接使用物理编码器 rad |===*/
#define GIMBAL_J5_LEGACY_ANGLE(angle)                                          \
  ((angle) / MOTOR_DM_DJI_K_Q(MOTOR_DM_4340_Q_LIMIT))

#define GIMBAL_J5_CONTROL_RATIO (4.0f / MOTOR_DM_DJI_K_Q(MOTOR_DM_4340_Q_LIMIT))

/*===| 单关节测试开关（srv/chirp_pid_test.h）|===
 *      1 = 当前按 Gimbal.c 的 Motor_Test 配置测试（现为 J4）；
 *          测试姿态使用旧标定坐标中的 Pitch1=-100°、Pitch2=-45°、J4=-80°，
 *          其余关节为 0°，由 Gimbal.c 统一换算软件零点，
 *          各保持关节由夹具平滑移动到固定姿态。
 *          N 档准备，姿态稳定后 S 档开始，C 档失能。
 *          目标和实际限位、模式及轨迹参数在 Gimbal.c 配置。
 *      0 = 正常运行（所有关节用物理 rad 反馈）|===*/
#ifndef GIMBAL_MOTOR_TEST
#define GIMBAL_MOTOR_TEST 0
#endif
/*===| 7 轴静态重力辨识多姿态采数开关（srv/rnea_test.h）|===
 *      1 = 启用多轴静态姿态序列与保护状态机（C 失能 / N 保持 / S 执行），
 *          自动保留 GIMBAL_NORMAL_USB_LOG 的 500 Hz v4 60 通道遥测；
 *          与 GIMBAL_MOTOR_TEST 互斥。
 *      0 = 正常运行 |===*/
#ifndef GIMBAL_RNEA_TEST
#define GIMBAL_RNEA_TEST 0
#endif
/*===| 纯重力补偿实机手推漂浮测试开关 |===
 *      1 = 取消串联位置/速度 PID、轨迹规划、Stribeck 摩擦前馈与 J4 惯量调度，
 *          仅保留 RNEA 重力补偿 + J4/J6
 * 线束补偿（外加可调轻阻尼/单向软限位墙）； 自动保留 GIMBAL_NORMAL_USB_LOG 的
 * 500 Hz v4 60 通道遥测， Clap 与底盘腿轮保持 0 输出。测试完毕请改回 0
 * 恢复闭环。 0 = 正常运行 |===*/
#ifndef GIMBAL_GRAVITY_FLOAT_TEST
#define GIMBAL_GRAVITY_FLOAT_TEST 1
#endif
#if (GIMBAL_MOTOR_TEST + GIMBAL_RNEA_TEST + GIMBAL_GRAVITY_FLOAT_TEST) > 1
#error                                                                         \
    "GIMBAL_MOTOR_TEST、GIMBAL_RNEA_TEST 与 GIMBAL_GRAVITY_FLOAT_TEST 不可同时为 1"
#endif
/* 控制/下发：Yaw、Pitch1、Pitch2 为 1 kHz；J4/J5/J6/J7/Clap 为 500 Hz。
 * 7 轴静态/普通诊断：500 Hz JustFloat v4（60 通道，244 字节/帧），通道见
 * joint_diag_channels.def。运行时可将 Gimbal_Normal_Log_Enabled 置
 * 0；单关节测试模式自动停用普通日志，仍输出原测试格式。 */
#ifndef GIMBAL_NORMAL_USB_LOG
#define GIMBAL_NORMAL_USB_LOG 1
#endif
#if GIMBAL_NORMAL_USB_LOG && !GIMBAL_MOTOR_TEST
extern volatile uint8_t Gimbal_Normal_Log_Enabled;
#endif
#if GIMBAL_MOTOR_TEST
#include "chirp_pid_test.h"

/* 单关节测试的对外视图：准备/保持算法在 srv 的夹具里（Motor_Test_Rig_Step），
   Gimbal.c 只填槽位表。调试器里看 Gimbal_Test_Rig 的 Slot[]、Block_Mask 等。 */
extern volatile uint8_t Gimbal_Test_Ready;
extern volatile uint8_t Gimbal_Test_Aborted;
/* bit i = 槽位 i 阻塞（槽位下标，不是设备下标） */
extern volatile uint32_t Gimbal_Test_Block_Mask;
extern Motor_Test_Rig_TypeDef Gimbal_Test_Rig;
#endif
#if GIMBAL_RNEA_TEST
#include "rnea_test.h"

/* 7 轴静态辨识采数实例：可在调试器/初始化处修改 Poses/Pose_Count 或查看
 * Pose_Check。 */
extern RNEA_Test_TypeDef Gimbal_RNEA_Test;
#endif

/*===| 云台状态参数枚举 |===*/
typedef enum {
  Gimbal_State_Normal = 0,
  Gimbal_State_Slow = 1,
  Gimbal_State_Aim = 2,
} Gimbal_State_EnumTypedef;

/*===| 云台数据结构体定义 |===*/
typedef struct {
  Gimbal_State_EnumTypedef Gimbal_State; //云台状态
  uint8_t If_Setting_Zero;

  /*===| Yaw单位为rad |===*/
  float Yaw_Feedback; //当前Yaw值

  int16_t Yaw_Encoder_Err; //云台和底盘的编码器偏移角
  float Yaw_Err;           //云台和底盘的偏移角
  float Vision_Yaw_Err;

  /*===| pitch单位为rad |===*/
  float Pitch1_Feedback; //当前Pitch值

  /*===| 各个关节：设备 + PID（joint_calc.h），全部串级 |===*/
  joint_t Yaw;
  joint_t Pitch1;
  joint_t Pitch2;
  joint_t J4;
  joint_t J5; // 物理角度反馈 rad
  joint_t J6;
  joint_t J7;
  joint_t Clap;

  /*===| 发射机构电机数据（未接入设备表，见 Gimbal.c） |===*/
  Motor_Data_StructTypeDef *Fric1;
  Motor_Data_StructTypeDef *Fric2;
  Motor_Data_StructTypeDef *Trigger;
} Gimbal_Control_StructTypeDef;

/* 普通控制默认启用 RNEA，初步辨识模式默认关闭；动态项默认关闭。
   输入为已减软件零点的 Total_Angle_Rad，额外模型偏移默认全 0；
   状态保留原始/缩放/实际前馈和输入有效性。 */
extern volatile uint8_t Gimbal_Gravity_Feedforward_Enabled;
extern volatile uint8_t Gimbal_J4_Harness_Feedforward_Enabled;
extern volatile uint8_t Gimbal_J6_Harness_Feedforward_Enabled;
extern arm_ff_config_t Gimbal_RNEA_Config;
extern arm_ff_state_t Gimbal_RNEA_State;
extern volatile float Gimbal_RNEA_Execution_us;

/* 除 Clap 外云台 7 轴软件限位统一以 motor_init.c 新零点与 v1_1v1_2.urdf 为准
 * [rad]， 供 Gimbal.c (joint_init_limits) 与 RoboControl.c (Limit_float) 共用。
 * 注：Pitch1 经 1:2 同步带传动，此处限位为电机端编码器控制坐标（对应关节端
 * -1.22 ~ +0.345 rad）。 */
#define GIMBAL_YAW_MIN_RAD (-4.36f)
#define GIMBAL_YAW_MAX_RAD (4.36f)
#define GIMBAL_PITCH1_MIN_RAD (-2.44f)
#define GIMBAL_PITCH1_MAX_RAD (0.69f)
#define GIMBAL_PITCH2_MIN_RAD (-1.18f)
#define GIMBAL_PITCH2_MAX_RAD (0.42f)
#define GIMBAL_J4_MIN_RAD (-1.3f)
#define GIMBAL_J4_MAX_RAD (1.3f)
#define GIMBAL_J5_MIN_RAD (-1.07f)
#define GIMBAL_J5_MAX_RAD (1.07f)
#define GIMBAL_J6_MIN_RAD (-1.3f)
#define GIMBAL_J6_MAX_RAD (1.3f)
#define GIMBAL_J7_MIN_RAD (-1.3f)
#define GIMBAL_J7_MAX_RAD (1.3f)

/* Clap 统一坐标（Zero_Offset_Rad = 0）：物理闭合止点约 91.5°、张开止点约
 * 173.6°。 软限位 94°~170°，工作闭合/张开目标 100°/170°，开合状态区分阈值
 * 135°。 */
#define GIMBAL_CLAP_MIN_RAD (94.0f * DEG_TO_RAD)
#define GIMBAL_CLAP_MAX_RAD (170.0f * DEG_TO_RAD)
#define GIMBAL_CLAP_CLOSE_RAD (100.0f * DEG_TO_RAD)
#define GIMBAL_CLAP_OPEN_RAD (170.0f * DEG_TO_RAD)
#define GIMBAL_CLAP_MID_RAD (135.0f * DEG_TO_RAD)

/*===| 云台控制数据结构体 |===*/
extern Gimbal_Control_StructTypeDef Gimbal_Control_Struct;

#endif
