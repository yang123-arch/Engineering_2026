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
#define GIMBAL_MOTOR_TEST 1
#endif
/* 控制/下发：Yaw、Pitch1、Pitch2 为 1 kHz；J4/J5/J6/J7/Clap 为 500 Hz。
 * 普通模式 Pitch2/Pitch1 诊断：1 kHz JustFloat，通道见
 * joint_diag_channels.def。 运行时可将 Gimbal_Normal_Log_Enabled 置
 * 0；测试模式仍只输出原测试日志。 */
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
  float Yaw_Target;   //目标Yaw值
  float Yaw_Feedback; //当前Yaw值

  int16_t Yaw_Encoder_Err; //云台和底盘的编码器偏移角
  float Yaw_Err;           //云台和底盘的偏移角
  float Vision_Yaw_Err;

  /*===| pitch单位为rad |===*/
  float Pitch1_Target;   //目标Pitch值
  float Pitch1_Feedback; //当前Pitch值

  float Pitch2_Target;
  float J4_Target;
  float J5_Target;
  float J6_Target;
  float J7_Target;
  float Clap_Target;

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
extern arm_ff_config_t Gimbal_RNEA_Config;
extern arm_ff_state_t Gimbal_RNEA_State;
extern volatile float Gimbal_RNEA_Execution_us;

/*===| 云台控制数据结构体 |===*/
extern Gimbal_Control_StructTypeDef Gimbal_Control_Struct;

#endif
