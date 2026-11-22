#ifndef __JOINT_CALC_H__
#define __JOINT_CALC_H__

#include "PID.h"
#include "Stribeck.h"
#include "Trajectory_occurs.h"
#include "motor_core.h"

/* 控制输入统一为 SI；力矩型设备输出 N·m，DJI_LEGACY 仍为电调原始值。 */
typedef enum {
  JOINT_MODE_SPEED = 0, // target: rad/s
  JOINT_MODE_CASCADE,   // target: rad，位置环输出 rad/s
} joint_mode_t;

/* 保留关节初始化使用的类型名；模型参数定义归 common/Stribeck。 */
typedef Stribeck_Params_TypeDef joint_friction_params_t;

/* 控制计算入口一次性锁存反馈；q/v/力矩/序号来自同一个接收快照。
 * 仅关中断复制标量，PID 和 USB 均在临界区外运行。 */
typedef struct {
  float position, velocity, torque, raw_position, estimated_velocity;
  float zero_offset;
  uint32_t control_cycle, feedback_cycle, feedback_count;
  uint8_t online, error, initialized, enabled;
  int8_t temperature;
} joint_feedback_t;

typedef struct {
  motor_device_t *dev;
  joint_mode_t mode;
  const float *position_fb; // 可选 rad 反馈；NULL 使用 Total_Angle_Rad
  PID_Struct_TypeDef position_pid;
  PID_Struct_TypeDef speed_pid;
  joint_friction_params_t friction;
  uint8_t friction_enabled; // joint_t 用 {0} 初始化；未调用 joint_init_friction 时为 0
  float friction_output;    // 本拍摩擦前馈[N·m]，失能时为 0

  /* 轨迹前馈：未调用 joint_init_trajectory 时完全不参与控制。
   * q_ref 用于位置环，v_ref 加到位置环输出后作为速度环目标。 */
  Trajectory_StructTypeDef trajectory;
  float trajectory_dt_s;
  float trajectory_position_ref;
  float trajectory_velocity_ff;
  float trajectory_acceleration_ref;
  uint8_t trajectory_enabled;

  joint_feedback_t feedback; // 最近一次 joint_calc 使用的实际反馈快照
  uint8_t control_valid;     // 本次 joint_calc 完成；失败时 PID 观察值可能仍是上一拍

  float output;            // 速度 PID + 摩擦补偿，受速度环输出限幅约束
} joint_t;

/* PID 的积分和微分时间基准均为秒；参数直接使用 SI 单位。 */
void joint_init_position(joint_t *j, float kp, float ki, float kd, float kf,
                         float i_max, float out_max);
void joint_init_speed(joint_t *j, float kp, float ki, float kd, float kf,
                      float i_max, float out_max);

/* 成功返回 0 并置 friction_enabled=1；NULL/非法参数/原始输出设备返回 -1 并关闭补偿。
 * 在控制启动前调用；friction_enabled=0 可手动停用，参数保留。 */
int joint_init_friction(joint_t *j, const joint_friction_params_t *params);
float joint_friction_feedforward(const joint_t *j, float velocity_ref_rad_s);

/* 成功返回 0 并启用在线轨迹；失败返回 -1 并保持关闭。
 * q_initial 通常使用当前反馈，dt_s 是 joint_calc 的调用周期。 */
int joint_init_trajectory(joint_t *j, const Trajectory_Limits_TypeDef *limits,
                          float q_initial, float dt_s);
void joint_disable_trajectory(joint_t *j);

float joint_calc(joint_t *j, float target);
float joint_calc_enabled(joint_t *j, float target, uint8_t control_enabled);

/* 供轨迹/扫频共用同一速度环和摩擦补偿，输入均为 rad/s。
 * control_enabled=0 或设备失能时仍更新 PID 时基，清积分并输出 0。 */
float joint_calc_speed(joint_t *j, float speed_ref_rad_s,
                       float speed_feedback_rad_s, uint8_t control_enabled);
void joint_reset(joint_t *j);

#endif
