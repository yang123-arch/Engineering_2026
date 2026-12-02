#ifndef __JOINT_CALC_H__
#define __JOINT_CALC_H__

#include "Inertia_scheduling.h"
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

typedef enum {
  JOINT_TRAJ_OFF = 0,          /* 未启用在线轨迹 */
  JOINT_TRAJ_WAIT_INIT = 1,    /* 已配置参数，等待首帧位置反馈 */
  JOINT_TRAJ_OUT_OF_RANGE = 2, /* 实测位置越出硬故障限位，保护置 0 */
  JOINT_TRAJ_READY = 3,        /* 参考轨迹已同步且正常步进/保持 */
} joint_traj_state_t;

typedef struct {
  motor_device_t *dev;
  joint_mode_t mode;
  const float *position_fb; // 可选 rad 反馈；NULL 使用 Total_Angle_Rad
  float q_target;           // 本拍目标：CASCADE 为位置[rad]，SPEED 为速度[rad/s]
  float q_min;              // 目标软限位下限[rad]
  float q_max;              // 目标软限位上限[rad]
  float q_fault_min;        // 实测位置硬故障下限[rad]
  float q_fault_max;        // 实测位置硬故障上限[rad]
  uint8_t limit_enabled;    // 1=启用目标限幅[q_min, q_max]
  uint8_t fault_limit_enabled; // 1=启用独立硬故障限位[q_fault_min, q_fault_max]
  PID_Struct_TypeDef position_pid;
  PID_Struct_TypeDef speed_pid;
  Inertia_Sched_Params_TypeDef inertia_sched;
  Inertia_Sched_State_TypeDef inertia_state;
  uint8_t inertia_sched_enabled;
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
  uint8_t trajectory_synced; // 1=已经以有效实测位置完成 Trajectory_Init
  uint8_t trajectory_state;  // joint_traj_state_t

  joint_feedback_t feedback; // 最近一次 joint_calc 使用的实际反馈快照
  uint8_t control_valid;     // 本次 joint_calc 完成；失败时 PID 观察值可能仍是上一拍

  float output;            // 速度 PID + 摩擦补偿，受速度环输出限幅约束
} joint_t;

/* PID 的积分和微分时间基准均为秒；参数直接使用 SI 单位。 */
void joint_init_position(joint_t *j, float kp, float ki, float kd, float kf,
                         float i_max, float out_max);
void joint_init_speed(joint_t *j, float kp, float ki, float kd, float kf,
                      float i_max, float out_max);

/* 配置目标软限位 [q_min, q_max]；成功返回 0 并置 limit_enabled=1。
 * 若尚未单独配置故障硬限位，则轨迹边界同步使用 [q_min, q_max]。 */
int joint_init_limits(joint_t *j, float q_min, float q_max);

/* 可选配置更宽的实测位置硬故障边界 [q_fault_min, q_fault_max]；
 * 允许在软限位外、硬限位内温和拉回工作区，仅在越过硬限位时断输出。 */
int joint_init_fault_limits(joint_t *j, float q_fault_min, float q_fault_max);

/* 成功返回 0 并置 friction_enabled=1；NULL/非法参数/原始输出设备返回 -1 并关闭补偿。
 * 在控制启动前调用；friction_enabled=0 可手动停用，参数保留。 */
int joint_init_friction(joint_t *j, const joint_friction_params_t *params);
float joint_friction_feedforward(const joint_t *j, float velocity_ref_rad_s);

/* 配置速度环惯量调度并启用速度环条件抗饱和；成功返回 0 并置 inertia_sched_enabled=1。 */
int joint_init_inertia_scheduling(joint_t *j,
                                  const Inertia_Sched_Params_TypeDef *params);
void joint_disable_inertia_scheduling(joint_t *j);
int joint_update_inertia_scheduling(joint_t *j, float j_link_kg_m2,
                                    float dt_s);

/* 配置在线轨迹参数（v_max, a_max, dt_s）并启用轨迹，不依赖此时是否已有反馈。
 * 必须先调用 joint_init_limits()；首帧同步与超限门控在 joint_calc() 内完成。 */
int joint_init_trajectory(joint_t *j, float v_max, float a_max, float dt_s);
void joint_disable_trajectory(joint_t *j);

float joint_calc(joint_t *j);

/* 纯重力漂浮测试专用：原子锁存当前反馈、清零 PID/轨迹/摩擦状态并刷新时基，
 * 仅叠加可选轻粘性阻尼与单向软限位缓冲，使能且初始化有效时置 control_valid=1。 */
float joint_calc_gravity_float(joint_t *j, float viscous_damping,
                               float limit_stiffness, float limit_damping);

/* 供轨迹/扫频共用同一速度环和摩擦补偿，输入均为 rad/s。
 * control_enabled=0 或设备失能时仍更新 PID 时基，清积分并输出 0。 */
float joint_calc_speed(joint_t *j, float speed_ref_rad_s,
                       float speed_feedback_rad_s, uint8_t control_enabled);
void joint_reset(joint_t *j);

#endif
