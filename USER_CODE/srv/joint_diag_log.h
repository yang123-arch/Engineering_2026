#ifndef JOINT_DIAG_LOG_H
#define JOINT_DIAG_LOG_H

#include "joint_calc.h"

enum {
#define JOINT_DIAG_CHANNEL(name, unit) JOINT_DIAG_##name,
#include "joint_diag_channels.def"
#undef JOINT_DIAG_CHANNEL
  JOINT_DIAG_CHANNELS
};
#define JOINT_DIAG_VERSION 4U
#define JOINT_DIAG_NUM_JOINTS 7U
#define JOINT_DIAG_CHANNELS_PER_JOINT 8U
#define JOINT_DIAG_FRAME_BYTES ((JOINT_DIAG_CHANNELS + 1U) * sizeof(float))

/* 全局状态位（编码至 global_flags，低 24 位保持 float32 整数精确性） */
#define JOINT_DIAG_GFLAG_ROBO_ENABLE (1U << 0U)
#define JOINT_DIAG_GFLAG_SETTING_ZERO (1U << 1U)
#define JOINT_DIAG_GFLAG_GRAVITY_FF_EN (1U << 2U)
#define JOINT_DIAG_GFLAG_HARNESS_FF_EN (1U << 3U)
#define JOINT_DIAG_GFLAG_USB_DROP (1U << 4U)
#define JOINT_DIAG_GFLAG_RNEA_VALID (1U << 5U)
#define JOINT_DIAG_GFLAG_J4_INERTIA_SCHED (1U << 6U)
#define JOINT_DIAG_GFLAG_DROP_SHIFT 8U
#define JOINT_DIAG_GFLAG_DROP_MASK 0xFFFFU

/* 单关节状态与限幅位（编码至 state_bits_<j>，低 24 位保持 float32 整数精确性） */
#define JOINT_DIAG_JSTATE_ENABLED (1U << 0U)
#define JOINT_DIAG_JSTATE_ONLINE (1U << 1U)
#define JOINT_DIAG_JSTATE_INITIALIZED (1U << 2U)
#define JOINT_DIAG_JSTATE_CONTROL_VALID (1U << 3U)
#define JOINT_DIAG_JSTATE_SUBMIT_VALID (1U << 4U)
#define JOINT_DIAG_JSTATE_SUBMIT_OK (1U << 5U)
#define JOINT_DIAG_JSTATE_TRAJ_EN (1U << 6U)
#define JOINT_DIAG_JSTATE_FRIC_EN (1U << 7U)
#define JOINT_DIAG_JSTATE_SAT_SPEED_PID (1U << 8U)
#define JOINT_DIAG_JSTATE_SAT_JOINT_OUT (1U << 9U)
#define JOINT_DIAG_JSTATE_SAT_DRIVER (1U << 10U)
#define JOINT_DIAG_JSTATE_SAT_INTEGRAL (1U << 11U)
#define JOINT_DIAG_JSTATE_SAT_TOTAL_CMD (1U << 12U)
#define JOINT_DIAG_JSTATE_TRAJ_OOR (1U << 13U)
#define JOINT_DIAG_JSTATE_ERROR_SHIFT 16U
#define JOINT_DIAG_JSTATE_ERROR_MASK 0xFFU

typedef struct {
  uint32_t cycle;
  float command, driver_output;
  int status;
  uint8_t valid;
} joint_diag_submit_t;

typedef struct {
  uint64_t elapsed_cycles;
  uint32_t begin_cycle, last_cycle, frame, drop;
  float control_ms, dt_ms, time_s;
  joint_diag_submit_t submit[JOINT_DIAG_NUM_JOINTS]; /* 0..6: Yaw, Pitch1, Pitch2, J4, J5, J6, J7 */
  uint8_t clock_started, fill, pending, cycle_active;
  uint8_t buffers[2][JOINT_DIAG_FRAME_BYTES];
} joint_diag_log_t;

typedef struct {
  const joint_t *joints[JOINT_DIAG_NUM_JOINTS]; /* 0..6: Yaw, Pitch1, Pitch2, J4, J5, J6, J7 */
  float ff_applied[JOINT_DIAG_NUM_JOINTS];      /* 各轴本拍输入前馈[N·m]（重力+线束） */
  uint8_t robo_enabled, setting_zero;
  uint8_t gravity_enabled, harness_enabled;
  uint8_t rnea_valid, j4_inertia_sched_enabled;
} joint_diag_context_t;

/* 仅单个控制任务调用。Begin 在采样拍（500 Hz）启动记录；奇数 1 kHz 拍的 Submit
 * 照常执行 motor_set_value 但不覆盖采样快照；End 只在 Begin 激活拍尝试一次非阻塞发送。
 * USB 无复制，双缓冲在发送完成前不重写；忙时保留一帧并计数丢帧。 */
void Joint_Diag_Log_Begin(joint_diag_log_t *log);
int Joint_Diag_Log_Submit(joint_diag_log_t *log, uint8_t joint_index,
                          motor_device_t *dev, float command);
void Joint_Diag_Log_End(joint_diag_log_t *log, const joint_diag_context_t *ctx,
                       uint8_t enabled);
#endif
