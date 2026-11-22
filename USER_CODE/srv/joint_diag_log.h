#ifndef JOINT_DIAG_LOG_H
#define JOINT_DIAG_LOG_H

#include "joint_calc.h"

enum {
#define JOINT_DIAG_CHANNEL(name, unit) JOINT_DIAG_##name,
#include "joint_diag_channels.def"
#undef JOINT_DIAG_CHANNEL
  JOINT_DIAG_CHANNELS
};
#define JOINT_DIAG_VERSION 3U
#define JOINT_DIAG_FRAME_BYTES ((JOINT_DIAG_CHANNELS + 1U) * sizeof(float))

typedef struct {
  uint32_t cycle;
  float command, driver_output;
  int status;
  uint8_t valid;
} joint_diag_submit_t;

typedef struct {
  uint64_t elapsed_cycles;
  uint32_t begin_cycle, last_cycle, frame, drop;
  float control_ms, dt_ms;
  joint_diag_submit_t submit[2]; /* 0=Pitch2，1=Pitch1 */
  uint8_t clock_started, fill, pending;
  uint8_t buffers[2][JOINT_DIAG_FRAME_BYTES];
} joint_diag_log_t;

typedef struct {
  const joint_t *pitch2, *pitch1;
  float target2, target1, smooth_start;
  float gravity_model2, gravity_model1;
  float gravity_applied2, gravity_applied1;
  float other_q[5]; /* yaw/J4/J5/J6/J7，控制实际使用的快照 */
  int trajectory_result;
  uint8_t robo_enabled, setting_zero, gravity_enabled;
  uint8_t gimbal_state, controller_source;
} joint_diag_context_t;

/* 仅单个控制任务调用。Begin 不发送；End 只尝试一次非阻塞发送。
 * USB 无复制，双缓冲在发送完成前不重写；忙时保留一帧并计数丢帧。 */
void Joint_Diag_Log_Begin(joint_diag_log_t *log);
int Joint_Diag_Log_Submit(joint_diag_log_t *log, uint8_t joint_index,
                          motor_device_t *dev, float command);
void Joint_Diag_Log_End(joint_diag_log_t *log, const joint_diag_context_t *ctx,
                       uint8_t enabled);
#endif
