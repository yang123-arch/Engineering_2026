#include "joint_diag_log.h"
#include "USB_Driver.h"
#include <math.h>
#include <string.h>

#ifndef NAN
#define NAN (__builtin_nanf(""))
#endif

_Static_assert(sizeof(float) == 4U, "JustFloat requires 32-bit float");
_Static_assert(JOINT_DIAG_CHANNELS ==
                   4U + JOINT_DIAG_NUM_JOINTS * JOINT_DIAG_CHANNELS_PER_JOINT,
               "v4 channel table must match 4 + 7*8 layout");
_Static_assert(JOINT_DIAG_FRAME_BYTES <= UINT16_MAX, "USB transfer length");
_Static_assert(JOINT_DIAG_q_p1 - JOINT_DIAG_q_yaw == JOINT_DIAG_CHANNELS_PER_JOINT,
               "joint block stride mismatch");
_Static_assert(JOINT_DIAG_q_p2 - JOINT_DIAG_q_p1 == JOINT_DIAG_CHANNELS_PER_JOINT,
               "joint block stride mismatch");
_Static_assert(JOINT_DIAG_q_j4 - JOINT_DIAG_q_p2 == JOINT_DIAG_CHANNELS_PER_JOINT,
               "joint block stride mismatch");
_Static_assert(JOINT_DIAG_q_j5 - JOINT_DIAG_q_j4 == JOINT_DIAG_CHANNELS_PER_JOINT,
               "joint block stride mismatch");
_Static_assert(JOINT_DIAG_q_j6 - JOINT_DIAG_q_j5 == JOINT_DIAG_CHANNELS_PER_JOINT,
               "joint block stride mismatch");
_Static_assert(JOINT_DIAG_q_j7 - JOINT_DIAG_q_j6 == JOINT_DIAG_CHANNELS_PER_JOINT,
               "joint block stride mismatch");
_Static_assert(JOINT_DIAG_temp_j7 - JOINT_DIAG_q_j7 ==
                   JOINT_DIAG_CHANNELS_PER_JOINT - 1U,
               "joint tail stride mismatch");

static float cycles_ms(uint32_t cycles) {
  return (float)cycles * (1000.0f / (float)SystemCoreClock);
}

static float feedback_age(const joint_feedback_t *fb) {
  return fb->feedback_count != 0U
             ? cycles_ms(fb->control_cycle - fb->feedback_cycle)
             : NAN;
}

static float joint_state_bits(const joint_t *j, const joint_diag_submit_t *submit) {
  const joint_feedback_t *f = &j->feedback;
  const PID_Struct_TypeDef *s = &j->speed_pid;
  uint32_t bits = 0U;

  if (f->enabled != 0U)
    bits |= JOINT_DIAG_JSTATE_ENABLED;
  if (f->online != 0U &&
      (f->feedback_count == 0U || feedback_age(f) < 50.0f))
    bits |= JOINT_DIAG_JSTATE_ONLINE;
  if (f->initialized != 0U)
    bits |= JOINT_DIAG_JSTATE_INITIALIZED;
  if (j->control_valid != 0U)
    bits |= JOINT_DIAG_JSTATE_CONTROL_VALID;
  if (submit->valid != 0U)
    bits |= JOINT_DIAG_JSTATE_SUBMIT_VALID;
  if (submit->valid != 0U && submit->status == 0)
    bits |= JOINT_DIAG_JSTATE_SUBMIT_OK;
  if (j->trajectory_enabled != 0U)
    bits |= JOINT_DIAG_JSTATE_TRAJ_EN;
  if (j->friction_enabled != 0U)
    bits |= JOINT_DIAG_JSTATE_FRIC_EN;

  if (s->Output_Max > 0.0f && fabsf(s->Output) >= 0.999f * s->Output_Max)
    bits |= JOINT_DIAG_JSTATE_SAT_SPEED_PID;
  if (s->Output_Max > 0.0f && fabsf(j->output) >= 0.999f * s->Output_Max)
    bits |= JOINT_DIAG_JSTATE_SAT_JOINT_OUT;
  if (submit->valid != 0U && submit->status == 0 &&
      (!isfinite(submit->driver_output) ||
       fabsf(submit->command - submit->driver_output) > 1e-4f))
    bits |= JOINT_DIAG_JSTATE_SAT_DRIVER;
  if (s->I_Output_Max > 0.0f && fabsf(s->I_Output) >= 0.999f * s->I_Output_Max)
    bits |= JOINT_DIAG_JSTATE_SAT_INTEGRAL;
  if (submit->valid != 0U && s->Output_Max > 0.0f &&
      fabsf(submit->command) >= 0.999f * s->Output_Max)
    bits |= JOINT_DIAG_JSTATE_SAT_TOTAL_CMD;
  if (j->trajectory_enabled != 0U &&
      j->trajectory_state == JOINT_TRAJ_OUT_OF_RANGE)
    bits |= JOINT_DIAG_JSTATE_TRAJ_OOR;

  bits |= (((uint32_t)f->error & JOINT_DIAG_JSTATE_ERROR_MASK)
           << JOINT_DIAG_JSTATE_ERROR_SHIFT);
  return (float)bits;
}

static float build_global_flags(const joint_diag_log_t *log,
                                const joint_diag_context_t *ctx) {
  uint32_t drop_16 = log->drop > JOINT_DIAG_GFLAG_DROP_MASK
                         ? JOINT_DIAG_GFLAG_DROP_MASK
                         : log->drop;
  uint32_t bits =
      (ctx->robo_enabled != 0U ? JOINT_DIAG_GFLAG_ROBO_ENABLE : 0U) |
      (ctx->setting_zero != 0U ? JOINT_DIAG_GFLAG_SETTING_ZERO : 0U) |
      (ctx->gravity_enabled != 0U ? JOINT_DIAG_GFLAG_GRAVITY_FF_EN : 0U) |
      (ctx->harness_enabled != 0U ? JOINT_DIAG_GFLAG_HARNESS_FF_EN : 0U) |
      (log->drop != 0U ? JOINT_DIAG_GFLAG_USB_DROP : 0U) |
      (ctx->rnea_valid != 0U ? JOINT_DIAG_GFLAG_RNEA_VALID : 0U) |
      (ctx->j4_inertia_sched_enabled != 0U
           ? JOINT_DIAG_GFLAG_J4_INERTIA_SCHED
           : 0U) |
      (drop_16 << JOINT_DIAG_GFLAG_DROP_SHIFT);
  return (float)bits;
}

void Joint_Diag_Log_Begin(joint_diag_log_t *log) {
  if (log == NULL)
    return;
  uint32_t now = DWT->CYCCNT;
  if (log->clock_started) {
    uint32_t elapsed = now - log->last_cycle;
    log->elapsed_cycles += elapsed;
    log->dt_ms = cycles_ms(elapsed);
  } else {
    log->clock_started = 1U;
    log->dt_ms = 0.0f;
  }
  log->begin_cycle = log->last_cycle = now;
  log->control_ms =
      (float)((double)log->elapsed_cycles * 1000.0 / (double)SystemCoreClock);
  log->time_s = (float)((double)log->elapsed_cycles / (double)SystemCoreClock);
  memset(log->submit, 0, sizeof(log->submit));
  log->cycle_active = 1U;
}

int Joint_Diag_Log_Submit(joint_diag_log_t *log, uint8_t joint_index,
                          motor_device_t *dev, float command) {
  if (joint_index >= JOINT_DIAG_NUM_JOINTS)
    return -1;
  uint32_t cycle = DWT->CYCCNT;
  int status = motor_set_value(dev, command);
  if (log != NULL && log->cycle_active != 0U) {
    joint_diag_submit_t *s = &log->submit[joint_index];
    s->cycle = cycle;
    s->command = command;
    s->status = status;
    s->driver_output = (dev != NULL && status == 0) ? dev->output : NAN;
    s->valid = 1U;
  }
  return status;
}

void Joint_Diag_Log_End(joint_diag_log_t *log, const joint_diag_context_t *ctx,
                        uint8_t enabled) {
  if (log == NULL || log->cycle_active == 0U)
    return;
  log->cycle_active = 0U;

  uint32_t frame = log->frame++;
  if (!enabled || ctx == NULL) {
    log->pending = 0U;
    return;
  }

  /* 上一块可能仍被 CDC 使用，只在本块成功提交后轮换。 */
  uint8_t sent_pending = 0U;
  if (log->pending) {
    if (USB_Send(log->buffers[log->fill], JOINT_DIAG_FRAME_BYTES) != 0U) {
      ++log->drop;
      return;
    }
    log->fill ^= 1U;
    log->pending = 0U;
    sent_pending = 1U;
  }

  float ch[JOINT_DIAG_CHANNELS];
  ch[JOINT_DIAG_version] = (float)JOINT_DIAG_VERSION;
  ch[JOINT_DIAG_frame] = (float)(frame & 0xFFFFFFU);
  ch[JOINT_DIAG_time_s] = log->time_s;
  ch[JOINT_DIAG_global_flags] = build_global_flags(log, ctx);

  for (unsigned i = 0U; i < JOINT_DIAG_NUM_JOINTS; ++i) {
    const unsigned base =
        JOINT_DIAG_q_yaw + i * JOINT_DIAG_CHANNELS_PER_JOINT;
    const joint_t *j = ctx->joints[i];
    const joint_diag_submit_t *s = &log->submit[i];
    if (j == NULL || j->dev == NULL) {
      ch[base + 0U] = NAN;
      ch[base + 1U] = NAN;
      ch[base + 2U] = s->valid ? s->driver_output : NAN;
      ch[base + 3U] = NAN;
      ch[base + 4U] = 0.0f;
      ch[base + 5U] = NAN;
      ch[base + 6U] = 0.0f;
      ch[base + 7U] = NAN;
      continue;
    }
    const joint_feedback_t *f = &j->feedback;
    uint8_t ff_active = ctx->robo_enabled != 0U && ctx->setting_zero == 0U &&
                        s->valid != 0U && j->control_valid != 0U &&
                        f->enabled != 0U;
    ch[base + 0U] = f->position;
    ch[base + 1U] = f->velocity;
    ch[base + 2U] = s->valid ? s->driver_output : NAN;
    ch[base + 3U] = f->torque;
    ch[base + 4U] = ff_active ? ctx->ff_applied[i] : 0.0f;
    ch[base + 5U] = feedback_age(f);
    ch[base + 6U] = joint_state_bits(j, s);
    ch[base + 7U] = (float)f->temperature;
  }

  uint8_t *buffer = log->buffers[log->fill];
  memcpy(buffer, ch, sizeof(ch));
  static const uint8_t tail[4] = {0U, 0U, 0x80U, 0x7FU};
  memcpy(buffer + sizeof(ch), tail, sizeof(tail));
  /* 若本拍开始时刚发出积压帧，本块留到下拍，避免一拍尝试两次发送。 */
  log->pending = 1U;
  if (!sent_pending && USB_Send(buffer, JOINT_DIAG_FRAME_BYTES) == 0U) {
    log->fill ^= 1U;
    log->pending = 0U;
  }
}

#if 0
/* ==================== 原先 96 通道 v3 协议实现（暂时注释保留） ==================== */
static float event_ms(const joint_diag_log_t *log, uint32_t cycle) {
  return log->control_ms + (float)(int32_t)(cycle - log->begin_cycle) *
                               (1000.0f / (float)SystemCoreClock);
}

static float feedback_ms(const joint_diag_log_t *log,
                         const joint_feedback_t *fb) {
  return event_ms(log, fb->control_cycle) - feedback_age(fb);
}

static float saturation(const joint_t *j, const joint_diag_submit_t *submit) {
  const PID_Struct_TypeDef *s = &j->speed_pid, *p = &j->position_pid;
  uint32_t bits = 0U;
  if (s->Output_Max > 0.0f && fabsf(s->Output) >= .999f * s->Output_Max)
    bits |= 1U;
  if (s->Output_Max > 0.0f && fabsf(j->output) >= .999f * s->Output_Max)
    bits |= 2U;
  if (submit->valid && submit->status == 0 &&
      fabsf(submit->command - submit->driver_output) > 1e-4f)
    bits |= 4U;
  if (s->I_Output_Max > 0.0f && fabsf(s->I_Output) >= .999f * s->I_Output_Max)
    bits |= 8U;
  if (p->Output_Max > 0.0f && fabsf(p->Output) >= .999f * p->Output_Max)
    bits |= 16U;
  if (fabsf(p->Output + j->trajectory_velocity_ff) >
      fabsf(p->Output_Max) + 1e-6f)
    bits |= 32U;
  if (s->Output_Max > 0.0f && fabsf(s->K_Output + s->I_Output + s->D_Output +
                                    s->F_Output) > s->Output_Max)
    bits |= 64U;
  if (s->Output_Max > 0.0f &&
      fabsf(s->Output + j->friction_output) > s->Output_Max)
    bits |= 128U;
  if (submit->valid && s->Output_Max > 0.0f &&
      fabsf(submit->command) >= .999f * s->Output_Max)
    bits |= 256U;
  return (float)bits;
}

void Joint_Diag_Log_Begin_V3(joint_diag_log_t *log) {
  uint32_t now = DWT->CYCCNT;
  if (log->clock_started) {
    uint32_t elapsed = now - log->last_cycle;
    log->elapsed_cycles += elapsed;
    log->dt_ms = cycles_ms(elapsed);
  } else {
    log->clock_started = 1U;
    log->dt_ms = 0.0f;
  }
  log->begin_cycle = log->last_cycle = now;
  log->control_ms =
      (float)((double)log->elapsed_cycles * 1000.0 / (double)SystemCoreClock);
  memset(log->submit, 0, sizeof(log->submit));
}

int Joint_Diag_Log_Submit_V3(joint_diag_log_t *log, uint8_t joint_index,
                             motor_device_t *dev, float command) {
  if (joint_index >= 2U)
    return -1;
  joint_diag_submit_t *s = &log->submit[joint_index];
  s->cycle = DWT->CYCCNT;
  s->command = command;
  s->status = motor_set_value(dev, command);
  s->driver_output = dev != NULL && s->status == 0 ? dev->output : NAN;
  s->valid = 1U;
  return s->status;
}

void Joint_Diag_Log_End_V3(joint_diag_log_t *log, const joint_diag_context_t *ctx,
                           uint8_t enabled) {
  /* 原 96 通道 ch0..ch95 打包实现，已由 v4 7 关节 60 通道协议替代。 */
  (void)log;
  (void)ctx;
  (void)enabled;
}
#endif
