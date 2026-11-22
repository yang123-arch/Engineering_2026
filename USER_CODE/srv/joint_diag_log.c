#include "joint_diag_log.h"
#include "USB_Driver.h"
#include <math.h>
#include <string.h>

#ifndef NAN
#define NAN (__builtin_nanf(""))
#endif

_Static_assert(sizeof(float) == 4U, "JustFloat requires 32-bit float");
_Static_assert(JOINT_DIAG_FRAME_BYTES <= UINT16_MAX, "USB transfer length");

static float cycles_ms(uint32_t cycles) {
  return (float)cycles * (1000.0f / (float)SystemCoreClock);
}

static float event_ms(const joint_diag_log_t *log, uint32_t cycle) {
  return log->control_ms + (float)(int32_t)(cycle - log->begin_cycle) *
                               (1000.0f / (float)SystemCoreClock);
}

static float feedback_age(const joint_feedback_t *fb) {
  return fb->feedback_count != 0U
             ? cycles_ms(fb->control_cycle - fb->feedback_cycle)
             : NAN;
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
  /* RNEA is added after joint_calc. The final bounded request can reach the
     joint limit while the PID/friction intermediate outputs remain below it. */
  if (submit->valid && s->Output_Max > 0.0f &&
      fabsf(submit->command) >= .999f * s->Output_Max)
    bits |= 256U;
  return (float)bits;
}

void Joint_Diag_Log_Begin(joint_diag_log_t *log) {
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

int Joint_Diag_Log_Submit(joint_diag_log_t *log, uint8_t joint_index,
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

void Joint_Diag_Log_End(joint_diag_log_t *log, const joint_diag_context_t *ctx,
                        uint8_t enabled) {
  uint32_t frame = log->frame++;
  if (!enabled) {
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
  const joint_t *p2 = ctx->pitch2, *p1 = ctx->pitch1;
  const joint_diag_submit_t *s2 = &log->submit[0], *s1 = &log->submit[1];
  const joint_feedback_t *f2 = &p2->feedback, *f1 = &p1->feedback;
  float execution_ms = cycles_ms(DWT->CYCCNT - log->begin_cycle);
  uint32_t flags =
      (ctx->robo_enabled != 0U) | ((ctx->setting_zero != 0U) << 1U) |
      ((ctx->gravity_enabled != 0U) << 2U) | ((f2->enabled != 0U) << 3U) |
      ((f2->online != 0U) << 4U) | ((f2->initialized != 0U) << 5U) |
      ((p2->trajectory_enabled != 0U) << 6U) |
      ((p2->friction_enabled != 0U) << 7U) | ((f1->enabled != 0U) << 8U) |
      ((f1->online != 0U) << 9U) | ((f1->initialized != 0U) << 10U) |
      ((s2->valid != 0U) << 11U) | ((s1->valid != 0U) << 12U) |
      ((p1->control_valid != 0U) << 13U);
  float ch[JOINT_DIAG_CHANNELS];
#define SET(name, value) ch[JOINT_DIAG_##name] = (float)(value)
  SET(version, JOINT_DIAG_VERSION);
  SET(frame, frame & 0xFFFFFFU);
  SET(control_ms, log->control_ms);
  SET(control_dt_ms, log->dt_ms);
  SET(execution_ms, execution_ms);
  SET(p2_control_ms, event_ms(log, f2->control_cycle));
  SET(p2_submit_ms, s2->valid ? event_ms(log, s2->cycle) : NAN);
  SET(p2_feedback_ms, feedback_ms(log, f2));
  SET(p2_feedback_age_ms, feedback_age(f2));
  SET(p2_feedback_seq, f2->feedback_count & 0xFFFFFFU);
  SET(usb_drop, log->drop & 0xFFFFFFU);
  SET(flags, flags);
  SET(gimbal_state, ctx->gimbal_state);
  SET(controller_source, ctx->controller_source);
  SET(smooth_start, ctx->smooth_start);
  SET(p2_trajectory_result, ctx->trajectory_result);
  SET(p2_target, ctx->target2);
  SET(p2_qref, p2->control_valid ? p2->position_pid.Target : NAN);
  SET(p2_vref, p2->trajectory_velocity_ff);
  SET(p2_aref, p2->trajectory_acceleration_ref);
  SET(p2_q, f2->position);
  SET(p2_v, f2->velocity);
  SET(p2_raw_q, f2->raw_position);
  SET(p2_v_est, f2->estimated_velocity);
  SET(p2_tau_feedback, f2->torque);
  SET(p2_q_error, p2->control_valid ? p2->position_pid.Error : NAN);
  SET(p2_position_output, p2->position_pid.Output);
  SET(p2_speed_target, p2->speed_pid.Target);
  SET(p2_speed_error, p2->speed_pid.Error);
  SET(p2_p, p2->speed_pid.K_Output);
  SET(p2_i, p2->speed_pid.I_Output);
  SET(p2_d, p2->speed_pid.D_Output);
  SET(p2_f, p2->speed_pid.F_Output);
  SET(p2_pid_output, p2->speed_pid.Output);
  SET(p2_friction, p2->friction_output);
  SET(p2_joint_output, p2->output);
  SET(p2_gravity_model, ctx->gravity_model2);
  SET(p2_gravity_applied, ctx->robo_enabled && !ctx->setting_zero &&
                                  ctx->trajectory_result == 0 && s2->valid
                              ? ctx->gravity_applied2
                              : 0.0f);
  SET(p2_command, s2->valid ? s2->command : NAN);
  SET(p2_driver_output, s2->valid ? s2->driver_output : NAN);
  SET(p2_send_status, s2->valid ? s2->status : NAN);
  SET(p2_saturation, saturation(p2, s2));
  SET(p2_motor_state, f2->error);
  SET(p2_temperature, f2->temperature);
  SET(p2_kp, p2->speed_pid.Kp);
  SET(p2_ki, p2->speed_pid.Ki);
  SET(p2_kpp, p2->position_pid.Kp);
  SET(p2_output_limit, p2->speed_pid.Output_Max);
  SET(p2_integral_limit, p2->speed_pid.I_Output_Max);
  SET(p2_vmax, p2->trajectory_enabled ? p2->trajectory.limits.v_max : NAN);
  SET(p2_amax, p2->trajectory_enabled ? p2->trajectory.limits.a_max : NAN);
  SET(p2_position_limit, p2->position_pid.Output_Max);
  SET(p2_zero, f2->zero_offset);
  SET(p2_pid_dt_ms, 1000.0f * p2->speed_pid.Dt);
  SET(p2_control_valid, p2->control_valid);
  SET(p1_target, ctx->target1);
  SET(p1_q, f1->position);
  SET(p1_q_error, p1->control_valid ? p1->position_pid.Error : NAN);
  SET(p1_v, f1->velocity);
  SET(p1_speed_target, p1->speed_pid.Target);
  SET(p1_p, p1->speed_pid.K_Output);
  SET(p1_i, p1->speed_pid.I_Output);
  SET(p1_d, p1->speed_pid.D_Output);
  SET(p1_pid_output, p1->speed_pid.Output);
  SET(p1_joint_output, p1->output);
  SET(p1_gravity_model, ctx->gravity_model1);
  SET(p1_gravity_applied, ctx->robo_enabled && !ctx->setting_zero && s1->valid
                              ? ctx->gravity_applied1
                              : 0.0f);
  SET(p1_command, s1->valid ? s1->command : NAN);
  SET(p1_driver_output, s1->valid ? s1->driver_output : NAN);
  SET(p1_tau_feedback, f1->torque);
  SET(p1_feedback_ms, feedback_ms(log, f1));
  SET(p1_feedback_age_ms, feedback_age(f1));
  SET(p1_feedback_seq, f1->feedback_count & 0xFFFFFFU);
  SET(p1_send_status, s1->valid ? s1->status : NAN);
  SET(p1_saturation, saturation(p1, s1));
  SET(p1_motor_state, f1->error);
  SET(p1_kp, p1->speed_pid.Kp);
  SET(p1_ki, p1->speed_pid.Ki);
  SET(p1_kpp, p1->position_pid.Kp);
  SET(p1_zero, f1->zero_offset);
  SET(yaw_q, ctx->other_q[0]);
  SET(j4_q, ctx->other_q[1]);
  SET(j5_q, ctx->other_q[2]);
  SET(j6_q, ctx->other_q[3]);
  SET(j7_q, ctx->other_q[4]);
  SET(p2_friction_veps, p2->friction.Veps_RadS);
  SET(p2_friction_fc, p2->friction.Fc_Nm);
  SET(p2_friction_fs, p2->friction.Fs_Nm);
  SET(p2_friction_fv, p2->friction.Fv_NmPerRadS);
  SET(p2_friction_vs, p2->friction.Vs_RadS);
  SET(p2_friction_limit, p2->friction.Max_Nm);
  SET(p2_target_filter, p2->speed_pid.Targer_LowPass_K);
  SET(p2_kd, p2->speed_pid.Kd);
  SET(p2_kf, p2->speed_pid.Kf);
  SET(p1_target_error, ctx->target1 - f1->position);
  SET(p2_target_error, ctx->target2 - f2->position);
#undef SET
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
