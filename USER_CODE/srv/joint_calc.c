#include "joint_calc.h"
#include "arm_math.h"
#include <math.h>

void joint_init_position(joint_t *j, float kp, float ki, float kd, float kf,
                         float i_max, float out_max) {
  PID_Init(&j->position_pid, kp, ki, kd, kf, i_max, out_max);
}

void joint_init_speed(joint_t *j, float kp, float ki, float kd, float kf,
                      float i_max, float out_max) {
  PID_Init(&j->speed_pid, kp, ki, kd, kf, i_max, out_max);
}

static uint8_t friction_valid(const joint_friction_params_t *p) {
  return p != NULL && isfinite(p->Fc_Nm) && isfinite(p->Fs_Nm) &&
         isfinite(p->Vs_RadS) && isfinite(p->Fv_NmPerRadS) &&
         isfinite(p->Veps_RadS) && isfinite(p->Max_Nm) &&
         p->Fc_Nm >= 0.0f && p->Fs_Nm >= p->Fc_Nm &&
         p->Vs_RadS > 0.0f && p->Fv_NmPerRadS >= 0.0f &&
         p->Veps_RadS > 0.0f && p->Max_Nm > 0.0f;
}

int joint_init_friction(joint_t *j, const joint_friction_params_t *params) {
  if (j == NULL)
    return -1;
  j->friction_enabled = 0U;
  j->friction_output = 0.0f;
  if (j->dev == NULL || j->dev->output_is_torque_nm == 0U || !friction_valid(params))
    return -1;
  j->friction = *params;
  j->friction_enabled = 1U;
  return 0;
}

float joint_friction_feedforward(const joint_t *j, float velocity_ref_rad_s) {
  if (j == NULL || j->friction_enabled == 0U ||
      !isfinite(velocity_ref_rad_s) || !friction_valid(&j->friction))
    return 0.0f;
  const joint_friction_params_t *p = &j->friction;
  float v = fabsf(velocity_ref_rad_s);
  float ratio = v / p->Vs_RadS;
  /* 限制指数输入，避免极端速度下的平方溢出影响 CMSIS 的快速近似。 */
  float exponent = -fminf(ratio * ratio, 80.0f);
  float decay;
  arm_vexp_f32(&exponent, &decay, 1U);
  float coefficients[3] = {p->Fc_Nm, p->Fs_Nm - p->Fc_Nm, p->Fv_NmPerRadS};
  float blend = fminf(v / p->Veps_RadS, 1.0f);
  float basis[3] = {blend, decay * blend, v};
  float magnitude;
  arm_dot_prod_f32(coefficients, basis, 3U, &magnitude);
  return copysignf(fminf(magnitude, p->Max_Nm), velocity_ref_rad_s);
}

int joint_init_trajectory(joint_t *j, const Trajectory_Limits_TypeDef *limits,
                          float q_initial, float dt_s) {
  if (j == NULL)
    return -1;

  j->trajectory_enabled = 0U;
  j->trajectory_dt_s = 0.0f;
  j->trajectory_position_ref = 0.0f;
  j->trajectory_velocity_ff = 0.0f;
  j->trajectory_acceleration_ref = 0.0f;

  if (limits == NULL || !isfinite(q_initial) || !isfinite(dt_s) ||
      !(dt_s > 0.0f) ||
      Trajectory_Init(&j->trajectory, limits, q_initial) < 0)
    return -1;

  j->trajectory_dt_s = dt_s;
  j->trajectory_position_ref = j->trajectory.q_ref;
  j->trajectory_velocity_ff = j->trajectory.v_ref;
  j->trajectory_acceleration_ref = j->trajectory.a_ref;
  j->trajectory_enabled = 1U;
  return 0;
}

void joint_disable_trajectory(joint_t *j) {
  if (j == NULL)
    return;
  j->trajectory_enabled = 0U;
  j->trajectory_velocity_ff = 0.0f;
  j->trajectory_acceleration_ref = 0.0f;
}

static int joint_update_trajectory(joint_t *j, float target, float position,
                                   uint8_t control_enabled) {
  if (j == NULL || j->trajectory_enabled == 0U)
    return 0;

  Trajectory_Result_EnumTypeDef result;
  if (j->dev == NULL || j->dev->enabled == 0U || control_enabled == 0U) {
    /* 失能期间不让参考轨迹在后台走；重新使能时从当前反馈平滑起步。 */
    result = Trajectory_Reset(&j->trajectory, position, 0.0f);
  } else {
    result = Trajectory_Step(&j->trajectory, target, j->trajectory_dt_s);
  }
  if (result < 0)
    return -1;

  j->trajectory_position_ref = j->trajectory.q_ref;
  j->trajectory_velocity_ff = j->trajectory.v_ref;
  j->trajectory_acceleration_ref = j->trajectory.a_ref;
  return 0;
}

void joint_reset(joint_t *j) {
  if (j == NULL)
    return;
  j->position_pid.I_Output = 0.0f;
  j->speed_pid.I_Output = 0.0f;
  j->friction_output = 0.0f;
  j->trajectory_velocity_ff = 0.0f;
  j->trajectory_acceleration_ref = 0.0f;
  j->output = 0.0f;
}

float joint_calc_speed(joint_t *j, float speed_ref_rad_s,
                       float speed_feedback_rad_s, uint8_t control_enabled) {
  if (j == NULL || j->dev == NULL)
    return 0.0f;
  if (!isfinite(speed_ref_rad_s) || !isfinite(speed_feedback_rad_s)) {
    joint_reset(j);
    return 0.0f;
  }
  /* 失能时继续刷新时基，恢复后不会把整段停机时间积分进去。 */
  PID_Position_Calculate(&j->speed_pid, speed_ref_rad_s, speed_feedback_rad_s);
  if (j->dev->enabled == 0U || control_enabled == 0U) {
    joint_reset(j);
    return 0.0f;
  }
  j->friction_output = joint_friction_feedforward(j, j->speed_pid.Target);
  float limit = fabsf(j->speed_pid.Output_Max);
  j->output = fmaxf(-limit, fminf(limit, j->speed_pid.Output + j->friction_output));
  return j->output;
}

float joint_calc(joint_t *j, float target) {
  return joint_calc_enabled(j, target, 1U);
}

float joint_calc_enabled(joint_t *j, float target, uint8_t control_enabled) {
  if (j == NULL || j->dev == NULL)
    return 0.0f;
  const motor_data_t *data = &j->dev->data;
  float speed_set = target;
  if (j->mode == JOINT_MODE_CASCADE) {
    float position = j->position_fb != NULL ? *j->position_fb : data->Total_Angle_Rad;
    if (!isfinite(target) || !isfinite(position)) {
      joint_reset(j);
      return 0.0f;
    }

    if (j->trajectory_enabled != 0U) {
      if (joint_update_trajectory(j, target, position, control_enabled) != 0) {
        joint_reset(j);
        return 0.0f;
      }
      /* 轨迹 q_ref 进位置环，解析 v_ref 作为速度环的同单位前馈。 */
      PID_Position_Calculate(&j->position_pid,
                             j->trajectory_position_ref, position);
      speed_set = j->position_pid.Output + j->trajectory_velocity_ff;

      /* 轨迹速度和位置反馈共同构成速度目标，仍受位置环速度上限约束。 */
      float speed_limit = fabsf(j->position_pid.Output_Max);
      if (isfinite(speed_limit) && speed_limit >= 0.0f)
        speed_set = fmaxf(-speed_limit, fminf(speed_limit, speed_set));
    } else {
      j->trajectory_position_ref = target;
      j->trajectory_velocity_ff = 0.0f;
      j->trajectory_acceleration_ref = 0.0f;
      PID_Position_Calculate(&j->position_pid, target, position);
      speed_set = j->position_pid.Output;
    }
  }
  return joint_calc_speed(j, speed_set, data->Velocity_RadS, control_enabled);
}
