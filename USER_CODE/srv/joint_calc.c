#include "joint_calc.h"
#include "DWT.h"
#include <math.h>

void joint_init_position(joint_t *j, float kp, float ki, float kd, float kf,
                         float i_max, float out_max) {
  PID_Init(&j->position_pid, kp, ki, kd, kf, i_max, out_max);
}

void joint_init_speed(joint_t *j, float kp, float ki, float kd, float kf,
                      float i_max, float out_max) {
  PID_Init(&j->speed_pid, kp, ki, kd, kf, i_max, out_max);
}

static void joint_sync_trajectory_bounds(joint_t *j) {
  if (j == NULL || j->limit_enabled == 0U)
    return;
  j->trajectory.limits.q_min =
      j->fault_limit_enabled != 0U ? j->q_fault_min : j->q_min;
  j->trajectory.limits.q_max =
      j->fault_limit_enabled != 0U ? j->q_fault_max : j->q_max;
}

int joint_init_limits(joint_t *j, float q_min, float q_max) {
  if (j == NULL || !isfinite(q_min) || !isfinite(q_max) || !(q_min < q_max) ||
      !isfinite(q_max - q_min))
    return -1;
  if (j->fault_limit_enabled != 0U &&
      (j->q_fault_min > q_min || j->q_fault_max < q_max))
    return -1;

  j->q_min = q_min;
  j->q_max = q_max;
  j->limit_enabled = 1U;
  if (j->trajectory_enabled != 0U) {
    joint_sync_trajectory_bounds(j);
    j->trajectory_synced = 0U;
  }
  return 0;
}

int joint_init_fault_limits(joint_t *j, float q_fault_min, float q_fault_max) {
  if (j == NULL || !isfinite(q_fault_min) || !isfinite(q_fault_max) ||
      !(q_fault_min < q_fault_max) || !isfinite(q_fault_max - q_fault_min))
    return -1;
  if (j->limit_enabled != 0U &&
      (q_fault_min > j->q_min || q_fault_max < j->q_max))
    return -1;

  j->q_fault_min = q_fault_min;
  j->q_fault_max = q_fault_max;
  j->fault_limit_enabled = 1U;
  if (j->trajectory_enabled != 0U) {
    joint_sync_trajectory_bounds(j);
    j->trajectory_synced = 0U;
  }
  return 0;
}

int joint_init_friction(joint_t *j, const joint_friction_params_t *params) {
  if (j == NULL)
    return -1;
  j->friction_enabled = 0U;
  j->friction_output = 0.0f;
  if (j->dev == NULL || j->dev->output_is_torque_nm == 0U ||
      !Stribeck_Params_Valid(params))
    return -1;
  j->friction = *params;
  j->friction_enabled = 1U;
  return 0;
}

float joint_friction_feedforward(const joint_t *j, float velocity_ref_rad_s) {
  if (j == NULL || j->friction_enabled == 0U)
    return 0.0f;
  return Stribeck_Calculate(&j->friction, velocity_ref_rad_s);
}

int joint_init_inertia_scheduling(joint_t *j,
                                  const Inertia_Sched_Params_TypeDef *params) {
  if (j == NULL)
    return -1;
  j->inertia_sched_enabled = 0U;
  if (Inertia_Sched_Init(params, &j->inertia_state) != 0)
    return -1;
  j->inertia_sched = *params;
  j->inertia_sched_enabled = 1U;
  PID_Set_AntiWindup(&j->speed_pid, 1U);
  return 0;
}

void joint_disable_inertia_scheduling(joint_t *j) {
  if (j == NULL)
    return;
  j->inertia_sched_enabled = 0U;
  Inertia_Sched_Reset(&j->inertia_state);
}

int joint_update_inertia_scheduling(joint_t *j, float j_link_kg_m2,
                                    float dt_s) {
  if (j == NULL || j->inertia_sched_enabled == 0U)
    return -1;
  if (Inertia_Sched_Update(&j->inertia_sched, &j->inertia_state, j_link_kg_m2,
                           dt_s) != 0)
    return -1;
  return Inertia_Sched_Apply_PID(&j->inertia_state, &j->speed_pid);
}

int joint_init_trajectory(joint_t *j, float v_max, float a_max, float dt_s) {
  if (j == NULL)
    return -1;

  j->trajectory_enabled = 0U;
  j->trajectory_synced = 0U;
  j->trajectory_state = JOINT_TRAJ_OFF;
  j->trajectory_dt_s = 0.0f;
  j->trajectory_position_ref = 0.0f;
  j->trajectory_velocity_ff = 0.0f;
  j->trajectory_acceleration_ref = 0.0f;

  if (j->limit_enabled == 0U || !isfinite(j->q_min) || !isfinite(j->q_max) ||
      !(j->q_min < j->q_max) || !isfinite(j->q_max - j->q_min) ||
      !isfinite(v_max) || !(v_max > 0.0f) || !isfinite(a_max) ||
      !(a_max > 0.0f) || !isfinite(dt_s) || !(dt_s > 0.0f))
    return -1;

  j->trajectory = (Trajectory_StructTypeDef){0};
  joint_sync_trajectory_bounds(j);
  j->trajectory.limits.v_max = v_max;
  j->trajectory.limits.a_max = a_max;
  j->trajectory_dt_s = dt_s;
  j->trajectory_synced = 0U;
  j->trajectory_state = JOINT_TRAJ_WAIT_INIT;
  j->trajectory_enabled = 1U;
  return 0;
}

void joint_disable_trajectory(joint_t *j) {
  if (j == NULL)
    return;
  j->trajectory_enabled = 0U;
  j->trajectory_synced = 0U;
  j->trajectory_state = JOINT_TRAJ_OFF;
  j->trajectory_velocity_ff = 0.0f;
  j->trajectory_acceleration_ref = 0.0f;
}

static void joint_refresh_timebase(joint_t *j) {
  (void)DWT_GetDeltaT(&j->position_pid.DWT_Count);
  (void)DWT_GetDeltaT(&j->speed_pid.DWT_Count);
}

static int joint_update_trajectory(joint_t *j, float target, float position,
                                   uint8_t enabled) {
  if (j == NULL || j->trajectory_enabled == 0U)
    return 0;

  if (j->feedback.initialized == 0U) {
    j->trajectory_synced = 0U;
    j->trajectory.initialized = 0U;
    j->trajectory_state = JOINT_TRAJ_WAIT_INIT;
    j->trajectory_position_ref = 0.0f;
    return -1;
  }

  joint_sync_trajectory_bounds(j);
  if (position < j->trajectory.limits.q_min ||
      position > j->trajectory.limits.q_max) {
    j->trajectory_synced = 0U;
    j->trajectory.initialized = 0U;
    j->trajectory_state = JOINT_TRAJ_OUT_OF_RANGE;
    return -1;
  }

  Trajectory_Result_EnumTypeDef result;
  if (j->trajectory_synced == 0U) {
    result = Trajectory_Init(&j->trajectory, &j->trajectory.limits, position);
    if (result < 0) {
      j->trajectory_state = JOINT_TRAJ_OUT_OF_RANGE;
      return -1;
    }
    j->trajectory_synced = 1U;
    if (enabled != 0U)
      result = Trajectory_Step(&j->trajectory, target, j->trajectory_dt_s);
  } else if (enabled == 0U) {
    /* 失能期间不让参考轨迹在后台走；重新使能时从当前反馈平滑起步。 */
    result = Trajectory_Reset(&j->trajectory, position, 0.0f);
  } else {
    result = Trajectory_Step(&j->trajectory, target, j->trajectory_dt_s);
  }
  if (result < 0) {
    j->trajectory_synced = 0U;
    j->trajectory_state = JOINT_TRAJ_OUT_OF_RANGE;
    return -1;
  }

  j->trajectory_position_ref = j->trajectory.q_ref;
  j->trajectory_velocity_ff = j->trajectory.v_ref;
  j->trajectory_acceleration_ref = j->trajectory.a_ref;
  j->trajectory_state = JOINT_TRAJ_READY;
  return 0;
}

void joint_reset(joint_t *j) {
  if (j == NULL)
    return;
  j->position_pid.I_Output = 0.0f;
  j->position_pid.Error_Last = 0.0f;
  j->speed_pid.I_Output = 0.0f;
  j->speed_pid.Error_Last = 0.0f;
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
    joint_refresh_timebase(j);
    return 0.0f;
  }
  if (j->inertia_sched_enabled != 0U) {
    PID_Set_AntiWindup(&j->speed_pid, 1U);
    if (j->inertia_state.valid != 0U)
      (void)Inertia_Sched_Apply_PID(&j->inertia_state, &j->speed_pid);
  }
  float prev_i = j->speed_pid.I_Output;
  /* 失能时继续刷新时基，恢复后不会把整段停机时间积分进去。 */
  PID_Position_Calculate(&j->speed_pid, speed_ref_rad_s, speed_feedback_rad_s);
  if (j->dev->enabled == 0U || control_enabled == 0U) {
    joint_reset(j);
    return 0.0f;
  }
  j->friction_output = joint_friction_feedforward(j, j->speed_pid.Target);
  float limit = fabsf(j->speed_pid.Output_Max);
  float total_raw = j->speed_pid.Output + j->friction_output;
  if (j->speed_pid.Anti_Windup != 0U && isfinite(limit)) {
    float delta_i = j->speed_pid.I_Output - prev_i;
    if ((total_raw > limit && delta_i > 0.0f) ||
        (total_raw < -limit && delta_i < 0.0f)) {
      j->speed_pid.I_Output = prev_i;
      float recomputed = j->speed_pid.K_Output + prev_i +
                         j->speed_pid.D_Output + j->speed_pid.F_Output;
      j->speed_pid.Output = fmaxf(-limit, fminf(limit, recomputed));
      total_raw = j->speed_pid.Output + j->friction_output;
    }
  }
  j->output = fmaxf(-limit, fminf(limit, total_raw));
  return j->output;
}

static void joint_latch_feedback(joint_t *j) {
  /* CAN ISR 可能在两次成员读取间更新反馈，先锁存再计算。 */
  const motor_data_t *data = &j->dev->data;
  joint_feedback_t *fb = &j->feedback;
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  fb->control_cycle = DWT->CYCCNT;
  fb->position = j->position_fb != NULL ? *j->position_fb : data->Total_Angle_Rad;
  fb->velocity = data->Velocity_RadS;
  fb->torque = data->Torque;
  fb->raw_position = data->Raw_Total_Angle_Rad;
  fb->estimated_velocity = data->Estimated_Velocity_RadS;
  fb->zero_offset = data->Zero_Offset_Rad;
  fb->feedback_cycle = j->dev->feedback_cycle;
  fb->feedback_count = j->dev->feedback_count;
  fb->online = data->If_Online;
  fb->error = data->Error;
  fb->temperature = data->Temperature;
  fb->initialized = data->Position_Initialized;
  fb->enabled = j->dev->enabled;
  if (primask == 0U)
    __enable_irq();
}

float joint_calc_gravity_float(joint_t *j, float viscous_damping,
                               float limit_stiffness, float limit_damping) {
  if (j == NULL || j->dev == NULL)
    return 0.0f;
  j->control_valid = 0U;
  joint_latch_feedback(j);

  j->trajectory_synced = 0U;
  j->trajectory.initialized = 0U;
  j->trajectory_state = JOINT_TRAJ_OFF;
  joint_reset(j);
  joint_refresh_timebase(j);

  const joint_feedback_t *fb = &j->feedback;
  if (fb->initialized == 0U || !isfinite(fb->position) ||
      !isfinite(fb->velocity))
    return 0.0f;

  j->trajectory_position_ref = fb->position;
  float tau = 0.0f;
  if (fb->enabled != 0U) {
    if (isfinite(viscous_damping) && viscous_damping > 0.0f)
      tau -= viscous_damping * fb->velocity;

    if (j->limit_enabled != 0U && isfinite(j->q_min) && isfinite(j->q_max) &&
        j->q_min < j->q_max) {
      if (fb->position < j->q_min) {
        if (isfinite(limit_stiffness) && limit_stiffness > 0.0f)
          tau += limit_stiffness * (j->q_min - fb->position);
        if (isfinite(limit_damping) && limit_damping > 0.0f &&
            fb->velocity < 0.0f)
          tau -= limit_damping * fb->velocity;
      } else if (fb->position > j->q_max) {
        if (isfinite(limit_stiffness) && limit_stiffness > 0.0f)
          tau -= limit_stiffness * (fb->position - j->q_max);
        if (isfinite(limit_damping) && limit_damping > 0.0f &&
            fb->velocity > 0.0f)
          tau -= limit_damping * fb->velocity;
      }
    }

    float limit = fabsf(j->speed_pid.Output_Max);
    if (isfinite(limit))
      tau = fmaxf(-limit, fminf(limit, tau));
    else
      tau = 0.0f;
  }

  j->output = isfinite(tau) ? tau : 0.0f;
  j->control_valid = 1U;
  return j->output;
}

float joint_calc(joint_t *j) {
  if (j == NULL || j->dev == NULL)
    return 0.0f;
  j->control_valid = 0U;
  joint_latch_feedback(j);
  const joint_feedback_t *fb = &j->feedback;

  if (!isfinite(j->q_target)) {
    joint_reset(j);
    joint_refresh_timebase(j);
    return 0.0f;
  }
  float target = j->q_target;
  if (j->limit_enabled != 0U) {
    if (!isfinite(j->q_min) || !isfinite(j->q_max) || !(j->q_min < j->q_max)) {
      joint_reset(j);
      joint_refresh_timebase(j);
      return 0.0f;
    }
    target = fmaxf(j->q_min, fminf(j->q_max, target));
    j->q_target = target;
  }

  float speed_set = target;
  if (j->mode == JOINT_MODE_CASCADE) {
    float position = fb->position;
    if (fb->initialized == 0U || !isfinite(position)) {
      if (j->trajectory_enabled != 0U) {
        j->trajectory_synced = 0U;
        j->trajectory.initialized = 0U;
        j->trajectory_state = JOINT_TRAJ_WAIT_INIT;
        j->trajectory_position_ref = 0.0f;
      }
      joint_reset(j);
      joint_refresh_timebase(j);
      return 0.0f;
    }

    if (j->trajectory_enabled != 0U) {
      if (joint_update_trajectory(j, target, position, fb->enabled) != 0) {
        joint_reset(j);
        joint_refresh_timebase(j);
        return 0.0f;
      }
      /* 轨迹 q_ref 进位置环，解析 v_ref 作为速度环的同单位前馈。 */
      PID_Position_Calculate(&j->position_pid, j->trajectory_position_ref,
                             position);
      speed_set = j->position_pid.Output + j->trajectory_velocity_ff;

      /* 轨迹速度和位置反馈共同构成速度目标，仍受位置环速度上限约束。 */
      float speed_limit = fabsf(j->position_pid.Output_Max);
      if (isfinite(speed_limit) && speed_limit >= 0.0f)
        speed_set = fmaxf(-speed_limit, fminf(speed_limit, speed_set));
    } else {
      j->trajectory_state = JOINT_TRAJ_OFF;
      j->trajectory_position_ref = target;
      j->trajectory_velocity_ff = 0.0f;
      j->trajectory_acceleration_ref = 0.0f;
      PID_Position_Calculate(&j->position_pid, target, position);
      speed_set = j->position_pid.Output;
    }
  }
  float result = joint_calc_speed(j, speed_set, fb->velocity, fb->enabled);
  j->control_valid = isfinite(speed_set) && isfinite(fb->velocity);
  return result;
}
