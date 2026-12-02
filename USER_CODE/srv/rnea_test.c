#include "rnea_test.h"
#include "static_poses_waypoints.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define FLOAT_INFINITY __builtin_inff()
#define DOUBLE_INFINITY __builtin_inf()

_Static_assert(sizeof(RNEA_Test_Pose_TypeDef) == sizeof(static_pose_waypoint_t),
               "RNEA_Test_Pose_TypeDef size must match static_pose_waypoint_t");
_Static_assert(offsetof(RNEA_Test_Pose_TypeDef, q_fb) ==
                   offsetof(static_pose_waypoint_t, q_fb),
               "RNEA_Test_Pose_TypeDef q_fb offset mismatch");
_Static_assert(offsetof(RNEA_Test_Pose_TypeDef, hold_s) ==
                   offsetof(static_pose_waypoint_t, hold_s),
               "RNEA_Test_Pose_TypeDef hold_s offset mismatch");

static uint16_t rnea_test_cycles(float seconds, float dt_s) {
  float cycles = seconds / dt_s;
  if (!isfinite(cycles) || !(cycles > 0.0f))
    return 1U;
  if (cycles > (float)UINT16_MAX)
    return UINT16_MAX;
  return (uint16_t)(cycles + 0.5f);
}

static float rnea_test_clamp(float val, float lo, float hi) {
  if (val < lo)
    return lo;
  if (val > hi)
    return hi;
  return val;
}

static float rnea_test_read_angle(const joint_t *j) {
  if (j == NULL || j->dev == NULL)
    return 0.0f;
  return j->position_fb != NULL ? *j->position_fb
                                : j->dev->data.Total_Angle_Rad;
}

static void rnea_test_write_target(const RNEA_Test_Slot_TypeDef *slot,
                                   float target) {
  if (slot == NULL || !isfinite(target))
    return;
  const joint_t *j = slot->Joint;
  if (j != NULL && j->limit_enabled != 0U && isfinite(j->q_min) &&
      isfinite(j->q_max) && j->q_min < j->q_max) {
    target = rnea_test_clamp(target, j->q_min, j->q_max);
  }
  if (slot->Target_Out != NULL)
    *slot->Target_Out = target;
  else if (slot->Joint != NULL)
    slot->Joint->q_target = target;
}

static int rnea_test_axis_bounds(const RNEA_Test_TypeDef *t, uint8_t axis,
                                 float *soft_min, float *soft_max,
                                 float *fault_min, float *fault_max) {
  const joint_t *j = t->Slots[axis].Joint;
  if (j == NULL || j->limit_enabled == 0U || !isfinite(j->q_min) ||
      !isfinite(j->q_max) || !(j->q_min < j->q_max))
    return -1;

  *soft_min = j->q_min;
  *soft_max = j->q_max;
  if (j->fault_limit_enabled != 0U && isfinite(j->q_fault_min) &&
      isfinite(j->q_fault_max) && j->q_fault_min <= j->q_min &&
      j->q_fault_max >= j->q_max) {
    *fault_min = j->q_fault_min;
    *fault_max = j->q_fault_max;
  } else {
    float margin =
        (isfinite(t->Default_Fault_Margin) && t->Default_Fault_Margin >= 0.0f)
            ? t->Default_Fault_Margin
            : 0.0f;
    *fault_min = j->q_min - margin;
    *fault_max = j->q_max + margin;
  }
  return 0;
}

static int rnea_test_fetch_pose(const RNEA_Test_TypeDef *t, uint16_t index,
                                RNEA_Test_Pose_TypeDef *out) {
  if (t == NULL || out == NULL || index >= t->Pose_Count)
    return -1;
  if (t->Poses != NULL) {
    *out = t->Poses[index];
    return 0;
  }
  if (index >= STATIC_PLAN_STEP_COUNT)
    return -1;
  const static_pose_waypoint_t *wp = &g_static_pose_sequence[index];
  out->visit_id = wp->visit_id;
  out->is_thermal_ref = wp->is_thermal_ref;
  for (uint8_t i = 0U; i < RNEA_TEST_AXIS_COUNT; ++i)
    out->q_fb[i] = wp->q_fb[i];
  out->speed_rad_s = wp->speed_rad_s;
  out->hold_s = wp->hold_s;
  return 0;
}

static float rnea_test_effective_speed(const RNEA_Test_TypeDef *t,
                                       float req_speed) {
  float v = (isfinite(req_speed) && req_speed > 0.0f) ? req_speed
                                                      : t->Default_Move_Speed;
  if (!isfinite(v) || !(v > 0.0f))
    v = 0.10f;
  if (isfinite(t->Max_Move_Speed) && t->Max_Move_Speed > 0.0f &&
      v > t->Max_Move_Speed)
    v = t->Max_Move_Speed;
  return v;
}

static float rnea_test_segment_duration(float dq_max, float v, float a) {
  if (!(dq_max > 1e-6f))
    return 0.0f;
  if (!isfinite(v) || !(v > 0.0f))
    v = 0.10f;
  if (!isfinite(a) || !(a > 0.0f))
    return dq_max / v;
  float d_ramp = (v * v) / a;
  if (dq_max >= d_ramp) {
    float t_acc = v / a;
    float t_cruise = (dq_max - d_ramp) / v;
    return 2.0f * t_acc + t_cruise;
  }
  float v_peak = sqrtf(a * dq_max);
  return 2.0f * (v_peak / a);
}

uint16_t RNEA_Test_Default_Pose_Count(void) {
  return (uint16_t)STATIC_PLAN_STEP_COUNT;
}

int RNEA_Test_Check_Poses(RNEA_Test_TypeDef *t,
                          RNEA_Test_Pose_Check_TypeDef *out) {
  if (t == NULL)
    return -1;

  RNEA_Test_Pose_Check_TypeDef res;
  memset(&res, 0, sizeof(res));
  res.Checked_Count = t->Pose_Count;
  res.First_Bad_Index = RNEA_TEST_INVALID_INDEX;
  res.First_Bad_Axis = RNEA_TEST_INVALID_AXIS;
  for (uint8_t j = 0U; j < RNEA_TEST_AXIS_COUNT; ++j) {
    res.Min_Q[j] = FLOAT_INFINITY;
    res.Max_Q[j] = -FLOAT_INFINITY;
  }

  float soft_min[RNEA_TEST_AXIS_COUNT] = {0};
  float soft_max[RNEA_TEST_AXIS_COUNT] = {0};
  float fault_min[RNEA_TEST_AXIS_COUNT] = {0};
  float fault_max[RNEA_TEST_AXIS_COUNT] = {0};
  for (uint8_t j = 0U; j < RNEA_TEST_AXIS_COUNT; ++j) {
    if (rnea_test_axis_bounds(t, j, &soft_min[j], &soft_max[j], &fault_min[j],
                              &fault_max[j]) != 0) {
      res.Error_Mask |= RNEA_TEST_POSE_ERR_NO_LIMITS;
      if (res.First_Bad_Axis == RNEA_TEST_INVALID_AXIS)
        res.First_Bad_Axis = j;
    }
  }

  if (t->Pose_Count == 0U) {
    res.Error_Mask |= RNEA_TEST_POSE_ERR_EMPTY;
  } else if (t->Poses == NULL && t->Pose_Count > STATIC_PLAN_STEP_COUNT) {
    res.Error_Mask |= RNEA_TEST_POSE_ERR_COUNT_RANGE;
  }

  float prev_q[RNEA_TEST_AXIS_COUNT] = {0};
  uint8_t have_prev = 0U;

  if ((res.Error_Mask &
       (RNEA_TEST_POSE_ERR_EMPTY | RNEA_TEST_POSE_ERR_COUNT_RANGE |
        RNEA_TEST_POSE_ERR_NO_LIMITS)) == 0U) {
    for (uint16_t i = 0U; i < t->Pose_Count; ++i) {
      RNEA_Test_Pose_TypeDef wp;
      if (rnea_test_fetch_pose(t, i, &wp) != 0) {
        res.Error_Mask |= RNEA_TEST_POSE_ERR_NULL;
        if (res.First_Bad_Index == RNEA_TEST_INVALID_INDEX)
          res.First_Bad_Index = i;
        continue;
      }

      uint32_t step_err = 0U;
      uint8_t step_bad_axis = RNEA_TEST_INVALID_AXIS;

      if (!isfinite(wp.speed_rad_s) || wp.speed_rad_s < 0.0f) {
        step_err |= RNEA_TEST_POSE_ERR_BAD_SPEED;
      }
      if (!isfinite(wp.hold_s) || wp.hold_s < 0.0f) {
        step_err |= RNEA_TEST_POSE_ERR_BAD_HOLD;
      }

      float step_max_dq = 0.0f;
      for (uint8_t j = 0U; j < RNEA_TEST_AXIS_COUNT; ++j) {
        float q = wp.q_fb[j];
        if (!isfinite(q)) {
          step_err |= RNEA_TEST_POSE_ERR_NONFINITE;
          if (step_bad_axis == RNEA_TEST_INVALID_AXIS)
            step_bad_axis = j;
          continue;
        }
        if (q < fault_min[j] || q > fault_max[j]) {
          step_err |= RNEA_TEST_POSE_ERR_FAULT_LIMIT;
          if (step_bad_axis == RNEA_TEST_INVALID_AXIS)
            step_bad_axis = j;
        } else if (q < soft_min[j] || q > soft_max[j]) {
          step_err |= RNEA_TEST_POSE_ERR_SOFT_LIMIT;
          if (step_bad_axis == RNEA_TEST_INVALID_AXIS)
            step_bad_axis = j;
        }
        if (q < res.Min_Q[j])
          res.Min_Q[j] = q;
        if (q > res.Max_Q[j])
          res.Max_Q[j] = q;
        if (have_prev != 0U) {
          float dq = fabsf(q - prev_q[j]);
          if (dq > res.Max_Step_Delta[j])
            res.Max_Step_Delta[j] = dq;
          if (dq > step_max_dq)
            step_max_dq = dq;
        }
      }

      if (step_err != 0U) {
        res.Error_Mask |= step_err;
        if (res.First_Bad_Index == RNEA_TEST_INVALID_INDEX) {
          res.First_Bad_Index = i;
          res.First_Bad_Axis = step_bad_axis;
        }
      } else {
        res.Valid_Count++;
        float v = rnea_test_effective_speed(t, wp.speed_rad_s);
        float t_move =
            have_prev != 0U
                ? rnea_test_segment_duration(step_max_dq, v, t->Move_Accel)
                : 0.0f;
        float t_settle =
            (wp.hold_s > 0.0f) ? t->Settle_Time : t->Prep_Settle_Time;
        res.Estimated_Duration_S += t_move + t_settle + wp.hold_s;
        for (uint8_t j = 0U; j < RNEA_TEST_AXIS_COUNT; ++j)
          prev_q[j] = wp.q_fb[j];
        have_prev = 1U;
      }
    }
  }

  for (uint8_t j = 0U; j < RNEA_TEST_AXIS_COUNT; ++j) {
    if (!isfinite(res.Min_Q[j]))
      res.Min_Q[j] = 0.0f;
    if (!isfinite(res.Max_Q[j]))
      res.Max_Q[j] = 0.0f;
  }

  res.Executable = (res.Error_Mask == 0U && t->Pose_Count > 0U &&
                    res.Valid_Count == t->Pose_Count)
                       ? 1U
                       : 0U;
  t->Pose_Check = res;
  t->Checked_Poses_Ptr = t->Poses;
  t->Checked_Pose_Count = t->Pose_Count;
  if (out != NULL)
    *out = res;
  return res.Executable != 0U ? 0 : -1;
}

int RNEA_Test_Init(RNEA_Test_TypeDef *t,
                   const RNEA_Test_Slot_TypeDef slots[RNEA_TEST_AXIS_COUNT],
                   float dt_s) {
  if (t == NULL || slots == NULL || !isfinite(dt_s) || !(dt_s > 0.0f))
    return -1;
  for (uint8_t j = 0U; j < RNEA_TEST_AXIS_COUNT; ++j) {
    if (slots[j].Joint == NULL || slots[j].Joint->dev == NULL)
      return -1;
  }

  memset(t, 0, sizeof(*t));
  for (uint8_t j = 0U; j < RNEA_TEST_AXIS_COUNT; ++j)
    t->Slots[j] = slots[j];

  t->Poses = NULL; /* 默认使用 static_poses_waypoints.h 128 步序列 */
  t->Pose_Count = (uint16_t)STATIC_PLAN_STEP_COUNT;
  t->Dt = dt_s;
  t->Default_Move_Speed = 0.20f;
  t->Max_Move_Speed = 0.35f;
  t->Move_Accel = 0.50f;
  /* 必须严格落在 static_gravity_core.py 的 pose_cluster_tol (0.015 rad) 与
     v_static_max (0.01 rad/s) 内，同时兼容 12-bit CAN 速度量化 (0.0049 rad/s)。
   */
  t->Pos_Tol = 0.012f;
  t->Prep_Pos_Tol = 0.020f;
  t->Speed_Tol = 0.009f;
  t->Prep_Speed_Tol = 0.030f;
  t->Settle_Time = 0.25f;
  t->Prep_Settle_Time = 0.10f;
  t->Settle_Timeout = 15.0f;
  t->Debounce_Time = 0.06f;
  t->Speed_Filter_Tau_S = 0.05f;
  t->Settle_Glitch_Time = 0.01f;
  t->Max_Dwell_Resettles = 5U;
  t->Stale_Time = 0.05f;
  t->Track_Guard = 15.0f * DEG_TO_RAD;
  t->Default_Fault_Margin = 5.0f * DEG_TO_RAD;
  t->Max_Temp_C = 75.0f;

  t->Fault_Axis = RNEA_TEST_INVALID_AXIS;
  t->Last_Fault_Axis = RNEA_TEST_INVALID_AXIS;
  t->Last_Settle_Blocker = RNEA_TEST_INVALID_AXIS;
  t->Phase = RNEA_TEST_HOLD;
  t->Configured = 1U;

  for (uint8_t j = 0U; j < RNEA_TEST_AXIS_COUNT; ++j) {
    float smin = 0.0f, smax = 0.0f, fmin = 0.0f, fmax = 0.0f;
    if (rnea_test_axis_bounds(t, j, &smin, &smax, &fmin, &fmax) == 0) {
      t->Axis[j].Soft_Limit_Min = smin;
      t->Axis[j].Soft_Limit_Max = smax;
      t->Axis[j].Fault_Limit_Min = fmin;
      t->Axis[j].Fault_Limit_Max = fmax;
    }
  }

  (void)RNEA_Test_Check_Poses(t, NULL);
  return 0;
}

int RNEA_Test_Set_Poses(RNEA_Test_TypeDef *t,
                        const RNEA_Test_Pose_TypeDef *poses, uint16_t count) {
  if (t == NULL || t->Configured == 0U)
    return -1;
  if (t->Phase == RNEA_TEST_MOVE || t->Phase == RNEA_TEST_SETTLE ||
      t->Phase == RNEA_TEST_DWELL)
    return -1;
  t->Poses = poses;
  t->Pose_Count = count;
  return RNEA_Test_Check_Poses(t, NULL);
}

static uint32_t rnea_test_axis_health(RNEA_Test_TypeDef *t, uint8_t j,
                                      uint8_t enabled, float *angle_out,
                                      float *speed_out) {
  const RNEA_Test_Slot_TypeDef *s = &t->Slots[j];
  RNEA_Test_Axis_State_TypeDef *st = &t->Axis[j];
  const motor_device_t *dev = s->Joint->dev;

  uint32_t cnt = dev->feedback_count;
  if (cnt != st->Feedback_Count) {
    st->Feedback_Count = cnt;
    st->Feedback_Age = 0U;
  } else if (st->Feedback_Age < UINT32_MAX) {
    st->Feedback_Age++;
  }

  float angle = rnea_test_read_angle(s->Joint);
  float raw_speed = dev->data.Velocity_RadS;
  if (isfinite(raw_speed)) {
    if (st->Speed_Filt_Init == 0U || !isfinite(st->Speed_Filt)) {
      st->Speed_Filt = raw_speed;
      st->Speed_Filt_Init = 1U;
    } else if (isfinite(t->Speed_Filter_Tau_S) &&
               t->Speed_Filter_Tau_S > 0.0f) {
      float alpha = t->Dt / (t->Speed_Filter_Tau_S + t->Dt);
      st->Speed_Filt += alpha * (raw_speed - st->Speed_Filt);
    } else {
      st->Speed_Filt = raw_speed;
    }
  } else {
    st->Speed_Filt_Init = 0U;
    st->Speed_Filt = raw_speed;
  }
  *angle_out = angle;
  *speed_out = st->Speed_Filt;

  uint32_t stale_cycles = (uint32_t)rnea_test_cycles(t->Stale_Time, t->Dt);
  uint32_t reason = 0U;

  if (cnt == 0U || dev->data.Position_Initialized == 0U)
    reason |= RNEA_TEST_FAULT_NO_FEEDBACK;
  else if (st->Feedback_Age > stale_cycles)
    reason |= RNEA_TEST_FAULT_STALE_FEEDBACK;

  if (enabled != 0U && dev->enabled == 0U)
    reason |= RNEA_TEST_FAULT_DISABLED;

  if (!isfinite(angle) || !isfinite(raw_speed))
    reason |= RNEA_TEST_FAULT_INVALID_STATE;

  if (isfinite(t->Max_Temp_C) && t->Max_Temp_C > 0.0f &&
      ((float)dev->data.Temperature >= t->Max_Temp_C ||
       (float)dev->data.Rotor_Temperature >= t->Max_Temp_C))
    reason |= RNEA_TEST_FAULT_OVER_TEMP;

  st->Extra_Reason = 0U;
  if (s->Extra_Check != NULL) {
    st->Extra_Reason = s->Extra_Check(dev);
    if (st->Extra_Reason != 0U)
      reason |= RNEA_TEST_FAULT_EXTRA;
  }

  float smin = 0.0f, smax = 0.0f, fmin = 0.0f, fmax = 0.0f;
  if (rnea_test_axis_bounds(t, j, &smin, &smax, &fmin, &fmax) != 0) {
    reason |= RNEA_TEST_FAULT_BAD_CONFIG;
  } else {
    st->Soft_Limit_Min = smin;
    st->Soft_Limit_Max = smax;
    st->Fault_Limit_Min = fmin;
    st->Fault_Limit_Max = fmax;
    if (isfinite(angle) && (angle < fmin || angle > fmax))
      reason |= RNEA_TEST_FAULT_HARD_LIMIT;
  }

  st->Reason = reason;
  st->Healthy = (reason == 0U) ? 1U : 0U;
  return reason;
}

static void rnea_test_latch_fault(RNEA_Test_TypeDef *t, uint32_t reason,
                                  uint8_t axis) {
  if (t->Phase != RNEA_TEST_FAULT) {
    t->Fault_Count++;
    t->Aborted = 1U;
  }
  t->Phase = RNEA_TEST_FAULT;
  t->Fault_Reason |= reason;
  t->Last_Fault_Reason = t->Fault_Reason;
  if (t->Fault_Axis == RNEA_TEST_INVALID_AXIS && axis != RNEA_TEST_INVALID_AXIS)
    t->Fault_Axis = axis;
  t->Last_Fault_Axis = t->Fault_Axis;

  /* 故障锁存时把目标停在当前安全实测角（限在软限位内），防止正常关节掉载坠落。
   */
  for (uint8_t j = 0U; j < RNEA_TEST_AXIS_COUNT; ++j) {
    RNEA_Test_Axis_State_TypeDef *st = &t->Axis[j];
    float angle = rnea_test_read_angle(t->Slots[j].Joint);
    if (isfinite(angle) && st->Soft_Limit_Max > st->Soft_Limit_Min)
      st->Hold = rnea_test_clamp(angle, st->Soft_Limit_Min, st->Soft_Limit_Max);
    rnea_test_write_target(&t->Slots[j], st->Hold);
  }
}

static int rnea_test_start_step(RNEA_Test_TypeDef *t, uint16_t step_idx) {
  RNEA_Test_Pose_TypeDef wp;
  if (rnea_test_fetch_pose(t, step_idx, &wp) != 0)
    return -1;

  t->Step_Index = step_idx;
  t->Current_Visit_Id = wp.visit_id;
  t->Is_Thermal_Ref = wp.is_thermal_ref;
  t->Dwell_Target_S = wp.hold_s;
  t->Move_Elapsed_S = 0.0f;
  t->Settle_Elapsed_S = 0.0f;
  t->Settle_Wait_Elapsed_S = 0.0f;
  t->Settle_Glitch_Elapsed_S = 0.0f;
  t->Dwell_Elapsed_S = 0.0f;
  t->Dwell_Resettle_Count = 0U;
  t->Last_Settle_Blocker = RNEA_TEST_INVALID_AXIS;

  float dq_max = 0.0f;
  for (uint8_t j = 0U; j < RNEA_TEST_AXIS_COUNT; ++j) {
    RNEA_Test_Axis_State_TypeDef *st = &t->Axis[j];
    st->Move_Start = st->Hold;
    st->Move_Target = wp.q_fb[j];
    st->Track_Violation = 0U;
    st->Dwell_Violation = 0U;
    st->Dwell_Pos_Violation = 0U;
    st->Settled = 0U;
    float dq = fabsf(st->Move_Target - st->Move_Start);
    if (dq > dq_max)
      dq_max = dq;
  }

  t->Move_Max_Delta = dq_max;
  if (dq_max <= 1e-6f) {
    t->Move_T_Acc_S = 0.0f;
    t->Move_T_Cruise_S = 0.0f;
    t->Move_Duration_S = 0.0f;
    t->Move_V_Peak = 0.0f;
    for (uint8_t j = 0U; j < RNEA_TEST_AXIS_COUNT; ++j)
      t->Axis[j].Hold = t->Axis[j].Move_Target;
    t->Phase = RNEA_TEST_SETTLE;
    return 0;
  }

  float v = rnea_test_effective_speed(t, wp.speed_rad_s);
  float a =
      (isfinite(t->Move_Accel) && t->Move_Accel > 0.0f) ? t->Move_Accel : 0.50f;
  float d_ramp = (v * v) / a;
  if (dq_max >= d_ramp) {
    t->Move_V_Peak = v;
    t->Move_T_Acc_S = v / a;
    t->Move_T_Cruise_S = (dq_max - d_ramp) / v;
  } else {
    t->Move_V_Peak = sqrtf(a * dq_max);
    t->Move_T_Acc_S = t->Move_V_Peak / a;
    t->Move_T_Cruise_S = 0.0f;
  }
  t->Move_Duration_S = 2.0f * t->Move_T_Acc_S + t->Move_T_Cruise_S;
  t->Phase = RNEA_TEST_MOVE;
  return 0;
}

static float rnea_test_eval_move_s(const RNEA_Test_TypeDef *t, float elapsed) {
  if (!(t->Move_Max_Delta > 1e-6f) || !(t->Move_Duration_S > 0.0f) ||
      elapsed >= t->Move_Duration_S)
    return 1.0f;
  if (elapsed <= 0.0f)
    return 0.0f;

  float a =
      (isfinite(t->Move_Accel) && t->Move_Accel > 0.0f) ? t->Move_Accel : 0.50f;
  float t_acc = t->Move_T_Acc_S;
  float t_cruise_end = t_acc + t->Move_T_Cruise_S;
  float d;
  if (elapsed < t_acc) {
    d = 0.5f * a * elapsed * elapsed;
  } else if (elapsed < t_cruise_end) {
    float d_acc = 0.5f * a * t_acc * t_acc;
    d = d_acc + t->Move_V_Peak * (elapsed - t_acc);
  } else {
    float rem = t->Move_Duration_S - elapsed;
    d = t->Move_Max_Delta - 0.5f * a * rem * rem;
  }
  return rnea_test_clamp(d / t->Move_Max_Delta, 0.0f, 1.0f);
}

uint8_t RNEA_Test_Step(RNEA_Test_TypeDef *t, uint8_t enabled,
                       uint8_t requested) {
  if (t == NULL || t->Configured == 0U || !isfinite(t->Dt) || !(t->Dt > 0.0f))
    return 0U;

  t->Enabled = enabled != 0U ? 1U : 0U;
  t->Requested = (t->Enabled != 0U && requested != 0U) ? 1U : 0U;

  /* 1. 全轴实时健康与硬件安全检查 */
  float angles[RNEA_TEST_AXIS_COUNT] = {0};
  float speeds[RNEA_TEST_AXIS_COUNT] = {0};
  uint8_t all_healthy = 1U;
  uint32_t first_reason = 0U;
  uint8_t first_axis = RNEA_TEST_INVALID_AXIS;

  for (uint8_t j = 0U; j < RNEA_TEST_AXIS_COUNT; ++j) {
    uint32_t r =
        rnea_test_axis_health(t, j, t->Enabled, &angles[j], &speeds[j]);
    if (r != 0U) {
      all_healthy = 0U;
      if (first_reason == 0U) {
        first_reason = r;
        first_axis = j;
      }
    }
    if (!t->Enabled || t->Axis[j].Captured == 0U) {
      if (isfinite(angles[j])) {
        float hold = angles[j];
        if (t->Axis[j].Soft_Limit_Max > t->Axis[j].Soft_Limit_Min)
          hold = rnea_test_clamp(hold, t->Axis[j].Soft_Limit_Min,
                                 t->Axis[j].Soft_Limit_Max);
        t->Axis[j].Hold = hold;
      }
      t->Axis[j].Captured = (t->Enabled && t->Axis[j].Healthy != 0U) ? 1U : 0U;
    }
  }
  t->Healthy = all_healthy;

  /* 2. 在空闲且非请求期间若检测到 Pose_Count / Poses 改动，自动复检可执行性 */
  if (t->Requested == 0U &&
      (t->Phase == RNEA_TEST_HOLD || t->Phase == RNEA_TEST_DONE ||
       t->Phase == RNEA_TEST_FAULT) &&
      (t->Checked_Poses_Ptr != t->Poses ||
       t->Checked_Pose_Count != t->Pose_Count)) {
    (void)RNEA_Test_Check_Poses(t, NULL);
  }

  /* 3. C 档失能或 N 档退档：终止推进、安全保持、在健康时清掉已完成/已解锁故障
   */
  if (t->Enabled == 0U || t->Requested == 0U) {
    t->Request_Started = 0U;
    t->Ready = (t->Enabled != 0U && all_healthy != 0U &&
                t->Pose_Check.Executable != 0U)
                   ? 1U
                   : 0U;
    t->At_Pose = 0U;
    t->Move_Elapsed_S = 0.0f;
    t->Settle_Elapsed_S = 0.0f;
    t->Settle_Wait_Elapsed_S = 0.0f;
    t->Settle_Glitch_Elapsed_S = 0.0f;
    t->Dwell_Elapsed_S = 0.0f;
    t->Dwell_Resettle_Count = 0U;
    t->Last_Settle_Blocker = RNEA_TEST_INVALID_AXIS;
    for (uint8_t j = 0U; j < RNEA_TEST_AXIS_COUNT; ++j) {
      t->Axis[j].Dwell_Violation = 0U;
      t->Axis[j].Dwell_Pos_Violation = 0U;
    }

    if (t->Requested == 0U) {
      if (t->Phase == RNEA_TEST_FAULT) {
        /* 必须退回 N/C 档且全轴健康回到限位内才解锁 FAULT */
        if (t->Enabled == 0U || all_healthy != 0U) {
          t->Fault_Reason = RNEA_TEST_FAULT_NONE;
          t->Fault_Axis = RNEA_TEST_INVALID_AXIS;
          t->Phase = RNEA_TEST_HOLD;
        }
      } else {
        t->Phase = RNEA_TEST_HOLD;
      }
      t->Aborted = 0U;
    }

    for (uint8_t j = 0U; j < RNEA_TEST_AXIS_COUNT; ++j)
      rnea_test_write_target(&t->Slots[j], t->Axis[j].Hold);
    return 0U;
  }

  /* 4. S 档请求期间：任何不健康或硬限位越限立即锁存 FAULT */
  if (all_healthy == 0U) {
    rnea_test_latch_fault(t, first_reason, first_axis);
    return 0U;
  }

  const uint16_t debounce_cycles = rnea_test_cycles(t->Debounce_Time, t->Dt);

  /* 5. 状态机推进 */
  if (t->Phase == RNEA_TEST_HOLD) {
    if (t->Request_Started != 0U) {
      /* 已跑完或退锁保护前不自动重跑 */
      for (uint8_t j = 0U; j < RNEA_TEST_AXIS_COUNT; ++j)
        rnea_test_write_target(&t->Slots[j], t->Axis[j].Hold);
      return 0U;
    }
    if (RNEA_Test_Check_Poses(t, NULL) != 0) {
      t->Request_Started = 1U;
      rnea_test_latch_fault(t, RNEA_TEST_FAULT_BAD_POSES,
                            t->Pose_Check.First_Bad_Axis);
      return 0U;
    }
    t->Request_Started = 1U;
    t->Ready = 1U;
    if (rnea_test_start_step(t, 0U) != 0) {
      rnea_test_latch_fault(t, RNEA_TEST_FAULT_BAD_POSES,
                            RNEA_TEST_INVALID_AXIS);
      return 0U;
    }
  }

  if (t->Phase == RNEA_TEST_MOVE) {
    t->Move_Elapsed_S += t->Dt;
    float s = rnea_test_eval_move_s(t, t->Move_Elapsed_S);
    for (uint8_t j = 0U; j < RNEA_TEST_AXIS_COUNT; ++j) {
      RNEA_Test_Axis_State_TypeDef *st = &t->Axis[j];
      st->Hold = st->Move_Start + s * (st->Move_Target - st->Move_Start);
      if (isfinite(t->Track_Guard) && t->Track_Guard > 0.0f &&
          fabsf(angles[j] - st->Hold) > t->Track_Guard) {
        if (st->Track_Violation < debounce_cycles)
          st->Track_Violation++;
        if (st->Track_Violation >= debounce_cycles) {
          rnea_test_latch_fault(t, RNEA_TEST_FAULT_TRACK_ERROR, j);
          return 0U;
        }
      } else {
        st->Track_Violation = 0U;
      }
      rnea_test_write_target(&t->Slots[j], st->Hold);
    }
    if (t->Move_Elapsed_S >= t->Move_Duration_S) {
      for (uint8_t j = 0U; j < RNEA_TEST_AXIS_COUNT; ++j)
        t->Axis[j].Hold = t->Axis[j].Move_Target;
      t->Phase = RNEA_TEST_SETTLE;
      t->Settle_Elapsed_S = 0.0f;
      t->Settle_Wait_Elapsed_S = 0.0f;
      t->Settle_Glitch_Elapsed_S = 0.0f;
      t->Last_Settle_Blocker = RNEA_TEST_INVALID_AXIS;
    }
    return 1U;
  }

  if (t->Phase == RNEA_TEST_SETTLE) {
    uint8_t is_hold_step = (t->Dwell_Target_S > 0.0f) ? 1U : 0U;
    float pos_tol = is_hold_step != 0U ? t->Pos_Tol : t->Prep_Pos_Tol;
    float spd_tol = is_hold_step != 0U ? t->Speed_Tol : t->Prep_Speed_Tol;
    float req_settle =
        is_hold_step != 0U ? t->Settle_Time : t->Prep_Settle_Time;

    uint8_t all_in = 1U;
    uint8_t all_pos_in = 1U;
    uint8_t first_unsettled = RNEA_TEST_INVALID_AXIS;
    for (uint8_t j = 0U; j < RNEA_TEST_AXIS_COUNT; ++j) {
      RNEA_Test_Axis_State_TypeDef *st = &t->Axis[j];
      rnea_test_write_target(&t->Slots[j], st->Hold);
      uint8_t pos_ok = (fabsf(angles[j] - st->Hold) <= pos_tol) ? 1U : 0U;
      uint8_t spd_ok = (fabsf(speeds[j]) <= spd_tol) ? 1U : 0U;
      uint8_t ok = (pos_ok != 0U && spd_ok != 0U) ? 1U : 0U;
      st->Settled = ok;
      if (pos_ok == 0U)
        all_pos_in = 0U;
      if (ok == 0U) {
        all_in = 0U;
        if (first_unsettled == RNEA_TEST_INVALID_AXIS)
          first_unsettled = j;
      }
    }
    if (first_unsettled != RNEA_TEST_INVALID_AXIS)
      t->Last_Settle_Blocker = first_unsettled;
    t->At_Pose = all_in;
    t->Settle_Wait_Elapsed_S += t->Dt;
    if (all_in != 0U) {
      t->Settle_Glitch_Elapsed_S = 0.0f;
      t->Settle_Elapsed_S += t->Dt;
    } else if (all_pos_in != 0U && isfinite(t->Settle_Glitch_Time) &&
               t->Settle_Glitch_Time > 0.0f &&
               (t->Settle_Glitch_Elapsed_S + t->Dt) <= t->Settle_Glitch_Time) {
      t->Settle_Glitch_Elapsed_S += t->Dt;
    } else {
      t->Settle_Glitch_Elapsed_S = 0.0f;
      t->Settle_Elapsed_S = 0.0f;
    }

    if (all_in != 0U && t->Settle_Elapsed_S >= req_settle) {
      if (is_hold_step != 0U) {
        t->Phase = RNEA_TEST_DWELL;
        t->Dwell_Elapsed_S = 0.0f;
      } else {
        uint16_t next_idx = (uint16_t)(t->Step_Index + 1U);
        if (next_idx >= t->Pose_Count) {
          t->Phase = RNEA_TEST_DONE;
          t->Completed_Cycles++;
        } else if (rnea_test_start_step(t, next_idx) != 0) {
          rnea_test_latch_fault(t, RNEA_TEST_FAULT_BAD_POSES,
                                RNEA_TEST_INVALID_AXIS);
          return 0U;
        }
      }
    } else if (isfinite(t->Settle_Timeout) && t->Settle_Timeout > 0.0f &&
               t->Settle_Wait_Elapsed_S >= t->Settle_Timeout) {
      uint8_t bad_j = (first_unsettled != RNEA_TEST_INVALID_AXIS)
                          ? first_unsettled
                          : t->Last_Settle_Blocker;
      rnea_test_latch_fault(t, RNEA_TEST_FAULT_SETTLE_TIMEOUT, bad_j);
      return 0U;
    }
    return (t->Phase == RNEA_TEST_DONE) ? 0U : 1U;
  }

  if (t->Phase == RNEA_TEST_DWELL) {
    uint8_t all_in = 1U;
    uint8_t all_pos_in = 1U;
    uint8_t pos_fault_axis = RNEA_TEST_INVALID_AXIS;
    uint8_t spd_fault_axis = RNEA_TEST_INVALID_AXIS;
    for (uint8_t j = 0U; j < RNEA_TEST_AXIS_COUNT; ++j) {
      RNEA_Test_Axis_State_TypeDef *st = &t->Axis[j];
      rnea_test_write_target(&t->Slots[j], st->Hold);
      uint8_t pos_ok = (fabsf(angles[j] - st->Hold) <= t->Pos_Tol) ? 1U : 0U;
      uint8_t spd_ok = (fabsf(speeds[j]) <= t->Speed_Tol) ? 1U : 0U;
      uint8_t ok = (pos_ok != 0U && spd_ok != 0U) ? 1U : 0U;
      st->Settled = ok;

      if (pos_ok == 0U) {
        all_pos_in = 0U;
        if (st->Dwell_Pos_Violation < debounce_cycles)
          st->Dwell_Pos_Violation++;
        if (st->Dwell_Pos_Violation >= debounce_cycles &&
            pos_fault_axis == RNEA_TEST_INVALID_AXIS) {
          pos_fault_axis = j;
        }
      } else {
        st->Dwell_Pos_Violation = 0U;
      }

      if (ok == 0U) {
        all_in = 0U;
        if (st->Dwell_Violation < debounce_cycles)
          st->Dwell_Violation++;
        if (st->Dwell_Violation >= debounce_cycles &&
            spd_fault_axis == RNEA_TEST_INVALID_AXIS) {
          spd_fault_axis = j;
        }
      } else {
        st->Dwell_Violation = 0U;
      }
    }

    if (pos_fault_axis != RNEA_TEST_INVALID_AXIS) {
      rnea_test_latch_fault(t, RNEA_TEST_FAULT_DWELL_DISTURBED, pos_fault_axis);
      return 0U;
    }

    if (spd_fault_axis != RNEA_TEST_INVALID_AXIS) {
      if (all_pos_in != 0U &&
          t->Dwell_Resettle_Count < t->Max_Dwell_Resettles) {
        /* 位置仍处于 Pos_Tol 内，仅出现短时速度粘滑微跳：退回 SETTLE
         * 重稳并清零本步驻留，避免不稳帧落入稳态窗 */
        t->Dwell_Resettle_Count++;
        t->Total_Dwell_Resettles++;
        t->Phase = RNEA_TEST_SETTLE;
        t->Dwell_Elapsed_S = 0.0f;
        t->Settle_Elapsed_S = 0.0f;
        t->Settle_Glitch_Elapsed_S = 0.0f;
        t->Last_Settle_Blocker = spd_fault_axis;
        t->At_Pose = 0U;
        for (uint8_t j = 0U; j < RNEA_TEST_AXIS_COUNT; ++j) {
          t->Axis[j].Dwell_Violation = 0U;
          t->Axis[j].Dwell_Pos_Violation = 0U;
          t->Axis[j].Settled = 0U;
        }
        return 1U;
      }
      rnea_test_latch_fault(t, RNEA_TEST_FAULT_DWELL_DISTURBED, spd_fault_axis);
      return 0U;
    }

    t->At_Pose = all_in;
    if (all_in != 0U)
      t->Dwell_Elapsed_S += t->Dt;
    if (all_in != 0U && t->Dwell_Elapsed_S >= t->Dwell_Target_S) {
      uint16_t next_idx = (uint16_t)(t->Step_Index + 1U);
      if (next_idx >= t->Pose_Count) {
        t->Phase = RNEA_TEST_DONE;
        t->Completed_Cycles++;
      } else if (rnea_test_start_step(t, next_idx) != 0) {
        rnea_test_latch_fault(t, RNEA_TEST_FAULT_BAD_POSES,
                              RNEA_TEST_INVALID_AXIS);
        return 0U;
      }
    }
    return (t->Phase == RNEA_TEST_DONE) ? 0U : 1U;
  }

  /* DONE / FAULT：原地安全保持 */
  for (uint8_t j = 0U; j < RNEA_TEST_AXIS_COUNT; ++j)
    rnea_test_write_target(&t->Slots[j], t->Axis[j].Hold);
  return 0U;
}
