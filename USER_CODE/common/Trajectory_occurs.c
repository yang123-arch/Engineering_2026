#include "Trajectory_occurs.h"
#include <float.h>
#include <math.h>
#include <stddef.h>

static int limits_valid(const Trajectory_Limits_TypeDef *p) {
  return p != NULL && isfinite(p->q_min) && isfinite(p->q_max) &&
         p->q_min < p->q_max && isfinite(p->q_max - p->q_min) &&
         isfinite(p->v_max) && p->v_max > 0.0f &&
         isfinite(p->a_max) && p->a_max > 0.0f;
}

static float clamp(float value, float low, float high) {
  return fmaxf(low, fminf(high, value));
}

static float position_roundoff(const Trajectory_Limits_TypeDef *p) {
  return 8.0f * FLT_EPSILON *
         fmaxf(1.0f, fmaxf(fabsf(p->q_min), fabsf(p->q_max)));
}

static Trajectory_Result_EnumTypeDef state_valid(
    const Trajectory_Limits_TypeDef *p, float q, float v) {
  if (!limits_valid(p) || !isfinite(q) || !isfinite(v))
    return TRAJECTORY_INVALID;
  if (q < p->q_min || q > p->q_max || fabsf(v) > p->v_max)
    return TRAJECTORY_INFEASIBLE;
  float stop = q + v * (0.5f * fabsf(v) / p->a_max);
  if (!isfinite(stop))
    return TRAJECTORY_INVALID;
  float eps = position_roundoff(p);
  if (stop < p->q_min - eps || stop > p->q_max + eps)
    return TRAJECTORY_INFEASIBLE;
  return TRAJECTORY_MOVING;
}

Trajectory_Result_EnumTypeDef Trajectory_Reset(
    Trajectory_StructTypeDef *t, float q_initial, float v_initial) {
  if (t == NULL || !t->initialized)
    return TRAJECTORY_INVALID;
  Trajectory_Result_EnumTypeDef result = state_valid(&t->limits, q_initial, v_initial);
  if (result < 0)
    return result;
  t->q_ref = q_initial;
  t->v_ref = v_initial;
  t->a_ref = 0.0f;
  t->target = q_initial;
  t->settled = v_initial == 0.0f;
  return t->settled ? TRAJECTORY_SETTLED : TRAJECTORY_MOVING;
}

Trajectory_Result_EnumTypeDef Trajectory_Init(
    Trajectory_StructTypeDef *t, const Trajectory_Limits_TypeDef *limits,
    float q_initial) {
  if (t == NULL)
    return TRAJECTORY_INVALID;
  t->initialized = 0U;
  Trajectory_Result_EnumTypeDef result = state_valid(limits, q_initial, 0.0f);
  if (result < 0)
    return result;
  t->limits = *limits;
  t->initialized = 1U;
  return Trajectory_Reset(t, q_initial, 0.0f);
}

Trajectory_Result_EnumTypeDef Trajectory_Step(
    Trajectory_StructTypeDef *t, float q_target, float dt) {
  if (t == NULL || !t->initialized || !isfinite(q_target) ||
      !isfinite(dt) || !(dt > 0.0f))
    return TRAJECTORY_INVALID;
  Trajectory_Result_EnumTypeDef result = state_valid(&t->limits, t->q_ref, t->v_ref);
  if (result < 0)
    return result;

  const Trajectory_Limits_TypeDef *p = &t->limits;
  float target = clamp(q_target, p->q_min, p->q_max);
  float error = target - t->q_ref;
  float v = t->v_ref;
  float a = p->a_max;
  /* 以当前全力刹车的停点决定首先加速的方向。目标突然移到刹车距离内，
     先刹停、再反向回目标，不能直接钳位位置并伪造零速度。 */
  float stopping_distance = v * (0.5f * fabsf(v) / a);
  float direction = error - stopping_distance >= 0.0f ? 1.0f : -1.0f;
  float u = direction * v;
  float distance = direction * error;
  float peak_squared = a * distance + 0.5f * u * u;
  if (!isfinite(peak_squared))
    return TRAJECTORY_INVALID;
  float peak = fminf(p->v_max, sqrtf(fmaxf(0.0f, peak_squared)));
  float accel_time = fmaxf(0.0f, (peak - u) / a);
  float cruise_time = peak > 0.0f
      ? fmaxf(0.0f, (distance - (peak * peak - 0.5f * u * u) / a) / peak)
      : 0.0f;
  /* 刹车曲线上 q 与 v²/(2a) 的 float 舍入可使切换方向反复翻转，
     在到点前形成微小的反向脉冲。几个 ULP 内沿同一解析刹车段求值。 */
  float switching_roundoff = 4.0f * FLT_EPSILON *
      fmaxf(FLT_MIN, fmaxf(fabsf(target),
                          fmaxf(fabsf(t->q_ref), fabsf(stopping_distance))));
  if (v != 0.0f && fabsf(error - stopping_distance) <= switching_roundoff) {
    direction = copysignf(1.0f, v);
    peak = fabsf(v);
    accel_time = 0.0f;
    cruise_time = 0.0f;
  }
  float brake_time = peak / a;
  float duration = accel_time + cruise_time + brake_time;
  if (!isfinite(duration))
    return TRAJECTORY_INVALID;

  float q_next, v_next, a_next;
  uint8_t settled = dt >= duration;
  if (settled) {
    q_next = target;
    v_next = 0.0f;
    a_next = 0.0f;
  } else if (dt < accel_time) {
    a_next = direction * a;
    q_next = t->q_ref + (v + 0.5f * a_next * dt) * dt;
    v_next = v + a_next * dt;
  } else if (dt < accel_time + cruise_time) {
    float accel_distance = (peak * peak - u * u) / (2.0f * a);
    q_next = t->q_ref + direction *
             (accel_distance + peak * (dt - accel_time));
    v_next = direction * peak;
    a_next = 0.0f;
  } else {
    float remaining = duration - dt;
    q_next = target - direction * 0.5f * a * remaining * remaining;
    v_next = direction * a * remaining;
    a_next = -direction * a;
  }
  if (!isfinite(q_next) || !isfinite(v_next) || !isfinite(a_next))
    return TRAJECTORY_INVALID;
  float eps = position_roundoff(p);
  if (q_next < p->q_min - eps || q_next > p->q_max + eps)
    return TRAJECTORY_INFEASIBLE;
  /* 只消除 float 舍入量级的边界误差，绝不裁掉真实的刹车行程。 */
  t->q_ref = clamp(q_next, p->q_min, p->q_max);
  t->v_ref = clamp(v_next, -p->v_max, p->v_max);
  t->a_ref = a_next;
  t->target = target;
  t->settled = settled;
  return settled ? TRAJECTORY_SETTLED : TRAJECTORY_MOVING;
}
