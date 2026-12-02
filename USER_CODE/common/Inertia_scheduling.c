#include "Inertia_scheduling.h"
#include <math.h>
#include <string.h>

/* Generated from Model_old/urdf/v1_1v1_2.urdf via CppADCodeGen (C99 float).
 * Computes M_diag(q) = diag(CRBA(q)) for [Yaw, Pitch1, Pitch2, J4, J5, J6, J7]. */
static void crba_diag_forward_zero(const float x[INERTIA_SCHED_NQ],
                                   float y[INERTIA_SCHED_NQ]) {
  float v[35];

  v[0] = -1 * sinf(x[1]);
  v[1] = 0 - v[0];
  v[2] = cosf(x[6]);
  v[3] = sinf(x[6]);
  v[4] = 0 - v[3];
  v[5] = (-0.0019532500000000001f * v[2] + 9.6860000000000004e-05f * v[4]) * v[2];
  v[6] = -0.0019532500000000001f * v[3] + 9.6860000000000004e-05f * v[2];
  v[7] = v[6] * v[3];
  v[8] = -0.00040680000000000002f * v[2] + 0.00072537000000000003f * v[4];
  v[9] = 0 - v[8];
  v[10] = 0.031699999999999999f + -0.00040680000000000002f * v[3] + 0.00072537000000000003f * v[2];
  v[11] = 0.03004426f - v[10];
  v[12] = 5.486e-05f + 0.00267257f + v[7] + 0.09010156134996665f * (0.0034845845823368998f + v[9] * v[9]);
  v[7] = 0.00011791f + 0.00267257f + -0.0023797200000000001f - v[5] - v[7] + 0.09010156134996665f * (v[9] * v[9] + v[11] * v[11]) - v[12];
  v[5] = 0.00010383f + 0.00267257f + v[5] + 0.09010156134996665f * (0.0034845845823368998f + v[11] * v[11]) - v[12];
  v[13] = -1 * sinf(x[5]);
  v[14] = cosf(x[5]);
  v[4] = 1.9000000000000001e-07f * v[2] + -7.0400000000000004e-06f * v[4] + -3.5200000000000002e-06f * v[3] - -0.0053187285040662306f * v[9];
  v[15] = v[13] * v[7] + v[14] * v[4];
  v[4] = v[13] * v[4] + v[14] * v[5];
  v[16] = v[15] * v[13] + v[4] * v[14];
  v[8] = 0.88218519409467677f * v[8];
  v[17] = 0.037499999999999999f + 0.042091488415930585f * v[13] + v[14] * v[8];
  v[18] = 0.037521809999999989f - v[17];
  v[19] = -1 * -1 * (1 - v[14]) + v[14];
  v[10] = -0.025000000000000001f + v[19] * (0.0035396586604690646f + 0.88218519409467677f * v[10]);
  v[20] = 0.002867779999999999f - v[10];
  v[21] = 0 - v[13];
  v[22] = 0.17800003f + 0.042091488415930585f * v[14] + v[21] * v[8];
  v[23] = 0.090589469999999978f - v[22];
  v[24] = 0.0020256100000000002f + v[12] + 0.42186420892494952f * (v[23] * v[23] + v[18] * v[18]);
  v[5] = 0.0011266900000000001f + v[7] + v[5] - v[16] + v[12] + 0.42186420892494952f * (v[18] * v[18] + v[20] * v[20]) - v[24];
  v[16] = 0.0024785300000000001f + v[16] + v[12] + 0.42186420892494952f * (v[23] * v[23] + v[20] * v[20]);
  v[7] = v[16] - v[24];
  v[25] = sinf(x[4]);
  v[26] = 0 - v[25];
  v[27] = cosf(x[4]);
  v[3] = 6.8999999999999996e-07f + 1.9000000000000001e-07f * v[3] + -7.0400000000000004e-06f * v[2] - -3.5200000000000002e-06f * v[2] - -0.0053187285040662306f * v[11];
  v[28] = v[19] * 2.0f * v[3];
  v[11] = -4.8430000000000002e-05f + v[6] * v[2] - 0.09010156134996665f * v[9] * v[11];
  v[19] = v[19] * (v[11] + v[11]);
  v[9] = -0.00012354999999999999f + v[28] * v[14] + v[19] * v[21] - ((-v[13]) * v[11] + v[14] * v[3]) - 0.42186420892494952f * v[23] * v[20];
  v[6] = v[26] * v[5] + v[27] * 2.0f * v[9];
  v[2] = v[6] * v[26];
  v[17] = -0.038124999999999999f + 0.018259285580719913f + 0.51336874258678034f * v[17];
  v[29] = 0.00030867999999999998f - v[17];
  v[22] = 0.044083667694497126f + 0.51336874258678034f * v[22];
  v[10] = 0.0013955513873844824f + 0.51336874258678034f * v[10];
  v[30] = v[26] * v[22] + v[27] * v[10];
  v[31] = -0.0001022f - v[30];
  v[5] = 0.00050821999999999998f + v[5] + v[7] - v[7] - v[2] + v[24] + 0.41322542755548364f * (v[29] * v[29] + v[31] * v[31]);
  v[25] = 0.089999999999999997f + v[27] * v[22] + v[25] * v[10];
  v[32] = 0.043905890000000003f - v[25];
  v[2] = 0.00106722f + v[2] + v[24] + 0.41322542755548364f * (v[32] * v[32] + v[29] * v[29]);
  v[7] = 0.00096166999999999997f + v[7] + v[24] + 0.41322542755548364f * (v[32] * v[32] + v[31] * v[31]) - v[2];
  v[24] = cosf(x[3]);
  v[33] = -1 * sinf(x[3]);
  v[34] = 0 - v[33];
  v[23] = 7.9699999999999999e-06f + v[15] * v[14] + v[4] * v[21] - 0.42186420892494952f * v[23] * v[18];
  v[19] = 8.5099999999999998e-06f + v[28] * v[13] + v[19] * v[14] + (-v[14]) * v[11] + v[21] * v[3] - 0.42186420892494952f * v[18] * v[20];
  v[11] = 8.1999999999999998e-07f + v[26] * v[23] + v[27] * (v[19] + v[19]) + (-v[27]) * v[19] - 0.41322542755548364f * v[29] * v[31];
  v[11] = v[11] + v[11];
  v[28] = (v[24] * v[7] + v[34] * v[11]) * v[24];
  v[11] = (v[33] * v[7] + v[24] * v[11]) * v[33];
  v[17] = 7.5535702307292387e-05f + 0.75529447224539215f * v[17];
  v[30] = -2.5008904936520936e-05f + 0.75529447224539215f * v[30];
  v[34] = -0.035000000000000003f + v[24] * v[17] + v[34] * v[30];
  v[3] = -0.016764389999999994f - v[34];
  v[21] = v[33] * v[17] + v[24] * v[30];
  v[20] = 0.046436659999999984f - v[21];
  v[18] = -1 * -1 * (1 - v[24]) + v[24];
  v[25] = 0.094f + v[18] * (0.010744013983985765f + 0.75529447224539215f * v[25]);
  v[14] = 0.032608119999999984f - v[25];
  v[13] = 0.0046090200000000001f + v[11] + v[2] + 1.0051962071023857f * (v[14] * v[14] + v[3] * v[3]);
  v[3] = 0.0068857299999999996f + v[5] - v[2] + v[7] - v[28] - v[11] + v[2] + 1.0051962071023857f * (v[3] * v[3] + v[20] * v[20]) - v[13];
  v[28] = 0.0067608399999999997f + v[28] + v[2] + 1.0051962071023857f * (v[14] * v[14] + v[20] * v[20]);
  v[2] = v[28] - v[13];
  v[11] = sinf(x[2]);
  v[7] = 0 - v[11];
  v[4] = cosf(x[2]);
  v[31] = -5.4000000000000002e-07f + v[6] * v[27] - v[9] - 0.41322542755548364f * v[32] * v[31];
  v[31] = 0.0011927299999999999f + (v[33] * (2.3960000000000001e-05f + v[23] * v[27] + (-v[26]) * v[19] - 0.41322542755548364f * v[32] * v[29]) + v[24] * 2.0f * v[31]) * v[18] - v[24] * v[31] - 1.0051962071023857f * v[14] * v[20];
  v[14] = v[7] * v[3] + v[4] * 2.0f * v[31];
  v[18] = v[14] * v[7];
  v[34] = 0.1191f + -0.007537227868035604f + 0.55040249791160867f * v[34];
  v[20] = -0.013875959999999996f - v[34];
  v[25] = 0.014660529299798507f + 0.55040249791160867f * v[25];
  v[21] = 0.020877806341327913f + 0.55040249791160867f * v[21];
  v[7] = 0.21453992999999999f + v[7] * v[25] + v[4] * v[21];
  v[19] = 0.18829697999999995f - v[7];
  v[11] = -0.22099008000000001f + v[4] * v[25] + v[11] * v[21];
  v[23] = -0.19706281999999994f - v[11];
  v[33] = 0.010744719999999999f + v[18] + v[13] + 1.4122658670597188f * (v[23] * v[23] + v[20] * v[20]);
  v[24] = cosf(x[1]);
  v[11] = -0.06851325498148611f + 0.65232784661517518f * v[11];
  v[7] = 0.065465616512459274f + 0.65232784661517518f * v[7];
  v[0] = 0.024225859999999998f + v[24] * v[11] + v[0] * v[7];
  v[32] = -0.027326039999999999f - v[0];
  v[34] = -0.062f + (-1 * -1 * (1 - v[24]) + v[24]) * (-0.0048242848934816921f + 0.65232784661517518f * v[34]);
  v[29] = 0.0082979300000000002f - v[34];
  v[0] = -0.0081413412145230606f + 0.70206655576427979f * v[0];
  v[34] = 0.0024722308649269098f + 0.70206655576427979f * v[34];
  y[0] = 0.01056031f + (v[1] * (0.0099682399999999997f + v[3] + v[2] - v[2] - v[18] + v[13] + 1.4122658670597188f * (v[20] * v[20] + v[19] * v[19]) - v[33]) + v[24] * 2.0f * (0.0071000300000000002f + v[14] * v[4] - v[31] - 1.4122658670597188f * v[23] * v[19])) * v[1] + v[33] + 1.8552391247653133f * (v[32] * v[32] + v[29] * v[29]) + 8.8695656399999994f * (v[0] * v[0] + v[34] * v[34]);
  y[1] = -1 * (-1 * (0.016926259999999999f + v[2] + v[13] + 1.4122658670597188f * (v[23] * v[23] + v[19] * v[19])) + v[7] * -6.2270253999999996f * (0 - -1 * v[7]) - v[11] * -6.2270253999999996f * -1 * v[11]);
  y[2] = v[28] + 4.0620620699999996f * (v[25] * v[25] + v[21] * v[21]);
  y[3] = -1 * (-1 * v[5] + v[17] * -2.2357691099999997f * (0 - -1 * v[17]) - v[30] * -2.2357691099999997f * -1 * v[30]);
  y[4] = v[16] + 1.6886640499999999f * (v[22] * v[22] + v[10] * v[10]);
  y[5] = -1 * (-1 * v[12] + -0.0015358940101481465f - v[8] * -0.86690734000000003f * -1 * v[8]);
  y[6] = 0.0022466289534972639f;
}

uint8_t Inertia_Sched_Params_Valid(const Inertia_Sched_Params_TypeDef *p) {
  return (p != NULL && isfinite(p->J_Armature) && isfinite(p->J_Ref) &&
          isfinite(p->Alpha_Min) && isfinite(p->Alpha_Max) &&
          isfinite(p->Kp_Base) && isfinite(p->Ki_Base) &&
          isfinite(p->Kd_Base) && isfinite(p->Filter_Tau_S) &&
          p->J_Armature >= 0.0f && p->J_Ref > 0.0f &&
          p->Alpha_Min > 0.0f && p->Alpha_Max >= p->Alpha_Min &&
          p->Kp_Base >= 0.0f && p->Ki_Base >= 0.0f &&
          p->Kd_Base >= 0.0f && p->Filter_Tau_S >= 0.0f)
             ? 1U
             : 0U;
}

int Inertia_Sched_Eval_Arm_Diag(const float q[INERTIA_SCHED_NQ],
                                float m_diag[INERTIA_SCHED_NQ]) {
  if (m_diag == NULL)
    return -1;
  if (q == NULL) {
    memset(m_diag, 0, sizeof(float) * INERTIA_SCHED_NQ);
    return -1;
  }
  for (unsigned i = 0U; i < INERTIA_SCHED_NQ; ++i) {
    if (!isfinite(q[i])) {
      memset(m_diag, 0, sizeof(float) * INERTIA_SCHED_NQ);
      return -1;
    }
  }

  float out[INERTIA_SCHED_NQ];
  crba_diag_forward_zero(q, out);
  for (unsigned i = 0U; i < INERTIA_SCHED_NQ; ++i) {
    if (!isfinite(out[i]) || out[i] < 0.0f) {
      memset(m_diag, 0, sizeof(float) * INERTIA_SCHED_NQ);
      return -1;
    }
  }
  memcpy(m_diag, out, sizeof(float) * INERTIA_SCHED_NQ);
  return 0;
}

int Inertia_Sched_Init(const Inertia_Sched_Params_TypeDef *params,
                       Inertia_Sched_State_TypeDef *state) {
  if (state != NULL)
    memset(state, 0, sizeof(*state));
  if (state == NULL || Inertia_Sched_Params_Valid(params) == 0U)
    return -1;
  return 0;
}

void Inertia_Sched_Reset(Inertia_Sched_State_TypeDef *state) {
  if (state != NULL)
    memset(state, 0, sizeof(*state));
}

int Inertia_Sched_Update(const Inertia_Sched_Params_TypeDef *params,
                         Inertia_Sched_State_TypeDef *state, float j_link,
                         float dt_s) {
  if (state == NULL)
    return -1;
  if (Inertia_Sched_Params_Valid(params) == 0U || !isfinite(j_link) ||
      j_link < 0.0f || !isfinite(dt_s) || dt_s <= 0.0f) {
    state->valid = 0U;
    return -1;
  }

  float j_eff = params->J_Armature + j_link;
  if (!isfinite(j_eff)) {
    state->valid = 0U;
    return -1;
  }

  float j_filt;
  if (state->initialized == 0U || params->Filter_Tau_S == 0.0f) {
    j_filt = j_eff;
  } else {
    float k = dt_s / (params->Filter_Tau_S + dt_s);
    j_filt = state->j_filtered + k * (j_eff - state->j_filtered);
  }

  float alpha_raw = j_filt / params->J_Ref;
  float alpha = fmaxf(params->Alpha_Min, fminf(params->Alpha_Max, alpha_raw));
  float kp = alpha * params->Kp_Base;
  float ki = alpha * params->Ki_Base;
  float kd = alpha * params->Kd_Base;
  if (!isfinite(j_filt) || !isfinite(alpha_raw) || !isfinite(alpha) ||
      !isfinite(kp) || !isfinite(ki) || !isfinite(kd)) {
    state->valid = 0U;
    return -1;
  }

  state->j_link = j_link;
  state->j_eff = j_eff;
  state->j_filtered = j_filt;
  state->alpha_raw = alpha_raw;
  state->alpha = alpha;
  state->kp = kp;
  state->ki = ki;
  state->kd = kd;
  state->initialized = 1U;
  state->valid = 1U;
  return 0;
}

int Inertia_Sched_Apply_PID(const Inertia_Sched_State_TypeDef *state,
                            PID_Struct_TypeDef *speed_pid) {
  if (state == NULL || speed_pid == NULL || state->valid == 0U ||
      !isfinite(state->kp) || !isfinite(state->ki) || !isfinite(state->kd))
    return -1;

  speed_pid->Kp = state->kp;
  speed_pid->Ki = state->ki;
  speed_pid->Kd = state->kd;
  return 0;
}

float Inertia_Sched_Step_PID(const Inertia_Sched_Params_TypeDef *params,
                             Inertia_Sched_State_TypeDef *state,
                             PID_Struct_TypeDef *speed_pid, float j_link,
                             float dt_s, float target_rad_s,
                             float feedback_rad_s, uint8_t anti_windup) {
  if (speed_pid == NULL)
    return 0.0f;

  speed_pid->Anti_Windup = (anti_windup != 0U) ? 1U : 0U;
  if (Inertia_Sched_Update(params, state, j_link, dt_s) == 0)
    (void)Inertia_Sched_Apply_PID(state, speed_pid);
  PID_Position_Calculate(speed_pid, target_rad_s, feedback_rad_s);
  return speed_pid->Output;
}
