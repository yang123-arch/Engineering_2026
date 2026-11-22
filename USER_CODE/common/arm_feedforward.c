#include "arm_feedforward.h"
#include "stm32g4xx_hal.h"
#include <math.h>
#include <string.h>

void Arm_FF_Init(arm_ff_config_t *config, arm_ff_state_t *state) {
  if (state != NULL)
    memset(state, 0, sizeof(*state));
  if (config == NULL)
    return;
  /* Motor feedback and calibration CSVs already use software-zero angles.
   * Do not subtract motor Zero_Offset_Rad a second time here. */
  const arm_ff_config_t defaults = {
      .model_encoder_zero = {0},
      .model_per_encoder = {1, 1, 1, 1, 1, 1, 1},
      /* Partial gravity compensation, NOT identified inertial parameters.
       * error_4/5: Pitch1 is posture-dependent; Pitch2 needs ~1.5 at supported
       * holds. See scripts/out/pitch2_error_4_5_rnea/report.md for residuals.
       * No torque evidence for the other five axes: retain model factor 1.
       */
      .gravity_scale = {1.0f, 0.4f, 1.5f, 1.0f, 1.0f, 1.0f, 1.0f},
      .torque_limit = {20.0f, 20.0f, 20.0f, 5.0f, 8.0f, 2.0f, 1.0f},
      .dynamic_gain = 0.0f,
      .engage_time_s = 0.5f,
  };
  *config = defaults;
}

static int clear_invalid(arm_ff_state_t *state) {
  memset(state, 0, sizeof(*state));
  return -1;
}

int Arm_FF_Update(const arm_ff_config_t *config, arm_ff_state_t *state,
                  const float joint_q[RNEA_NQ], const float v_ref[RNEA_NV],
                  const float a_ref[RNEA_NV], uint8_t valid_mask,
                  uint8_t enabled, float dt_s) {
  if (state == NULL)
    return -1;
  if (config == NULL || joint_q == NULL || v_ref == NULL || a_ref == NULL ||
      valid_mask != 0x7fU || !isfinite(dt_s) || dt_s <= 0.0f ||
      !isfinite(config->dynamic_gain) || config->dynamic_gain < 0.0f ||
      !isfinite(config->engage_time_s) || config->engage_time_s < 0.0f)
    return clear_invalid(state);

  float v[RNEA_NV], a[RNEA_NV], tau[RNEA_NV];
  for (unsigned i = 0; i < RNEA_NQ; ++i) {
    if (!isfinite(joint_q[i]) || !isfinite(config->model_encoder_zero[i]) ||
        !isfinite(config->model_per_encoder[i]) ||
        config->model_per_encoder[i] == 0.0f ||
        !isfinite(config->gravity_scale[i]) ||
        config->gravity_scale[i] < 0.0f || !isfinite(config->torque_limit[i]) ||
        config->torque_limit[i] < 0.0f)
      return clear_invalid(state);
    state->q_model[i] = (joint_q[i] - config->model_encoder_zero[i]) *
                        config->model_per_encoder[i];
    if (!isfinite(state->q_model[i]))
      return clear_invalid(state);
    v[i] = a[i] = 0.0f;
    if (config->dynamic_gain > 0.0f) {
      if (!isfinite(v_ref[i]) || !isfinite(a_ref[i]))
        return clear_invalid(state);
      v[i] = v_ref[i] * config->model_per_encoder[i];
      a[i] = a_ref[i] * config->model_per_encoder[i];
    }
  }
  rnea_gravity(state->q_model, state->gravity_raw);
  if (config->dynamic_gain > 0.0f)
    rnea_eval(state->q_model, v, a, tau);
  for (unsigned i = 0; i < RNEA_NV; ++i) {
    state->gravity_scaled[i] = state->gravity_raw[i] *
                               config->gravity_scale[i] *
                               config->model_per_encoder[i];
    state->dynamic[i] = config->dynamic_gain > 0.0f
                            ? config->dynamic_gain *
                                  (tau[i] - state->gravity_raw[i]) *
                                  config->model_per_encoder[i]
                            : 0.0f;
    if (!isfinite(state->gravity_raw[i]) ||
        !isfinite(state->gravity_scaled[i]) || !isfinite(state->dynamic[i]) ||
        !isfinite(state->gravity_scaled[i] + state->dynamic[i]))
      return clear_invalid(state);
  }
  state->valid = 1U;
  state->engage_gain =
      enabled != 0U ? (config->engage_time_s > 0.0f
                           ? fminf(1.0f, state->engage_gain +
                                             dt_s / config->engage_time_s)
                           : 1.0f)
                    : 0.0f;
  for (unsigned i = 0; i < RNEA_NV; ++i) {
    float torque = state->gravity_scaled[i] + state->dynamic[i];
    float limit = config->torque_limit[i];
    state->torque[i] =
        enabled != 0U ? state->engage_gain * fmaxf(-limit, fminf(limit, torque))
                      : 0.0f;
  }
  return 0;
}
