#ifndef ARM_FEEDFORWARD_H
#define ARM_FEEDFORWARD_H

#include "rnea.h"
#include <stdint.h>

/* All SI, order Yaw/Pitch1/Pitch2/J4/J5/J6/J7.
 * joint_q is motor_data_t.Total_Angle_Rad, ALREADY software-zero corrected.
 * Default mapping: q_model = joint_q, matching the calibration CSV columns.
 * q_model = (joint_q - model_encoder_zero) * model_per_encoder.
 * model_encoder_zero is an OPTIONAL additional model offset, default all 0;
 * do not copy motor_data_t.Zero_Offset_Rad into it.
 * Generalized torque is mapped back by model_per_encoder, preserving power.
 */
typedef struct {
  float model_encoder_zero[RNEA_NQ];
  float model_per_encoder[RNEA_NQ];
  float gravity_scale[RNEA_NV];
  float torque_limit[RNEA_NV];
  /* Dynamic correction = gain * (RNEA(q,v_ref,a_ref) - g(q)).
   * Gravity calibration factors do NOT identify inertia/Coriolis factors.
   * Default 0: only Pitch2 currently has a trustworthy motion reference.
   */
  float dynamic_gain;
  float engage_time_s;
} arm_ff_config_t;

typedef struct {
  float q_model[RNEA_NQ];
  float gravity_raw[RNEA_NV];       /* model N m, before empirical scaling */
  float gravity_scaled[RNEA_NV];    /* encoder N m, before total FF limit */
  float dynamic[RNEA_NV];           /* encoder N m, reference based */
  float torque[RNEA_NV];            /* limited + ramped, before system soft start */
  float engage_gain;
  uint8_t valid;
} arm_ff_state_t;

void Arm_FF_Init(arm_ff_config_t *config, arm_ff_state_t *state);
/* valid_mask must include ALL seven initialized, fresh software-zero joint positions.
 * v_ref/a_ref use encoder rad/s, rad/s^2; never differentiate noisy feedback.
 * Disabled/invalid input: clear applied FF, still evaluate gravity if possible.
 * Returns 0 when the model was evaluated, -1 on invalid model input/config.
 */
int Arm_FF_Update(const arm_ff_config_t *config, arm_ff_state_t *state,
                  const float joint_q[RNEA_NQ], const float v_ref[RNEA_NV],
                  const float a_ref[RNEA_NV], uint8_t valid_mask,
                  uint8_t enabled, float dt_s);
#endif
