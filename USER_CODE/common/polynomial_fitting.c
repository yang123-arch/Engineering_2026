#include "polynomial_fitting.h"
#include <math.h>
#include <stddef.h>

/* 拟合报告：experiment_one/output/static_calib/arm_static_model_params.h（与校准 URDF 联合拟合）
 * J4 线束弹性多项式（不含刚体重力）。 */
const Poly_Fit_Params_TypeDef J4_Harness_Poly_Params = {
    .Degree = 3U,
    .Coefficients = {-0.29384451f, 0.31725122f, 0.12112259f, -0.091684519f,
                     0.0f, 0.0f},
    .Center = -7.8669316e-05f,
    .Half_Span = 1.1975024f,
    .Min_Input = -1.1975811f,
    .Max_Input = 1.1974237f,
    .Max_Output = 0.489f,
};

/* 联合拟合解耦的 J6 线束弹性多项式（不含刚体重力）。 */
const Poly_Fit_Params_TypeDef J6_Harness_Poly_Params = {
    .Degree = 3U,
    .Coefficients = {-0.018188279f, -0.026074739f, 0.049105117f, 0.16548601f,
                     0.0f, 0.0f},
    .Center = -0.0063793636f,
    .Half_Span = 1.1919968f,
    .Min_Input = -1.1983762f,
    .Max_Input = 1.1856174f,
    .Max_Output = 0.1959f,
};

uint8_t Poly_Fit_Params_Valid(const Poly_Fit_Params_TypeDef *params) {
  if (params == NULL || params->Degree > POLY_FIT_MAX_DEGREE ||
      !isfinite(params->Center) || !isfinite(params->Half_Span) ||
      !(params->Half_Span > 0.0f) || !isfinite(params->Min_Input) ||
      !isfinite(params->Max_Input) ||
      !(params->Max_Input >= params->Min_Input) ||
      !isfinite(params->Max_Output) || !(params->Max_Output > 0.0f)) {
    return 0U;
  }
  for (uint8_t i = 0U; i <= params->Degree; i++) {
    if (!isfinite(params->Coefficients[i])) {
      return 0U;
    }
  }
  return 1U;
}

float Poly_Fit_Calculate(const Poly_Fit_Params_TypeDef *params, float input) {
  if (!isfinite(input) || !Poly_Fit_Params_Valid(params)) {
    return 0.0f;
  }

  float q = fmaxf(params->Min_Input, fminf(params->Max_Input, input));
  float qn = (q - params->Center) / params->Half_Span;
  float value = params->Coefficients[params->Degree];
  for (uint8_t i = params->Degree; i > 0U; i--) {
    value = value * qn + params->Coefficients[i - 1U];
  }
  return fmaxf(-params->Max_Output, fminf(params->Max_Output, value));
}

float Poly_Fit_J4_Harness_Torque(float angle_rad) {
  return Poly_Fit_Calculate(&J4_Harness_Poly_Params, angle_rad);
}

float Poly_Fit_J6_Harness_Torque(float angle_rad) {
  return Poly_Fit_Calculate(&J6_Harness_Poly_Params, angle_rad);
}
