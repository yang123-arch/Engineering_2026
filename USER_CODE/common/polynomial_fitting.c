#include "polynomial_fitting.h"
#include <math.h>
#include <stddef.h>

/* 拟合报告：scripts/out/j4_01_prelim/vofa_j4_03_friction.txt（data/vofa_j4_03.csv）
 * 覆盖区间 [-1.120834, +1.119166] rad（±64.2°），静态 RMS = 0.00346 N·m。 */
const Poly_Fit_Params_TypeDef J4_Harness_Poly_Params = {
    .Degree = 3U,
    .Coefficients = {-0.000674408511f, -0.0656907335f, -0.0096193403f,
                     0.0300126765f},
    .Center = 0.00492099999f,
    .Half_Span = 1.00600004f,
    .Min_Input = -1.00107896f,
    .Max_Input = 1.010921f,
    .Max_Output = 0.5f,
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
