#include "Stribeck.h"
#include "arm_math.h"
#include <math.h>
#include <stddef.h>

uint8_t Stribeck_Params_Valid(const Stribeck_Params_TypeDef *p) {
  return p != NULL && isfinite(p->Fc_Nm) && isfinite(p->Fs_Nm) &&
         isfinite(p->Vs_RadS) && isfinite(p->Fv_NmPerRadS) &&
         isfinite(p->Veps_RadS) && isfinite(p->Max_Nm) && p->Fc_Nm >= 0.0f &&
         p->Fs_Nm >= p->Fc_Nm && p->Vs_RadS > 0.0f && p->Fv_NmPerRadS >= 0.0f &&
         p->Veps_RadS > 0.0f && p->Max_Nm > 0.0f;
}

float Stribeck_Calculate(const Stribeck_Params_TypeDef *p,
                         float velocity_ref_rad_s) {
  if (!isfinite(velocity_ref_rad_s) || !Stribeck_Params_Valid(p))
    return 0.0f;

  float v = fabsf(velocity_ref_rad_s);
  float ratio = v / p->Vs_RadS;
  /* 限制指数输入，避免极端速度下的平方溢出影响 CMSIS 的快速近似。 */
  float exponent = -fminf(ratio * ratio, 80.0f);
  float decay;
  arm_vexp_f32(&exponent, &decay, 1U);
  float blend = fminf(v / p->Veps_RadS, 1.0f);
  float magnitude = p->Fc_Nm * blend + (p->Fs_Nm - p->Fc_Nm) * decay * blend +
                    p->Fv_NmPerRadS * v;
  return copysignf(fminf(magnitude, p->Max_Nm), velocity_ref_rad_s);
}
