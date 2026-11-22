#ifndef STRIBECK_H
#define STRIBECK_H

#include <stdint.h>

/* 与 scripts/friction_id.py 的 Stribeck 模型一致，独立于关节、电机和 PID。
 * tau = smooth_sign(v) * [Fc + (Fs-Fc)*exp(-(abs(v)/Vs)^2)] + Fv*v
 * smooth_sign(v)=clamp(v/Veps,-1,1)，在零速附近连续退到 0。
 * 输入速度单位 rad/s，输出补偿力矩单位 N·m；参数按同一轴端和方向辨识。 */
typedef struct {
  float Fc_Nm;
  float Fs_Nm;
  float Vs_RadS;
  float Fv_NmPerRadS;
  float Veps_RadS;
  float Max_Nm;
} Stribeck_Params_TypeDef;

/* 参数有限且满足 0 <= Fc <= Fs、Vs/Veps/Max > 0、Fv >= 0 时返回 1。 */
uint8_t Stribeck_Params_Valid(const Stribeck_Params_TypeDef *params);

/* 计算摩擦前馈并限幅到 ±Max_Nm；参数非法或速度非有限时返回 0。 */
float Stribeck_Calculate(const Stribeck_Params_TypeDef *params,
                         float velocity_ref_rad_s);

#endif
