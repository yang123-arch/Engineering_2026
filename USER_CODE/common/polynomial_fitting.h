#ifndef POLYNOMIAL_FITTING_H
#define POLYNOMIAL_FITTING_H

#include <stdint.h>

/* 与 scripts/friction_id.py --position-model poly 输出一致的中心化多项式：
 *   q_clamped = clamp(input, Min_Input, Max_Input)
 *   qn = (q_clamped - Center) / Half_Span
 *   tau = clamp(sum_{k=0}^{Degree} Coefficients[k] * qn^k, -Max_Output, Max_Output)
 * 参数存放于 Flash 只读常量区，输入坐标与辨识报告相同（已扣软件零点 rad）。 */
#define POLY_FIT_MAX_DEGREE 5U

typedef struct {
  uint8_t Degree;
  float Coefficients[POLY_FIT_MAX_DEGREE + 1U];
  float Center;
  float Half_Span;
  float Min_Input;
  float Max_Input;
  float Max_Output;
} Poly_Fit_Params_TypeDef;

/* 参数有限且满足 Degree <= POLY_FIT_MAX_DEGREE、Half_Span/Max_Output > 0、
 * Max_Input >= Min_Input 时返回 1。 */
uint8_t Poly_Fit_Params_Valid(const Poly_Fit_Params_TypeDef *params);

/* 按中心化多项式计算前馈力矩 [N·m]；输入夹紧在标定区间内防外推翘偏，
 * 非法参数或非有限输入返回 0。 */
float Poly_Fit_Calculate(const Poly_Fit_Params_TypeDef *params, float input);

/* J4 线束静态力矩拟合（来源：static_calib/arm_static_model_params.h 联合拟合）。 */
extern const Poly_Fit_Params_TypeDef J4_Harness_Poly_Params;
float Poly_Fit_J4_Harness_Torque(float angle_rad);

/* J6 线束静态力矩拟合（来源：static_calib/arm_static_model_params.h 联合拟合）。 */
extern const Poly_Fit_Params_TypeDef J6_Harness_Poly_Params;
float Poly_Fit_J6_Harness_Torque(float angle_rad);

#endif
