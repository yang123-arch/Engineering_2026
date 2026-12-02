#ifndef INERTIA_SCHEDULING_H
#define INERTIA_SCHEDULING_H

#include "PID.h"
#include <stdint.h>

#define INERTIA_SCHED_NQ 7U

/* 速度环惯量调度参数（全部采用 SI 单位）：
 *   J_eff(q) = J_Armature + M_jj(q)
 *   alpha    = clamp(LPF(J_eff) / J_Ref, Alpha_Min, Alpha_Max)
 *   Kp(q) = alpha * Kp_Base, Ki(q) = alpha * Ki_Base, Kd(q) = alpha * Kd_Base
 * 外环位置 Kp 与速度 Kf 不随惯量缩放，保持速度闭环等效带宽与外环裕度一致。 */
typedef struct {
  float J_Armature;   /* 电机转子 + 减速器折算惯量 [kg·m²], >= 0 */
  float J_Ref;        /* 基准增益对应的参考总惯量 [kg·m²], > 0 */
  float Alpha_Min;    /* 缩放因子下限, > 0 且 <= Alpha_Max */
  float Alpha_Max;    /* 缩放因子上限, >= Alpha_Min */
  float Kp_Base;      /* 对应 J_Ref 的速度环基准 Kp [N·m/(rad/s)], >= 0 */
  float Ki_Base;      /* 对应 J_Ref 的速度环基准 Ki [N·m/rad], >= 0 */
  float Kd_Base;      /* 对应 J_Ref 的速度环基准 Kd [N·m·s/(rad/s)], >= 0 */
  float Filter_Tau_S; /* 有效惯量一阶低通时间常数 [s], >= 0 (0=不滤波) */
} Inertia_Sched_Params_TypeDef;

typedef struct {
  float j_link;        /* 当前输入连杆惯量 M_jj(q) [kg·m²] */
  float j_eff;         /* 总有效惯量 J_Armature + j_link [kg·m²] */
  float j_filtered;    /* 低通滤波后的有效惯量 [kg·m²] */
  float alpha_raw;     /* 限幅前 j_filtered / J_Ref */
  float alpha;         /* 限幅后调度因子 [Alpha_Min, Alpha_Max] */
  float kp;            /* 当前调度后的速度环 Kp */
  float ki;            /* 当前调度后的速度环 Ki */
  float kd;            /* 当前调度后的速度环 Kd */
  uint8_t initialized; /* 1=已完成首次有效初始化 */
  uint8_t valid;       /* 1=最近一次更新有效 */
} Inertia_Sched_State_TypeDef;

/* 参数全部有限且满足 J_Armature>=0, J_Ref>0, 0<Alpha_Min<=Alpha_Max,
 * Kp/Ki/Kd_Base>=0, Filter_Tau_S>=0 时返回 1。 */
uint8_t Inertia_Sched_Params_Valid(const Inertia_Sched_Params_TypeDef *params);

/* 基于 v1_1v1_2.urdf 生成的 C99 单精度 CRBA 对角惯量核，顺序为
 * Yaw, Pitch1, Pitch2, J4, J5, J6, J7 [rad] -> M_jj(q) [kg·m²]。
 * 成功返回 0；输入为空或含非有限值时将 m_diag 置 0 并返回 -1。 */
int Inertia_Sched_Eval_Arm_Diag(const float q[INERTIA_SCHED_NQ],
                                float m_diag[INERTIA_SCHED_NQ]);

int Inertia_Sched_Init(const Inertia_Sched_Params_TypeDef *params,
                       Inertia_Sched_State_TypeDef *state);
void Inertia_Sched_Reset(Inertia_Sched_State_TypeDef *state);

/* 按当前连杆惯量与周期更新调度状态；输入非法时返回 -1 并置 valid=0，
 * 若已完成过初始化则保留上次有效滤波状态与增益。 */
int Inertia_Sched_Update(const Inertia_Sched_Params_TypeDef *params,
                         Inertia_Sched_State_TypeDef *state, float j_link,
                         float dt_s);

/* 仅更新 speed_pid->Kp/Ki/Kd，不改 Kf 与已有积分状态 I_Output（无扰切换）。 */
int Inertia_Sched_Apply_PID(const Inertia_Sched_State_TypeDef *state,
                            PID_Struct_TypeDef *speed_pid);

/* 组合更新调度参数、应用增益并执行单步带可选抗饱和的速度环计算。 */
float Inertia_Sched_Step_PID(const Inertia_Sched_Params_TypeDef *params,
                             Inertia_Sched_State_TypeDef *state,
                             PID_Struct_TypeDef *speed_pid, float j_link,
                             float dt_s, float target_rad_s,
                             float feedback_rad_s, uint8_t anti_windup);

#endif /* INERTIA_SCHEDULING_H */
