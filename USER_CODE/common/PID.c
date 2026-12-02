//=====================================================================================
//                    PID[PID计算]
// PID_Init(PID_Struct_TypeDef *PID_Struct, float Kp, float Ki, float Kd, float Kf, float I_Output_Max, float Output_Max)
// PID_Position_Calculate(PID_Struct_TypeDef *PID_Struct, float Target, float Feedback)
//=====================================================================================

#include "PID.h"
#include "DWT.h"
#include <math.h>

/**
 * @brief PID前馈位置式计算
 *
 * @param PID数据结构体
 */
void PID_Position_Calculate(PID_Struct_TypeDef *PID_Struct, float Target, float Feedback)
{ 
    /*===| 赋值+输入低通滤波 |===*/
    PID_Struct->Target = PID_Struct->Targer_LowPass_K * Target + (1 - PID_Struct->Targer_LowPass_K) * PID_Struct->Target_Last;
    PID_Struct->Feedback = Feedback;
    
	/*===| 计算误差 |===*/
	PID_Struct->Error = PID_Struct->Target - PID_Struct->Feedback;
    
    float dt = DWT_GetDeltaT(&PID_Struct->DWT_Count);
    PID_Struct->Dt = (isfinite(dt) && dt > 0.0f) ? dt : 0.0f;
    /* 积分和微分均以秒为时间基准。 */
    /*===| 计算各部分输出 |===*/
    PID_Struct->K_Output =  PID_Struct->Kp * PID_Struct->Error;
    PID_Struct->D_Output = PID_Struct->Dt > 0.0f
        ? PID_Struct->Kd * (PID_Struct->Error - PID_Struct->Error_Last) / PID_Struct->Dt
        : 0.0f;
    PID_Struct->F_Output =  PID_Struct->Kf * PID_Struct->Target;

    float next_i = PID_Struct->I_Output + PID_Struct->Ki * PID_Struct->Error * PID_Struct->Dt;

	/*===| 积分输出限幅 |===*/
	if(next_i >  PID_Struct->I_Output_Max && PID_Struct->I_Output_Max != 0)	next_i =  PID_Struct->I_Output_Max;
	if(next_i < -PID_Struct->I_Output_Max && PID_Struct->I_Output_Max != 0)	next_i = -PID_Struct->I_Output_Max;

    /* 条件积分抗饱和：总输出已在同方向饱和时停止积分累积，误差反向时允许退饱和 */
    if (PID_Struct->Anti_Windup != 0U && PID_Struct->Output_Max >= 0.0f) {
      float raw_with_next_i = PID_Struct->K_Output + next_i + PID_Struct->D_Output + PID_Struct->F_Output;
      float delta_i = next_i - PID_Struct->I_Output;
      if ((raw_with_next_i > PID_Struct->Output_Max && delta_i > 0.0f) ||
          (raw_with_next_i < -PID_Struct->Output_Max && delta_i < 0.0f)) {
        next_i = PID_Struct->I_Output;
      }
    }
    PID_Struct->I_Output = next_i;

	/*===| 计算总输出 |===*/
	PID_Struct->Output = PID_Struct->K_Output + PID_Struct->I_Output + PID_Struct->D_Output + PID_Struct->F_Output;
    
	
    /*===| 输出限幅 |===*/
	if(PID_Struct->Output >  PID_Struct->Output_Max) PID_Struct->Output =  PID_Struct->Output_Max;
	if(PID_Struct->Output < -PID_Struct->Output_Max) PID_Struct->Output = -PID_Struct->Output_Max;
	
    /*===| 记录误差和输出 |===*/
	PID_Struct->Error_Last = PID_Struct->Error;
	PID_Struct->Target_Last = PID_Struct->Target;
}

/**
 * @brief PID增量式计算
 *
 * @param PID数据结构体
 */
void PID_Incress_Calculate(PID_Struct_TypeDef *PID_Struct, float Target, float Feedback)
{ 
	/*===| 计算误差 |===*/
    PID_Struct->Error_Last_Last = PID_Struct->Error_Last;
    PID_Struct->Error_Last = PID_Struct->Error;
	PID_Struct->Error = Target - Feedback;
    
    /*===| 计算各部分输出 |===*/
    float dt = DWT_GetDeltaT(&PID_Struct->DWT_Count);
    PID_Struct->Dt = (isfinite(dt) && dt > 0.0f) ? dt : 0.0f;
    float derivative = PID_Struct->Dt > 0.0f ? (PID_Struct->Error - PID_Struct->Error_Last) / PID_Struct->Dt : 0.0f;
    PID_Struct->Output += PID_Struct->Kp * (PID_Struct->Error - PID_Struct->Error_Last)
                        + PID_Struct->Ki * PID_Struct->Error * PID_Struct->Dt
                        + PID_Struct->Kd * (derivative - PID_Struct->Derivative_Last);
    PID_Struct->Derivative_Last = derivative;
    
    /*===| 输出限幅 |===*/
	if(PID_Struct->Output >  PID_Struct->Output_Max)	PID_Struct->Output =  PID_Struct->Output_Max;
	if(PID_Struct->Output < -PID_Struct->Output_Max)	PID_Struct->Output = -PID_Struct->Output_Max;
}

/**
 * @brief PID参数初始化
 *
 * @param PID结构体
 * @param Kp, Ki, Kd, Kf, I_Output_Max, Output_Max
 */
void PID_Init(PID_Struct_TypeDef *PID_Struct, float Kp, float Ki, float Kd, float Kf, float I_Output_Max, float Output_Max)
{
    PID_Struct->Kp = Kp;
    PID_Struct->Ki = Ki;
    PID_Struct->Kd = Kd;
    PID_Struct->Kf = Kf;
    PID_Struct->I_Output_Max = I_Output_Max;
    PID_Struct->Output_Max = Output_Max;
    PID_Struct->Targer_LowPass_K = 1;
    PID_Struct->Anti_Windup = 0U;
}

void PID_Set_AntiWindup(PID_Struct_TypeDef *PID_Struct, uint8_t enabled)
{
    if (PID_Struct != NULL)
        PID_Struct->Anti_Windup = (enabled != 0U) ? 1U : 0U;
}

