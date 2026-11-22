//=====================================================================================
//                  chirp_pid_test[关节测试：扫频 / 匀速往返 / 正弦跟踪 /
//                  闭环扫频]
//      说明见 chirp_pid_test.h
//=====================================================================================
#include "chirp_pid_test.h"
#include "Function.h"
#include "USB_Driver.h"
#include "motor_init.h"
#include <math.h>
#include <string.h>

#define MOTOR_TEST_2PI 6.28318530717958647692f
/* 位置参考以浮点数生成，不能用 == 判断是否到达目标。
   该值约为 0.00057°，只用于消除计算舍入造成的状态机卡住。 */
#define MOTOR_TEST_REFERENCE_EPSILON 1.0e-5f

/* 模式执行函数只生成本拍指令，PID、力矩叠加和发送由公共流程完成。 */
typedef struct {
  float Velocity_FF;      // 位置轨迹的解析速度[rad/s]
  float Speed_Set;        // 模式直接给出的速度目标[rad/s]
  float Torque_Bias;      // 控制器额外保持力矩[N·m]
  uint8_t Override_Speed; // 1 = 使用 Speed_Set，0 = 位置环输出 + Velocity_FF
} Motor_Test_Command_TypeDef;

/* 默认参数。安全区间和 Limit 默认不限（±1e6），按关节另填 */
Motor_Test_StructTypeDef Motor_Test = {
    .Test = MOTOR_TEST_TYPE_SWEEP,
    .Target = 0.0f,
    .Target_From_Enable = 1U,
    .Ramp_Speed = 20.0f * DEG_TO_RAD,
    .Control_Enabled = 1U,
    .Safe_Min = -1.0e6f,
    .Safe_Max = 1.0e6f,
    .Limit_Min = -1.0e6f,
    .Limit_Max = 1.0e6f,
    .Feedforward = 0.0f,

    .Settle_Tol = 10.0f * DEG_TO_RAD,
    .Settle_Speed = 2.0f * RPM_TO_RAD_S,
    .Settle_Time = 0.5f,
    .Guard = 6.0f * DEG_TO_RAD,
    .Sweep_Pos_BW = 1.0f,
    .F0 = 5.0f,
    .F1 = 50.0f,
    .Duration = 20.0f,
    .Amp = 2.0f,
    .Type = CHIRP_LOG,

    .Ramp_Speeds = {0.017453293f, 0.034906585f, 0.087266463f, 0.174532925f,
                    0.349065850f, 0.698131701f, 1.047197551f},
    .Ramp_Speed_Num = 7U,
    .Ramp_Passes = 4U,
    .Ramp_Pass_Time = 15.0f,
    .Ramp_Dwell = 0.5f,
    .Ramp_Stage_Timeout = 30.0f,
    .Trajectory_V_Max = 1.0f,
    .Trajectory_A_Max = 1.0f,

    .Sine_Amp = 10.0f * DEG_TO_RAD,
    .Sine_Freq = 0.2f,
    .Sine_Cycles = 5U,

    .Loop_Speed = 10.0f * DEG_TO_RAD,
    .Loop_Passes = 4U,
    .Loop_Track_Guard = 5.0f * DEG_TO_RAD,
    .Loop_Settle_Tol = 1.0f * DEG_TO_RAD,
    .Loop_Settle_Speed = 0.05f,
    .Loop_Settle_Time = 0.25f,
    .Loop_Settle_Timeout = 30.0f,
    .Loop_Cruise_Tol = 0.08f,
    .Loop_Lead_Time = 0.2f,
    .Loop_Cruise_Timeout = 2.0f,
};

/* 闭环扫频：进入匀速段后等多久再开始扫频（让加速段的过渡衰减），以及扫频结束到
   开始减速之间至少留多少余量[s]；扫频至少要覆盖起始频率的几个周期 */
#define MOTOR_TEST_LOOP_TAIL_S 0.1f
#define MOTOR_TEST_LOOP_MIN_PERIODS 4.0f
/* 匀速段准入判断用的速度滤波时间常数[s]。电机速度反馈量化台阶约 0.022 rad/s，
   Pitch2 在 0.10 rad/s 匀速时实测单拍读数在 -0.25 ~ +0.16 rad/s 之间抖动，
   直接和 Run_Cruise_Tol 比会让连续合格计数反复清零；
   滤波只用于准入，控制环仍用原始 Speed。 */
#define MOTOR_TEST_LOOP_SPEED_FILTER_S 0.1f

/* USB 发送用两块缓冲轮流写：一块交给 USB 发送时，往另一块里攒帧 */
static uint8_t s_usb_buf[2][MOTOR_TEST_BUF_FRAMES * MOTOR_TEST_FRAME_BYTES];
static uint8_t s_usb_fill; // 正在写的那一块
static uint16_t s_usb_len; // 这一块已写的字节数

/*===|==================== USB 记录 ====================|===*/

/**
 * @brief 按小端写一个 float
 */
static void Motor_Test_Put_Float(uint8_t *p, float f) {
  uint32_t u;
  memcpy(&u, &f, sizeof(u));
  p[0] = (uint8_t)u;
  p[1] = (uint8_t)(u >> 8);
  p[2] = (uint8_t)(u >> 16);
  p[3] = (uint8_t)(u >> 24);
}

/**
 * @brief 追加一帧 JustFloat，USB 空闲时把攒下的帧发出去
 * @note  USB_Send 不复制数据：交出去的那块在下一次 USB_Send 返回 OK
 *        之前不能动。返回 OK 说明上一块已经发完，这时换回去写才安全
 */
static void Motor_Test_Send(Motor_Test_StructTypeDef *t,
                            const float ch[MOTOR_TEST_CH]) {
  if (s_usb_len + MOTOR_TEST_FRAME_BYTES <= sizeof(s_usb_buf[0])) {
    uint8_t *p = &s_usb_buf[s_usb_fill][s_usb_len];
    for (uint8_t i = 0; i < MOTOR_TEST_CH; i++)
      Motor_Test_Put_Float(p + 4U * i, ch[i]);
    p[4U * MOTOR_TEST_CH + 0U] = 0x00U; /* JustFloat 帧尾 */
    p[4U * MOTOR_TEST_CH + 1U] = 0x00U;
    p[4U * MOTOR_TEST_CH + 2U] = 0x80U;
    p[4U * MOTOR_TEST_CH + 3U] = 0x7FU;
    s_usb_len += MOTOR_TEST_FRAME_BYTES;
  } else {
    t->Drop++;
  }

  if (s_usb_len > 0U &&
      USB_Send(s_usb_buf[s_usb_fill], (uint8_t)s_usb_len) == 0U) {
    s_usb_fill ^= 1U;
    s_usb_len = 0U;
  }
}

/*===|==================== 公共位置轨迹 ====================|===*/

static float Motor_Test_Clamp(const Motor_Test_StructTypeDef *t, float a) {
  if (a > t->Safe_Max)
    return t->Safe_Max;
  if (a < t->Safe_Min)
    return t->Safe_Min;
  return a;
}

static uint8_t Motor_Test_Reference_At_Goal(const Motor_Test_StructTypeDef *t,
                                            float goal) {
  return isfinite(t->Angle_Set) && isfinite(goal) &&
         fabsf(t->Angle_Set - goal) <= MOTOR_TEST_REFERENCE_EPSILON;
}

static uint8_t Motor_Test_Endpoint_Stable(const Motor_Test_StructTypeDef *t,
                                          float goal, float angle, float speed,
                                          float angle_tol, float speed_tol) {
  return Motor_Test_Reference_At_Goal(t, goal) && isfinite(angle) &&
         isfinite(speed) && isfinite(angle_tol) && angle_tol >= 0.0f &&
         isfinite(speed_tol) && speed_tol >= 0.0f &&
         fabsf(angle - goal) <= angle_tol && fabsf(speed) <= speed_tol;
}

/*
 * 所有点到点测试运动统一使用 Trajectory_occurs：
 *   - Angle_Set 是规划器 q_ref；返回值是规划器 v_ref；
 *   - Safe/Limit 仍由测试状态机分别负责目标和实际保护；
 *   - 速度/加速度请求不能突破 Trajectory_V_Max/Trajectory_A_Max。
 * 这样闭环扫频、匀速往返和准备/返回阶段使用同一套离散轨迹。
 */
static int Motor_Test_Trajectory_Begin(Motor_Test_StructTypeDef *t,
                                       float q_initial) {
  Trajectory_Limits_TypeDef limits;
  if (t == NULL || !isfinite(q_initial) || !isfinite(t->Limit_Min) ||
      !isfinite(t->Limit_Max) || !(t->Limit_Max > t->Limit_Min) ||
      !isfinite(t->Trajectory_V_Max) || !(t->Trajectory_V_Max > 0.0f) ||
      !isfinite(t->Trajectory_A_Max) || !(t->Trajectory_A_Max > 0.0f) ||
      q_initial < t->Limit_Min || q_initial > t->Limit_Max)
    return -1;

  limits.q_min = t->Limit_Min;
  limits.q_max = t->Limit_Max;
  limits.v_max = t->Trajectory_V_Max;
  limits.a_max = t->Trajectory_A_Max;
  if (Trajectory_Init(&t->Trajectory, &limits, q_initial) < 0)
    return -1;
  t->Trajectory_Ready = 1U;
  t->Trajectory_Error = 0U;
  return 0;
}

static int Motor_Test_Trajectory_Move(Motor_Test_StructTypeDef *t, float goal,
                                      float speed, float accel,
                                      float *velocity) {
  if (t == NULL || velocity == NULL || !isfinite(goal) || !isfinite(speed) ||
      !(speed > 0.0f) || !isfinite(accel) || !(accel > 0.0f) ||
      !isfinite(t->Safe_Min) || !isfinite(t->Safe_Max) ||
      !(t->Safe_Max > t->Safe_Min))
    return -1;

  if (t->Trajectory_Ready == 0U &&
      Motor_Test_Trajectory_Begin(t, t->Angle_Set) != 0)
    return -1;

  /* 目标由测试安全区裁剪；规划器的状态区间使用更宽的实际 Limit，
     允许“使能时反馈在 Safe 外、但仍在 Limit 内”时平滑移入 Safe。 */
  goal = Motor_Test_Clamp(t, goal);
  t->Trajectory.limits.v_max = fminf(speed, t->Trajectory_V_Max);
  t->Trajectory.limits.a_max = fminf(accel, t->Trajectory_A_Max);
  if (!(t->Trajectory.limits.v_max > 0.0f) ||
      !(t->Trajectory.limits.a_max > 0.0f))
    return -1;

  Trajectory_Result_EnumTypeDef result =
      Trajectory_Step(&t->Trajectory, goal, t->Dt);
  if (result < 0 || !isfinite(t->Trajectory.q_ref) ||
      !isfinite(t->Trajectory.v_ref))
    return -1;

  t->Angle_Set = t->Trajectory.q_ref;
  *velocity = t->Trajectory.v_ref;
  return 0;
}

static float Motor_Test_Trajectory_Execute(Motor_Test_StructTypeDef *t,
                                           float goal, float speed,
                                           float accel) {
  float velocity = 0.0f;
  if (Motor_Test_Trajectory_Move(t, goal, speed, accel, &velocity) != 0) {
    t->Trajectory_Error = 1U;
    return 0.0f;
  }
  return velocity;
}

static float Motor_Test_Hold_Execute(Motor_Test_StructTypeDef *t,
                                     uint8_t move) {
  return move ? Motor_Test_Trajectory_Execute(t, t->Target, t->Ramp_Speed,
                                              t->Ramp_Accel)
              : 0.0f;
}

/* 故障退出和普通 HOLD/DONE 不同：撤掉全部指令并请求驱动失能。
   失败时仍不下发前馈，后续 FAULT 拍重试；成功后不重复发失能命令。
   失能不等于机械安全保持，重力负载必须有外部支撑/抱闸。 */
static void Motor_Test_Fault_Stop(Motor_Test_StructTypeDef *t) {
  t->Sine_Running = 0U;
  Chirp_Stop(&t->Chirp);
  t->V_Ref = 0.0f;
  t->Chirp_Out = 0.0f;
  t->Ctrl_Out = 0.0f;
  t->Command_Out = 0.0f;
  t->Trajectory_Ready = 0U;
  t->Trajectory_Error = 0U;
  if (t->Joint != NULL) {
    joint_reset(t->Joint);
    motor_device_t *dev = t->Joint->dev;
    if (dev != NULL)
      t->Disable_Status = dev->enabled != 0U ? motor_disable(dev) : 0;
  }
}

static void Motor_Test_Latch_Fault(Motor_Test_StructTypeDef *t, uint32_t reason,
                                   float angle) {
  if (t->Phase != MOTOR_TEST_FAULT)
    t->Abort++;
  t->Phase = MOTOR_TEST_FAULT;
  t->Fault_Reason |= reason;
  t->Last_Fault_Reason = t->Fault_Reason;
  t->Last_Fault_Angle = angle;
  t->Last_Fault_Speed = t->Speed;
  Motor_Test_Fault_Stop(t);
}

/*===|==================== 扫频模式 ====================|===*/

/* 等待到位并初始化本轮扫频；0=已开始，-1=尚未到位或扫频参数不合法。 */
static int Motor_Test_Sweep_Begin(Motor_Test_StructTypeDef *t, float angle) {
  float target = Motor_Test_Clamp(t, t->Target);
  if (Motor_Test_Reference_At_Goal(t, target) &&
      fabsf(angle - target) <= t->Settle_Tol &&
      fabsf(t->Speed) <= t->Settle_Speed) {
    t->Settle_Cnt++;
    t->Settle_Sum += t->Ctrl_Out; /* 上一拍输出，不含应用层重力前馈。 */
  } else {
    t->Settle_Cnt = 0U;
    t->Settle_Sum = 0.0f;
  }
  if (t->Settle_Cnt == 0U ||
      !((float)t->Settle_Cnt * t->Dt >= t->Settle_Time) ||
      Chirp_Init(&t->Chirp, t->F0, t->F1, t->Duration, t->Amp, t->Type) != 0)
    return -1;

  /* 弱位置环不能承担原保持力矩，使用到位期间平均输出作为常值补偿。 */
  t->Hold_Torque = t->Settle_Sum / (float)t->Settle_Cnt;
  t->Sweep_Center = angle;
  t->Joint->speed_pid.I_Output = 0.0f; /* 积分已算进 Hold_Torque。 */
  Chirp_Start(&t->Chirp);
  return 0;
}

static void Motor_Test_Sweep_Execute(Motor_Test_StructTypeDef *t, float angle,
                                     uint8_t advance, uint8_t move,
                                     Motor_Test_Command_TypeDef *command) {
  if (advance && t->Phase == MOTOR_TEST_HOLD) {
    if (Motor_Test_Sweep_Begin(t, angle) == 0)
      t->Phase = MOTOR_TEST_SWEEP;
  } else if (advance && t->Phase == MOTOR_TEST_SWEEP) {
    if (fabsf(angle - t->Sweep_Center) > t->Guard) {
      Chirp_Stop(&t->Chirp);
      t->Abort++;
      t->Phase = MOTOR_TEST_DONE;
    } else if (t->Chirp.Running == 0U) {
      t->Phase = MOTOR_TEST_DONE;
    }
  }

  if (t->Phase == MOTOR_TEST_SWEEP) {
    command->Override_Speed = 1U;
    command->Speed_Set =
        MOTOR_TEST_2PI * t->Sweep_Pos_BW * (t->Sweep_Center - angle);
    command->Torque_Bias = t->Hold_Torque;
  } else {
    command->Velocity_FF = Motor_Test_Hold_Execute(t, move);
  }
  t->Chirp_Out = Chirp_Calculate(&t->Chirp, t->Dt);
}

/*===|==================== 匀速往返模式 ====================|===*/

/* 第 i 档半行程[rad]：受安全区间和每趟时长限制。 */
static float Motor_Test_Ramp_Half(const Motor_Test_StructTypeDef *t,
                                  uint8_t i) {
  float half = 0.5f * (t->Safe_Max - t->Safe_Min);
  if (t->Ramp_Travel > 0.0f)
    return fminf(half, 0.5f * t->Ramp_Travel);
  float h = 0.5f * t->Ramp_Speeds[i] * t->Ramp_Pass_Time;
  if (t->Ramp_Accel > 0.0f) {
    float v = t->Ramp_Speeds[i];
    float ta = v / t->Ramp_Accel;
    float duration = t->Ramp_Pass_Time;
    h = (duration >= 2.0f * ta) ? 0.5f * v * (duration - ta)
                                : 0.125f * t->Ramp_Accel * duration * duration;
  }
  return (h < half) ? h : half;
}

static float Motor_Test_Ramp_Center(const Motor_Test_StructTypeDef *t) {
  return 0.5f * (t->Safe_Min + t->Safe_Max);
}

/**
 * @brief 第 i 档离 from 近的那一端
 */
static float Motor_Test_Ramp_Near_End(const Motor_Test_StructTypeDef *t,
                                      uint8_t i, float from) {
  float c = Motor_Test_Ramp_Center(t);
  float h = Motor_Test_Ramp_Half(t, i);
  return (from >= c) ? c + h : c - h;
}

/**
 * @brief 参数检查通过后从第 0 档开始；不合法返回 -1
 */
static int Motor_Test_Ramp_Begin(Motor_Test_StructTypeDef *t, float angle) {
  if (t->Ramp_Speed_Num == 0U ||
      t->Ramp_Speed_Num > MOTOR_TEST_RAMP_SPEED_MAX || t->Ramp_Passes == 0U ||
      !isfinite(t->Ramp_Stage_Timeout) || !(t->Ramp_Stage_Timeout > 0.0f) ||
      !isfinite(t->Ramp_Travel) || t->Ramp_Travel < 0.0f ||
      t->Ramp_Travel > t->Safe_Max - t->Safe_Min ||
      !(t->Ramp_Pass_Time > 0.0f) || !isfinite(t->Ramp_Pass_Time) ||
      !(t->Ramp_Speed > 0.0f) || !isfinite(t->Ramp_Speed) ||
      !isfinite(t->Ramp_Accel) || !(t->Ramp_Accel > 0.0f) ||
      !isfinite(t->Trajectory_V_Max) || !(t->Trajectory_V_Max > 0.0f) ||
      !isfinite(t->Trajectory_A_Max) || !(t->Trajectory_A_Max > 0.0f) ||
      t->Ramp_Speed > t->Trajectory_V_Max ||
      t->Ramp_Accel > t->Trajectory_A_Max || !isfinite(t->Ramp_Dwell) ||
      t->Ramp_Dwell < 0.0f || !isfinite(t->Settle_Tol) ||
      t->Settle_Tol < 0.0f || !isfinite(t->Settle_Speed) ||
      t->Settle_Speed < 0.0f || !(t->Safe_Max > t->Safe_Min))
    return -1;
  for (uint8_t i = 0; i < t->Ramp_Speed_Num; i++) {
    if (!(t->Ramp_Speeds[i] > 0.0f) || !isfinite(t->Ramp_Speeds[i]) ||
        t->Ramp_Speeds[i] > t->Trajectory_V_Max)
      return -1;
  }

  t->Ramp_Index = 0U;
  t->Ramp_Pass = 0U;
  t->Ramp_Timer = t->Ramp_Stage_Ticks = 0U;
  t->Trajectory_Ready = 0U;
  t->Ramp_Goal = Motor_Test_Ramp_Near_End(t, 0U, angle);
  t->Ramp_Step = MOTOR_TEST_RAMP_MOVE;
  return 0;
}

/**
 * @brief 往返的子阶段切换；返回 1 表示全部走完（已回到 Target）。
 * @note 参考位置到点只是必要条件；端点还必须满足实际角度、实际速度，
 *       并连续满足 Ramp_Dwell，才允许换向、换档或结束。
 */
static uint8_t Motor_Test_Ramp_Update(Motor_Test_StructTypeDef *t, float angle,
                                      float speed) {
  uint8_t endpoint_stable = Motor_Test_Endpoint_Stable(
      t, t->Ramp_Goal, angle, speed, t->Settle_Tol, t->Settle_Speed);

  switch (t->Ramp_Step) {
  case MOTOR_TEST_RAMP_MOVE:
    if (endpoint_stable) {
      t->Ramp_Step = MOTOR_TEST_RAMP_DWELL;
      t->Ramp_Timer = 0U;
    }
    break;

  case MOTOR_TEST_RAMP_DWELL:
    /* 任一拍离开端点位置或速度阈值，都重新开始连续停稳计时。 */
    if (!endpoint_stable) {
      t->Ramp_Timer = 0U;
      break;
    }
    t->Ramp_Timer++;
    if ((float)t->Ramp_Timer * t->Dt < t->Ramp_Dwell)
      break;
    if (t->Ramp_Pass < t->Ramp_Passes) {
      /* 这一档还没走完：走向另一端。 */
      float c = Motor_Test_Ramp_Center(t);
      float h = Motor_Test_Ramp_Half(t, t->Ramp_Index);
      t->Ramp_Goal = (t->Angle_Set >= c) ? c - h : c + h;
      t->Ramp_Step = MOTOR_TEST_RAMP_PASS;
      t->Ramp_Timer = 0U;
    } else if (t->Ramp_Index + 1U < t->Ramp_Speed_Num) {
      /* 换下一档：行程可能变了，先移到新行程同一侧的端点。 */
      t->Ramp_Index++;
      t->Ramp_Pass = 0U;
      t->Ramp_Goal = Motor_Test_Ramp_Near_End(t, t->Ramp_Index, t->Angle_Set);
      t->Ramp_Step = MOTOR_TEST_RAMP_MOVE;
      t->Ramp_Timer = 0U;
    } else {
      t->Ramp_Goal = Motor_Test_Clamp(t, t->Target);
      t->Ramp_Step = MOTOR_TEST_RAMP_RETURN;
      t->Ramp_Timer = 0U;
    }
    break;

  case MOTOR_TEST_RAMP_PASS:
    if (endpoint_stable) {
      t->Ramp_Pass++;
      t->Ramp_Step = MOTOR_TEST_RAMP_DWELL;
      t->Ramp_Timer = 0U;
    }
    break;

  default: /* MOTOR_TEST_RAMP_RETURN */
    if (!endpoint_stable) {
      t->Ramp_Timer = 0U;
      break;
    }
    t->Ramp_Timer++;
    if ((float)t->Ramp_Timer * t->Dt >= t->Ramp_Dwell)
      return 1U;
    break;
  }
  return 0U;
}

static void Motor_Test_Ramp_Execute(Motor_Test_StructTypeDef *t, float angle,
                                    uint8_t advance, uint8_t move,
                                    Motor_Test_Command_TypeDef *command) {
  if (advance && t->Phase == MOTOR_TEST_HOLD) {
    t->Phase = Motor_Test_Ramp_Begin(t, t->Angle_Set) == 0 ? MOTOR_TEST_RAMP
                                                           : MOTOR_TEST_DONE;
  } else if (advance && t->Phase == MOTOR_TEST_RAMP) {
    Motor_Test_Ramp_Step_EnumTypeDef previous_step = t->Ramp_Step;
    float previous_goal = t->Ramp_Goal;
    t->Ramp_Stage_Ticks++;
    if (Motor_Test_Ramp_Update(t, angle, t->Speed))
      t->Phase = MOTOR_TEST_DONE;
    if (t->Ramp_Step != previous_step || t->Ramp_Goal != previous_goal)
      t->Ramp_Stage_Ticks = 0U;
    if (t->Phase == MOTOR_TEST_RAMP &&
        (float)t->Ramp_Stage_Ticks * t->Dt > t->Ramp_Stage_Timeout)
      Motor_Test_Latch_Fault(t, MOTOR_TEST_REASON_PREPARE_TIMEOUT, angle);
  }

  if (t->Phase != MOTOR_TEST_RAMP) {
    command->Velocity_FF = Motor_Test_Hold_Execute(t, move);
    return;
  }
  float speed = t->Ramp_Step == MOTOR_TEST_RAMP_PASS
                    ? t->Ramp_Speeds[t->Ramp_Index]
                    : t->Ramp_Speed;
  if (move)
    command->Velocity_FF =
        Motor_Test_Trajectory_Execute(t, t->Ramp_Goal, speed, t->Ramp_Accel);
  if (t->Ramp_Step == MOTOR_TEST_RAMP_PASS &&
      fabsf(command->Velocity_FF) >= speed * 0.99999f)
    t->V_Ref = copysignf(speed, command->Velocity_FF);
}

/*===|==================== 正弦位置跟踪 ====================|===*/

static int Motor_Test_Sine_Begin(Motor_Test_StructTypeDef *t) {
  if (!isfinite(t->Target) || !isfinite(t->Sine_Amp) || !(t->Sine_Amp > 0.0f) ||
      !isfinite(t->Sine_Freq) || !(t->Sine_Freq > 0.0f) ||
      t->Sine_Freq * t->Dt >= 0.5f || t->Sine_Cycles == 0U ||
      !isfinite(t->Safe_Min) || !isfinite(t->Safe_Max) ||
      !(t->Safe_Max > t->Safe_Min) || t->Target - t->Sine_Amp < t->Safe_Min ||
      t->Target + t->Sine_Amp > t->Safe_Max || !isfinite(t->Ramp_Speed) ||
      !(t->Ramp_Speed > 0.0f) || !isfinite(t->Ramp_Accel) ||
      !(t->Ramp_Accel > 0.0f) || !isfinite(t->Trajectory_V_Max) ||
      !(t->Trajectory_V_Max > 0.0f) || !isfinite(t->Trajectory_A_Max) ||
      !(t->Trajectory_A_Max > 0.0f) || t->Ramp_Speed > t->Trajectory_V_Max ||
      t->Ramp_Accel > t->Trajectory_A_Max || !isfinite(t->Settle_Tol) ||
      t->Settle_Tol < 0.0f || !isfinite(t->Settle_Speed) ||
      t->Settle_Speed < 0.0f || !isfinite(t->Settle_Time) ||
      t->Settle_Time < 0.0f)
    return -1;
  float omega = MOTOR_TEST_2PI * t->Sine_Freq;
  float duration = (float)t->Sine_Cycles / t->Sine_Freq;
  if (!isfinite(omega) || !isfinite(duration) ||
      duration / t->Dt >= (float)UINT32_MAX)
    return -1;

  /* 从负峰值起步，正弦段首尾速度均为零。整条曲线须落在安全区间内，
     不靠逐拍截断正弦目标掩盖配置错误。 */
  t->Sine_Center = t->Target;
  t->Sine_Amp_Run = t->Sine_Amp;
  t->Sine_Omega = omega;
  t->Sine_Duration = duration;
  t->Sine_Ticks = 0U;
  t->Sine_Running = 0U;
  t->Settle_Cnt = 0U;
  t->Trajectory_Ready = 0U;
  return 0;
}

/* 返回本拍解析速度，仅用于记录；正弦模式只向现有位置环输入角度。 */
static float Motor_Test_Sine_Update(Motor_Test_StructTypeDef *t, float angle) {
  float first = t->Sine_Center - t->Sine_Amp_Run;
  if (t->Sine_Running == 0U) {
    float velocity =
        Motor_Test_Trajectory_Execute(t, first, t->Ramp_Speed, t->Ramp_Accel);
    if (Motor_Test_Reference_At_Goal(t, first) &&
        fabsf(angle - first) <= t->Settle_Tol &&
        fabsf(t->Speed) <= t->Settle_Speed)
      t->Settle_Cnt++;
    else
      t->Settle_Cnt = 0U;
    if (t->Settle_Cnt > 0U && (float)t->Settle_Cnt * t->Dt >= t->Settle_Time) {
      t->Sine_Running = 1U;
      t->Trajectory_Ready = 0U;
    }
    return velocity;
  }

  float elapsed = (float)(++t->Sine_Ticks) * t->Dt;
  if (elapsed >= t->Sine_Duration) {
    t->Angle_Set = first;
    t->Sine_Running = 0U;
    t->Trajectory_Ready = 0U;
    t->Phase = MOTOR_TEST_DONE;
    return 0.0f;
  }
  float phase = fmodf(t->Sine_Omega * elapsed, MOTOR_TEST_2PI);
  t->Angle_Set = t->Sine_Center - t->Sine_Amp_Run * cosf(phase);
  return t->Sine_Amp_Run * t->Sine_Omega * sinf(phase);
}

static void Motor_Test_Sine_Execute(Motor_Test_StructTypeDef *t, float angle,
                                    uint8_t advance, uint8_t move,
                                    Motor_Test_Command_TypeDef *command) {
  if (advance && t->Phase == MOTOR_TEST_HOLD) {
    if (Motor_Test_Sine_Begin(t) == 0) {
      t->Phase = MOTOR_TEST_SINE;
    } else {
      Motor_Test_Latch_Fault(t, MOTOR_TEST_REASON_SINE_CONFIG, angle);
    }
  }

  if (t->Phase == MOTOR_TEST_SINE) {
    float velocity = Motor_Test_Sine_Update(t, angle);
    if (t->Sine_Running)
      t->V_Ref = velocity;
  } else if (t->Phase != MOTOR_TEST_FAULT) {
    (void)Motor_Test_Hold_Execute(t, move);
  }
  /* 本模式只改变 Angle_Set；准备/返回也不叠加额外的轨迹速度前馈。 */
  (void)command;
}

/*===|==================== 闭环扫频 ====================|===*/

volatile uint8_t s_chirp_running =
    0; /* 供 Chirp_Calculate 读，避免被编译器优化掉。 */

/* 检查参数并算出本轮行程和扫频时长；0=可以开始，-1=参数不合法或匀速段太短。
   行程 = 加减速段 + 匀速段，匀速段 = 前置等待 + 扫频 + 余量；放不下时缩短扫频。
 */
static int Motor_Test_Loop_Begin(Motor_Test_StructTypeDef *t) {
  /* 本轮参数先抄成副本，之后整轮只读 Run_*：
     换段时改 Speed/Ramp_Accel/Dwell/F0/F1/Amp 不会和正在走的轨迹打架，
     F0 改了也不会绕过下面的 4 周期检查（Chirp_Init 自己不看这个）。 */
  t->Run_Loop_Speed = t->Loop_Speed;
  t->Run_Ramp_Speed = t->Ramp_Speed;
  t->Run_Ramp_Accel = t->Ramp_Accel;
  t->Run_Ramp_Dwell = t->Ramp_Dwell;
  t->Run_F0 = t->F0;
  t->Run_F1 = t->F1;
  t->Run_Amp = t->Amp;
  t->Run_Type = t->Type;
  t->Run_Target = t->Target;
  t->Run_Track_Guard = t->Loop_Track_Guard;
  t->Run_Loop_Passes = t->Loop_Passes;
  t->Run_Settle_Tol = t->Loop_Settle_Tol;
  t->Run_Settle_Speed = t->Loop_Settle_Speed;
  t->Run_Settle_Time = t->Loop_Settle_Time;
  t->Run_Settle_Timeout = t->Loop_Settle_Timeout;
  t->Run_Cruise_Tol = t->Loop_Cruise_Tol;
  t->Run_Lead_Time = t->Loop_Lead_Time;
  t->Run_Cruise_Timeout = t->Loop_Cruise_Timeout;
  if (!isfinite(t->Run_Loop_Speed) || !(t->Run_Loop_Speed > 0.0f) ||
      t->Loop_Passes == 0U || !isfinite(t->Loop_Track_Guard) ||
      !(t->Loop_Track_Guard > 0.0f) || !isfinite(t->Run_Ramp_Speed) ||
      !(t->Run_Ramp_Speed > 0.0f) || !isfinite(t->Run_Ramp_Accel) ||
      !(t->Run_Ramp_Accel > 0.0f) || !isfinite(t->Trajectory_V_Max) ||
      !(t->Trajectory_V_Max > 0.0f) || !isfinite(t->Trajectory_A_Max) ||
      !(t->Trajectory_A_Max > 0.0f) ||
      t->Run_Loop_Speed > t->Trajectory_V_Max ||
      t->Run_Ramp_Speed > t->Trajectory_V_Max ||
      t->Run_Ramp_Accel > t->Trajectory_A_Max || !isfinite(t->Run_Ramp_Dwell) ||
      t->Run_Ramp_Dwell < 0.0f || !isfinite(t->Safe_Min) ||
      !isfinite(t->Safe_Max) || !(t->Safe_Max > t->Safe_Min) ||
      !isfinite(t->Duration) || !(t->Duration > 0.0f) || !isfinite(t->Run_F0) ||
      !(t->Run_F0 > 0.0f) || !isfinite(t->Run_F1) || !(t->Run_F1 > 0.0f) ||
      fmaxf(t->Run_F0, t->Run_F1) * t->Dt >= 0.5f || !isfinite(t->Run_Amp)) {
    s_chirp_running = 1;
    return -1;
  }

  if (!isfinite(t->Run_Target) || t->Run_Target < t->Safe_Min ||
      t->Run_Target > t->Safe_Max || !isfinite(t->Run_Settle_Tol) ||
      !(t->Run_Settle_Tol > 0.0f) || !isfinite(t->Run_Settle_Speed) ||
      !(t->Run_Settle_Speed > 0.0f) || !isfinite(t->Run_Settle_Time) ||
      !(t->Run_Settle_Time > 0.0f) || !isfinite(t->Run_Settle_Timeout) ||
      !(t->Run_Settle_Timeout > t->Run_Settle_Time) ||
      !isfinite(t->Run_Cruise_Tol) || !(t->Run_Cruise_Tol > 0.0f) ||
      !isfinite(t->Run_Lead_Time) || !(t->Run_Lead_Time > 0.0f) ||
      !isfinite(t->Run_Cruise_Timeout) ||
      t->Run_Cruise_Timeout < t->Run_Lead_Time) {
    s_chirp_running = 2;
    return -1;
  }
  float v = t->Run_Loop_Speed;
  float accel_dist =
      (t->Run_Ramp_Accel > 0.0f) ? v * v / t->Run_Ramp_Accel : 0.0f;
  float margin = t->Run_Cruise_Timeout + MOTOR_TEST_LOOP_TAIL_S;
  float max_travel = t->Safe_Max - t->Safe_Min;
  if (t->Loop_Use_Explicit_Range) {
    float low = fminf(t->Loop_Start_Angle, t->Loop_End_Angle);
    float high = fmaxf(t->Loop_Start_Angle, t->Loop_End_Angle);
    if (!isfinite(low) || !isfinite(high) || !isfinite(t->Loop_Start_Angle) ||
        !isfinite(t->Loop_End_Angle) || !(high > low) || low < t->Safe_Min ||
        high > t->Safe_Max || !isfinite(t->Limit_Min) ||
        !isfinite(t->Limit_Max) || !(low - t->Run_Track_Guard > t->Limit_Min) ||
        !(high + t->Run_Track_Guard < t->Limit_Max)) {
      s_chirp_running = 3;
      return -1;
    }
    max_travel = high - low;
  }
  float chirp_time = fminf(t->Duration, (max_travel - accel_dist) / v - margin);
  if (!(chirp_time >=
        MOTOR_TEST_LOOP_MIN_PERIODS / fminf(t->Run_F0, t->Run_F1))) {
    s_chirp_running = 4;
    return -1;
  }
  if (Chirp_Init(&t->Chirp, t->Run_F0, t->Run_F1, chirp_time, t->Run_Amp,
                 t->Run_Type) != 0) {
    s_chirp_running = 5;
    return -1;
  }

  t->Loop_Chirp_Time = chirp_time;
  t->Loop_Half =
      0.5f * fminf(max_travel, accel_dist + v * (chirp_time + margin));
  t->Loop_Chirp_Started = 0U;
  t->Loop_Wait_Ticks = t->Loop_Settle_Ticks = t->Loop_Ready_Ticks = 0U;
  t->Ramp_Pass = 0U;
  t->Ramp_Timer = 0U;
  t->Sat_Count = 0U;
  t->Trajectory_Ready = 0U;
  float c = Motor_Test_Ramp_Center(t);
  t->Run_Loop_Start = (t->Angle_Set >= c) ? c + t->Loop_Half : c - t->Loop_Half;
  t->Run_Loop_End = (t->Angle_Set >= c) ? c - t->Loop_Half : c + t->Loop_Half;
  if (t->Loop_Use_Explicit_Range) {
    t->Run_Loop_Start = t->Loop_Start_Angle;
    t->Run_Loop_End = t->Loop_End_Angle;
  }
  t->Loop_Constant_Time =
      fabsf(t->Run_Loop_End - t->Run_Loop_Start) / v -
      ((t->Run_Ramp_Accel > 0.0f) ? v / t->Run_Ramp_Accel : 0.0f);
  t->Ramp_Goal = t->Run_Loop_Start;
  t->Ramp_Step = MOTOR_TEST_RAMP_MOVE;
  return 0;
}

/* 子阶段切换；参考到点后还须实际位置/速度连续停稳。
   返回 1 表示全部趟数结束，且实际回到本轮锁存 Target。 */
static uint8_t Motor_Test_Loop_Update(Motor_Test_StructTypeDef *t,
                                      float angle) {
  uint8_t endpoint_stable = Motor_Test_Endpoint_Stable(
      t, t->Ramp_Goal, angle, t->Speed, t->Run_Settle_Tol, t->Run_Settle_Speed);
  if (t->Ramp_Step != MOTOR_TEST_RAMP_PASS) {
    t->Loop_Wait_Ticks++;
    if ((float)t->Loop_Wait_Ticks * t->Dt > t->Run_Settle_Timeout) {
      Motor_Test_Latch_Fault(t, MOTOR_TEST_REASON_PREPARE_TIMEOUT, angle);
      return 0U;
    }
  }
  switch (t->Ramp_Step) {
  case MOTOR_TEST_RAMP_MOVE:
    if (endpoint_stable) {
      t->Ramp_Step = MOTOR_TEST_RAMP_DWELL;
      t->Ramp_Timer = 0U;
      t->Loop_Wait_Ticks = t->Loop_Settle_Ticks = 0U;
    }
    break;
  case MOTOR_TEST_RAMP_DWELL:
    /* 位置、速度或参考目标一旦不满足，两个连续计时器都清零。 */
    if (!endpoint_stable) {
      t->Ramp_Timer = 0U;
      t->Loop_Settle_Ticks = 0U;
      break;
    }
    t->Ramp_Timer++;
    t->Loop_Settle_Ticks++;
    if ((float)t->Ramp_Timer * t->Dt < t->Run_Ramp_Dwell ||
        (float)t->Loop_Settle_Ticks * t->Dt < t->Run_Settle_Time)
      break;
    t->Ramp_Timer = 0U;
    t->Loop_Wait_Ticks = t->Loop_Settle_Ticks = t->Loop_Ready_Ticks = 0U;
    if (t->Ramp_Pass < t->Run_Loop_Passes) {
      t->Ramp_Goal =
          (t->Ramp_Pass % 2U == 0U) ? t->Run_Loop_End : t->Run_Loop_Start;
      t->Loop_Chirp_Started = 0U;
      t->Ramp_Step = MOTOR_TEST_RAMP_PASS;
    } else {
      t->Ramp_Goal = t->Run_Target;
      t->Ramp_Step = MOTOR_TEST_RAMP_RETURN;
    }
    break;
  case MOTOR_TEST_RAMP_PASS:
    if (endpoint_stable) {
      Chirp_Stop(&t->Chirp);
      t->Ramp_Pass++;
      t->Ramp_Step = MOTOR_TEST_RAMP_DWELL;
      t->Ramp_Timer = 0U;
      t->Loop_Wait_Ticks = t->Loop_Settle_Ticks = 0U;
    }
    break;
  default:
    if (endpoint_stable)
      t->Loop_Settle_Ticks++;
    else
      t->Loop_Settle_Ticks = 0U;
    if ((float)t->Loop_Settle_Ticks * t->Dt >= t->Run_Settle_Time)
      return 1U;
    break;
  }
  return 0U;
}

static void Motor_Test_Loop_Execute(Motor_Test_StructTypeDef *t, float angle,
                                    uint8_t advance, uint8_t move,
                                    Motor_Test_Command_TypeDef *command) {
  if (advance && t->Phase == MOTOR_TEST_HOLD) {
    if (Motor_Test_Loop_Begin(t) == 0)
      t->Phase = MOTOR_TEST_LOOP;
    else
      Motor_Test_Latch_Fault(t, MOTOR_TEST_REASON_LOOP_CONFIG, angle);
  } else if (advance && t->Phase == MOTOR_TEST_LOOP) {
    /* 参数不稳时跟踪误差会越来越大：先于角度限位截住 */
    if (fabsf(t->Angle_Set - angle) > t->Run_Track_Guard) {
      Motor_Test_Latch_Fault(t, MOTOR_TEST_REASON_TRACK_ERROR, angle);
      return;
    }
    if (Motor_Test_Loop_Update(t, angle))
      t->Phase = MOTOR_TEST_DONE;
  }

  if (t->Phase != MOTOR_TEST_LOOP) {
    if (t->Phase == MOTOR_TEST_DONE) {
      if (move)
        command->Velocity_FF = Motor_Test_Trajectory_Execute(
            t, t->Run_Target, t->Run_Ramp_Speed, t->Run_Ramp_Accel);
    } else if (t->Phase != MOTOR_TEST_FAULT) {
      command->Velocity_FF = Motor_Test_Hold_Execute(t, move);
    }
    return;
  }
  float speed = t->Ramp_Step == MOTOR_TEST_RAMP_PASS ? t->Run_Loop_Speed
                                                     : t->Run_Ramp_Speed;
  if (move)
    command->Velocity_FF = Motor_Test_Trajectory_Execute(t, t->Ramp_Goal, speed,
                                                         t->Run_Ramp_Accel);

  /* 匀速段：记参考速度；等过渡衰减后开始本趟唯一一次扫频 */
  if (t->Ramp_Step == MOTOR_TEST_RAMP_PASS &&
      fabsf(command->Velocity_FF) >= t->Run_Loop_Speed * 0.99999f) {
    t->V_Ref = copysignf(t->Run_Loop_Speed, command->Velocity_FF);
    t->Ramp_Timer++;
    if (!t->Loop_Chirp_Started) {
      if (fabsf(t->Speed_Filt - t->V_Ref) <= t->Run_Cruise_Tol &&
          fabsf(t->Angle_Set - angle) <= t->Run_Settle_Tol)
        t->Loop_Ready_Ticks++;
      else
        t->Loop_Ready_Ticks = 0U;
      float remaining = t->Loop_Constant_Time - (float)t->Ramp_Timer * t->Dt;
      if ((float)t->Ramp_Timer * t->Dt > t->Run_Cruise_Timeout + t->Dt ||
          remaining + t->Dt < t->Loop_Chirp_Time + MOTOR_TEST_LOOP_TAIL_S) {
        Motor_Test_Latch_Fault(t, MOTOR_TEST_REASON_LOOP_CRUISE, angle);
        return;
      }
    }
    if (!t->Loop_Chirp_Started &&
        (float)t->Loop_Ready_Ticks * t->Dt >= t->Run_Lead_Time &&
        Chirp_Init(&t->Chirp, t->Run_F0, t->Run_F1, t->Loop_Chirp_Time,
                   t->Run_Amp, t->Run_Type) == 0) {
      Chirp_Start(&t->Chirp);
      t->Loop_Chirp_Started = 1U;
    }
  } else if (t->Ramp_Step == MOTOR_TEST_RAMP_PASS && t->Loop_Chirp_Started) {
    Chirp_Stop(&t->Chirp); /* 已经开始减速：不让扫频跨进减速段 */
  }
  t->Chirp_Out = Chirp_Calculate(&t->Chirp, t->Dt);

  /* 扫频期间速度环输出顶到限幅，测到的就是饱和后的回路，记下来给脚本判断 */
  if (t->Chirp.Running && t->Joint->speed_pid.Output_Max > 0.0f &&
      fabsf(t->Joint->speed_pid.Output) >=
          0.999f * t->Joint->speed_pid.Output_Max)
    t->Sat_Count++;
}

/*===|==================== 对外接口 ====================|===*/

int Motor_Test_Init(Motor_Test_StructTypeDef *t, joint_t *joint, float dt) {
  if (t == NULL || joint == NULL || joint->dev == NULL || !(dt > 0.0f) ||
      !isfinite(dt))
    return -1;

  t->Joint = joint;
  t->Dt = dt;
  t->Phase = MOTOR_TEST_HOLD;
  t->Hold_Torque = 0.0f;
  t->Sweep_Center = 0.0f;
  t->Angle_Set = 0.0f;
  t->Chirp_Out = 0.0f;
  t->Ctrl_Out = 0.0f;
  t->Total_Out = 0.0f;
  t->Speed = 0.0f;
  t->Speed_Filt = 0.0f;
  t->Log_Time_Cycles = 0U;
  t->Log_Last_Cycle = 0U;
  t->Log_Clock_Started = 0U;
  t->Log_Control_Time = t->Log_Submit_Time = t->Log_Feedback_Time = 0.0f;
  t->Log_Feedback_Torque = t->Log_Feedback_Angle = 0.0f;
  t->Log_Feedback_Count = t->Log_Saturation = 0U;
  t->V_Ref = 0.0f;
  t->Run_Last = 0U;
  t->Req_Last = 0U;
  t->Settle_Cnt = 0U;
  t->Settle_Sum = 0.0f;
  t->Ramp_Step = MOTOR_TEST_RAMP_MOVE;
  t->Ramp_Index = 0U;
  t->Ramp_Pass = 0U;
  t->Ramp_Goal = 0.0f;
  t->Ramp_Timer = t->Ramp_Stage_Ticks = 0U;
  t->Trajectory_Ready = 0U;
  t->Trajectory_Error = 0U;
  if (!(t->Trajectory_V_Max > 0.0f) || !isfinite(t->Trajectory_V_Max))
    t->Trajectory_V_Max = 1.0f;
  if (!(t->Trajectory_A_Max > 0.0f) || !isfinite(t->Trajectory_A_Max))
    t->Trajectory_A_Max = 1.0f;
  if (!(t->Ramp_Stage_Timeout > 0.0f) || !isfinite(t->Ramp_Stage_Timeout))
    t->Ramp_Stage_Timeout = 30.0f;
  t->Trajectory = (Trajectory_StructTypeDef){0};
  t->Sine_Center = 0.0f;
  t->Sine_Amp_Run = 0.0f;
  t->Sine_Omega = 0.0f;
  t->Sine_Duration = 0.0f;
  t->Sine_Ticks = 0U;
  t->Sine_Running = 0U;
  t->Loop_Half = 0.0f;
  t->Loop_Chirp_Time = 0.0f;
  t->Loop_Chirp_Started = 0U;
  t->Run_Loop_Speed = 0.0f;
  t->Run_Ramp_Speed = 0.0f;
  t->Run_Ramp_Accel = 0.0f;
  t->Run_Ramp_Dwell = 0.0f;
  t->Run_F0 = 0.0f;
  t->Run_F1 = 0.0f;
  t->Run_Amp = 0.0f;
  t->Run_Type = CHIRP_LOG;
  t->Loop_Wait_Ticks = t->Loop_Settle_Ticks = t->Loop_Ready_Ticks = 0U;
  t->Loop_Constant_Time = 0.0f;
  t->Run_Loop_Start = t->Run_Loop_End = t->Run_Target = 0.0f;
  t->Run_Track_Guard = 0.0f;
  t->Run_Settle_Tol = t->Run_Settle_Speed = t->Run_Settle_Time = 0.0f;
  t->Run_Settle_Timeout = t->Run_Cruise_Tol = t->Run_Lead_Time =
      t->Run_Cruise_Timeout = 0.0f;
  t->Run_Loop_Passes = 0U;
  t->Sat_Count = 0U;
  t->Block_Reason = 0U;
  t->Fault_Reason = 0U;
  t->Last_Fault_Reason = 0U;
  t->Last_Fault_Angle = 0.0f;
  t->Last_Fault_Speed = 0.0f;
  t->Command_Out = 0.0f;
  t->Send_Status = 0;
  t->Disable_Status = 0;
  Chirp_Stop(&t->Chirp);
  return 0;
}

int Motor_Test_Sweep_Init(Motor_Test_StructTypeDef *t, joint_t *joint,
                          float dt) {
  if (Motor_Test_Init(t, joint, dt) != 0)
    return -1;
  t->Test = MOTOR_TEST_TYPE_SWEEP;
  return 0;
}

int Motor_Test_Ramp_Init(Motor_Test_StructTypeDef *t, joint_t *joint,
                         float dt) {
  if (Motor_Test_Init(t, joint, dt) != 0)
    return -1;
  t->Test = MOTOR_TEST_TYPE_RAMP;
  return 0;
}

int Motor_Test_Sine_Init(Motor_Test_StructTypeDef *t, joint_t *joint,
                         float dt) {
  if (Motor_Test_Init(t, joint, dt) != 0)
    return -1;
  t->Test = MOTOR_TEST_TYPE_SINE;
  return 0;
}

int Motor_Test_Loop_Init(Motor_Test_StructTypeDef *t, joint_t *joint,
                         float dt) {
  if (Motor_Test_Init(t, joint, dt) != 0)
    return -1;
  t->Test = MOTOR_TEST_TYPE_LOOP;
  return 0;
}

void Motor_Test_Disable_Others(const motor_device_t *keep) {
  for (uint16_t i = 0; i < g_motor_device_count; i++) {
    motor_device_t *dev = &g_motor_devices[i];
    if (dev != keep && dev->enabled != 0U)
      motor_disable(dev);
  }
}

/*===|==================== 公共生命周期与控制输出 ====================|===*/

/* 只处理使能、请求和故障；返回 1 表示本拍允许推进模式状态机。 */
static uint8_t Motor_Test_Update_State(Motor_Test_StructTypeDef *t, float angle,
                                       uint8_t req, uint8_t run,
                                       uint8_t start) {
  joint_t *j = t->Joint;
  if (start != 0U) {
    t->Angle_Set = angle;
    t->Trajectory_Ready = 0U;
    t->Trajectory_Error = 0U;
    if (run != 0U && t->Target_From_Enable != 0U)
      t->Target = Motor_Test_Clamp(t, angle);
    j->position_pid.I_Output = 0;
    j->speed_pid.I_Output = 0;
  }

  uint32_t reason = 0U;
  if (!isfinite(angle))
    reason |= MOTOR_TEST_REASON_INVALID_ANGLE;
  if (!isfinite(t->Speed))
    reason |= MOTOR_TEST_REASON_INVALID_SPEED;
  if (angle < t->Limit_Min || angle > t->Limit_Max)
    reason |= MOTOR_TEST_REASON_ANGLE_LIMIT;
  uint8_t advance = 0U;
  if (run != 0U && reason != 0U) {
    if (t->Phase != MOTOR_TEST_FAULT || (t->Fault_Reason & reason) != reason)
      Motor_Test_Latch_Fault(t, reason, angle);
  } else if (t->Phase == MOTOR_TEST_FAULT) {
    /* 应用层姿态保护可直接置 FAULT，补记其来源而不重复增加 Abort。 */
    if (t->Fault_Reason == 0U)
      Motor_Test_Latch_Fault(t, MOTOR_TEST_REASON_EXTERNAL_FAULT, angle);
    /* 退档、反馈安全且软件失能成功才解锁，失能失败不能靠退档恢复前馈。
       不调用 motor_enable，必须显式重新使能。 */
    if (req == 0U && reason == 0U && j->dev->enabled == 0U) {
      t->Phase = MOTOR_TEST_HOLD;
      t->Fault_Reason = 0U;
      t->Angle_Set = angle;
      t->Trajectory_Ready = 0U;
      t->Trajectory_Error = 0U;
    }
  } else if (start != 0U || req == 0U) {
    /* 没在控制、刚开始控制、或没请求测试：位置保持，到位计时重来 */
    Chirp_Stop(&t->Chirp);
    t->Phase = MOTOR_TEST_HOLD;
    t->Settle_Cnt = 0U;
    t->Settle_Sum = 0.0f;
  } else {
    advance = 1U;
  }
  t->Run_Last = run;
  t->Req_Last = req;
  if (t->Phase != MOTOR_TEST_SINE)
    t->Sine_Running = 0U;
  return advance;
}

static void
Motor_Test_Control_And_Send(Motor_Test_StructTypeDef *t, float angle,
                            uint8_t run,
                            const Motor_Test_Command_TypeDef *command) {
  joint_t *j = t->Joint;
  motor_device_t *dev = j->dev;
  if (t->Phase == MOTOR_TEST_FAULT) {
    /* 外部误使能或上次失能失败时也不能恢复出力。 */
    Motor_Test_Fault_Stop(t);
    run = 0U;
  }
  /* 位置环始终刷新历史；正弦只给角度，往返使用位置环 + 轨迹速度前馈。 */
  if (isfinite(angle) && isfinite(t->Speed) && isfinite(t->Angle_Set)) {
    PID_Position_Calculate(&j->position_pid, t->Angle_Set, angle);
    float speed_set = command->Override_Speed
                          ? command->Speed_Set
                          : j->position_pid.Output + command->Velocity_FF;
    if (run && (!isfinite(j->position_pid.Output) || !isfinite(speed_set)))
      Motor_Test_Latch_Fault(t, MOTOR_TEST_REASON_INVALID_CONTROL, angle);
    joint_calc_speed(j, speed_set, t->Speed,
                     run != 0U && t->Phase != MOTOR_TEST_FAULT);
  } else {
    if (run && !isfinite(t->Angle_Set))
      Motor_Test_Latch_Fault(t, MOTOR_TEST_REASON_INVALID_REFERENCE, angle);
    joint_reset(j);
  }

  if (run && t->Phase != MOTOR_TEST_FAULT &&
      (!isfinite(j->speed_pid.Output) || !isfinite(j->output) ||
       !isfinite(t->Feedforward) || !isfinite(t->Chirp_Out)))
    Motor_Test_Latch_Fault(t, MOTOR_TEST_REASON_INVALID_CONTROL, angle);

  t->Ctrl_Out = 0.0f;
  /* 普通撤许可时仍可保留前馈；FAULT 无条件撤掉，包括失能接口失败时。 */
  float ff = 0.0f;
  if (t->Phase != MOTOR_TEST_FAULT && dev->enabled != 0U &&
      isfinite(t->Feedforward))
    ff = t->Feedforward;
  if (run != 0U && t->Phase != MOTOR_TEST_FAULT) {
    t->Ctrl_Out = j->output + command->Torque_Bias;
  } else {
    joint_reset(j);
  }

  /*===| 发送：失能时驱动自己改发 0 力矩帧，照常调用以保持有反馈 |===*/
  t->Command_Out = t->Ctrl_Out + t->Chirp_Out + ff;
  if (!isfinite(t->Command_Out)) {
    Motor_Test_Latch_Fault(t, MOTOR_TEST_REASON_INVALID_CONTROL, angle);
    joint_reset(j);
    t->Ctrl_Out = 0.0f;
    t->Command_Out = 0.0f;
  }
  /* 提交时刻只用于观测；不等价于软件队列出队或 CAN 实际发送时刻。 */
  uint32_t submit_cycle = DWT->CYCCNT;
  t->Log_Submit_Time = t->Log_Control_Time +
                       (float)(uint32_t)(submit_cycle - t->Log_Last_Cycle) /
                           (float)SystemCoreClock;
  t->Send_Status = motor_set_value(dev, t->Command_Out);
  t->Total_Out = dev->output;

  t->Block_Reason = t->Fault_Reason;
  if (!dev->enabled)
    t->Block_Reason |= MOTOR_TEST_REASON_DEVICE_DISABLED;
  if (!t->Control_Enabled)
    t->Block_Reason |= MOTOR_TEST_REASON_CONTROL_DISABLED;
  if (t->Phase == MOTOR_TEST_FAULT)
    t->Block_Reason |= MOTOR_TEST_REASON_FAULT_LATCHED;
  if (t->Phase == MOTOR_TEST_FAULT && t->Disable_Status != 0)
    t->Block_Reason |= MOTOR_TEST_REASON_DISABLE_FAILED;
  if (t->Send_Status != 0)
    t->Block_Reason |= MOTOR_TEST_REASON_SEND_FAILED;
  if (dev->enabled && t->Send_Status == 0 && t->Command_Out != 0.0f &&
      t->Total_Out == 0.0f)
    t->Block_Reason |= MOTOR_TEST_REASON_DRIVER_ZERO;
  if (j->speed_pid.Output_Max == 0.0f)
    t->Block_Reason |= MOTOR_TEST_REASON_ZERO_PID_LIMIT;

  /*===| USB 记录 |===*/
  float first_ch =
      t->Test == MOTOR_TEST_TYPE_SINE ? t->Angle_Set : t->Chirp_Out;
  t->Log_Saturation = 0U;
  float limit = fabsf(j->speed_pid.Output_Max);
  if (limit > 0.0f && fabsf(j->speed_pid.Output) >= .999f * limit)
    t->Log_Saturation |= 1U;
  if (limit > 0.0f && fabsf(j->output) >= .999f * limit)
    t->Log_Saturation |= 2U;
  if (fabsf(t->Command_Out - t->Total_Out) > 1.0e-4f)
    t->Log_Saturation |= 4U;
  if (j->speed_pid.I_Output_Max > 0.0f &&
      fabsf(j->speed_pid.I_Output) >= .999f * j->speed_pid.I_Output_Max)
    t->Log_Saturation |= 8U;
  if (j->position_pid.Output_Max > 0.0f &&
      fabsf(j->position_pid.Output) >= .999f * j->position_pid.Output_Max)
    t->Log_Saturation |= 16U;
  float ch[MOTOR_TEST_CH] = {
    first_ch,
    t->Ctrl_Out,
    t->Total_Out,
    t->Speed,
    angle,
    t->V_Ref,
    (float)(t->Frame & 0xFFFFFFU)
#if MOTOR_TEST_LOG_VERSION == 2U
        ,
    2.0f,
    (float)t->Test,
    (float)t->Phase,
    (float)t->Ramp_Step,
    (float)t->Ramp_Index,
    t->Log_Control_Time,
    t->Log_Submit_Time,
    t->Log_Feedback_Time,
    (float)(t->Log_Feedback_Count & 0xFFFFFFU),
    t->Log_Feedback_Torque,
    t->Angle_Set,
    command->Velocity_FF,
    t->Trajectory_Ready && t->Test != MOTOR_TEST_TYPE_SINE ? t->Trajectory.a_ref
                                                           : 0.0f,
    j->speed_pid.I_Output,
    (float)t->Log_Saturation,
    (float)t->Block_Reason,
    j->speed_pid.Kp,
    j->speed_pid.Ki,
    j->position_pid.Kp,
    j->speed_pid.Output_Max,
    j->speed_pid.I_Output_Max,
    (float)(t->Drop & 0xFFFFFFU),
    t->Log_Feedback_Angle
#endif
  };
  Motor_Test_Send(t, ch);
  t->Frame++;
}

/*===|==================== 每拍调度 ====================|===*/

void Motor_Test_Step(Motor_Test_StructTypeDef *t, uint8_t req) {
  if (t == NULL || t->Joint == NULL || t->Joint->dev == NULL)
    return;

  joint_t *j = t->Joint;
  motor_device_t *dev = j->dev;
  /* 同包 q/v/torque/序号/RX 周期一致快照；临界区内不计算控制或发送 USB。 */
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  uint32_t control_cycle = DWT->CYCCNT;
  float angle =
      j->position_fb != NULL ? *j->position_fb : dev->data.Total_Angle_Rad;
  t->Speed = dev->data.Velocity_RadS;
  t->Log_Feedback_Torque = dev->data.Torque;
  t->Log_Feedback_Angle = dev->data.Total_Angle_Rad;
  t->Log_Feedback_Count = dev->feedback_count;
  uint32_t feedback_cycle = dev->feedback_cycle;
  if (primask == 0U)
    __enable_irq();
  if (t->Log_Clock_Started)
    t->Log_Time_Cycles += (uint32_t)(control_cycle - t->Log_Last_Cycle);
  t->Log_Last_Cycle = control_cycle;
  t->Log_Clock_Started = 1U;
  t->Log_Control_Time =
      (float)((double)t->Log_Time_Cycles / (double)SystemCoreClock);
  t->Log_Feedback_Time =
      t->Log_Control_Time - (float)(uint32_t)(control_cycle - feedback_cycle) /
                                (float)SystemCoreClock;
  uint8_t run = dev->enabled != 0U && t->Control_Enabled != 0U;
  uint8_t start = run == 0U || t->Run_Last == 0U;
  /* 准入判断用的速度滤波：每拍更新，未使能/刚开始时直接跟随原始值。
     非有限反馈不推进滤波器（会由 INVALID_SPEED 走 FAULT）。 */
  if (isfinite(t->Speed)) {
    if (start || !isfinite(t->Speed_Filt))
      t->Speed_Filt = t->Speed;
    else
      t->Speed_Filt += (t->Dt / (MOTOR_TEST_LOOP_SPEED_FILTER_S + t->Dt)) *
                       (t->Speed - t->Speed_Filt);
  }
  uint8_t advance = Motor_Test_Update_State(t, angle, req, run, start);

  Motor_Test_Command_TypeDef command = {0};
  t->V_Ref = 0.0f;
  t->Chirp_Out = 0.0f;
  if (t->Phase != MOTOR_TEST_FAULT) {
    switch (t->Test) {
    case MOTOR_TEST_TYPE_SWEEP:
      Motor_Test_Sweep_Execute(t, angle, advance, !start, &command);
      break;
    case MOTOR_TEST_TYPE_RAMP:
      Motor_Test_Ramp_Execute(t, angle, advance, !start, &command);
      break;
    case MOTOR_TEST_TYPE_SINE:
      Motor_Test_Sine_Execute(t, angle, advance, !start, &command);
      break;
    case MOTOR_TEST_TYPE_LOOP:
      Motor_Test_Loop_Execute(t, angle, advance, !start, &command);
      break;
    default:
      Motor_Test_Latch_Fault(t, MOTOR_TEST_REASON_INVALID_MODE, angle);
      break;
    }
  }
  if (t->Trajectory_Error != 0U && t->Phase != MOTOR_TEST_FAULT)
    Motor_Test_Latch_Fault(t, MOTOR_TEST_REASON_TRAJECTORY, angle);
  if (t->Phase != MOTOR_TEST_SINE)
    t->Sine_Running = 0U;
  Motor_Test_Control_And_Send(t, angle, run, &command);
}

/*===|==================== 夹具 ====================|===*/
/* 说明见 chirp_pid_test.h。夹具只做检查、就位判定和请求门控；
   目标角写回应用给的 Target_Out，再由应用自己的 joint_calc 处理。 */

void Motor_Test_External_Fault(Motor_Test_StructTypeDef *t, uint32_t reason) {
  if (t == NULL)
    return;
  float angle = t->Angle_Set;
  if (t->Joint != NULL && t->Joint->dev != NULL)
    angle = t->Joint->dev->data.Total_Angle_Rad;
  /* 和内部保护同一个锁存入口：已经 FAULT 时不会再累加 Abort。 */
  Motor_Test_Latch_Fault(t, reason, angle);
}

/* 默认准备检查：应用没有覆盖时不请求测试。 */
#if defined(__GNUC__)
__attribute__((weak)) uint8_t Motor_Test_Prepare(void) { return 0U; }
#else
uint8_t Motor_Test_Prepare(void) { return 0U; }
#endif

int Motor_Test_Rig_Init(Motor_Test_Rig_TypeDef *r,
                        Motor_Test_StructTypeDef *test,
                        const Motor_Test_Slot_TypeDef *slots, uint8_t count,
                        float dt) {
  if (r == NULL || test == NULL || slots == NULL || count == 0U ||
      count > MOTOR_TEST_RIG_SLOT_MAX || !(dt > 0.0f) || !isfinite(dt))
    return -1;
  uint8_t dut = 0U;
  for (uint8_t i = 0U; i < count; i++) {
    if (slots[i].Role == MOTOR_TEST_SLOT_DUT) {
      if (slots[i].Joint == NULL || slots[i].Joint != test->Joint)
        return -1;
      dut++;
    }
  }
  if (dut != 1U)
    return -1; /* 必须且只能有一个被测关节 */
  memset(r, 0, sizeof(*r));
  r->Test = test;
  r->Slots = slots;
  r->Slot_Count = count;
  r->Dt = dt;
  r->Last_Block_Slot = MOTOR_TEST_RIG_SLOT_NONE;
  r->Prepare_Timeout = 30.0f;
  /* 配置字段（Move_Speed/Pos_Tol/Speed_Tol/Settle_Time/...）由应用在
     Init 之后填，和 Motor_Test_Init 的习惯一致。 */
  return 0;
}

static uint16_t Motor_Test_Rig_Cycles(float seconds, float dt) {
  float cycles = seconds / dt;
  if (!isfinite(cycles) || !(cycles > 0.0f))
    return 0U;
  if (cycles > (float)UINT16_MAX)
    return (uint16_t)UINT16_MAX;
  return (uint16_t)(cycles + 0.5f);
}

/* 逐槽健康检查：反馈新鲜度、使能、角度/速度有限，加应用给的额外检查。
   返回原因位，同时更新槽位状态。 */
static uint32_t Motor_Test_Rig_Slot_Health(Motor_Test_Rig_TypeDef *r,
                                           uint8_t i) {
  const Motor_Test_Slot_TypeDef *s = &r->Slots[i];
  Motor_Test_Slot_State_TypeDef *st = &r->Slot[i];
  motor_device_t *dev = s->Joint->dev;
  uint32_t count = dev->feedback_count;
  if (count != st->Feedback_Count) {
    st->Feedback_Count = count;
    st->Feedback_Age = 0U;
  } else if (st->Feedback_Age < UINT32_MAX) {
    st->Feedback_Age++;
  }
  uint32_t reason = 0U;
  if (count == 0U)
    reason |= MOTOR_TEST_SLOT_NO_FEEDBACK;
  else if (st->Feedback_Age > (uint32_t)r->Stale_Cycles)
    reason |= MOTOR_TEST_SLOT_STALE_FEEDBACK;
  if (dev->enabled == 0U)
    reason |= MOTOR_TEST_SLOT_DEVICE_DISABLED;
  if (!isfinite(dev->data.Total_Angle_Rad))
    reason |= MOTOR_TEST_SLOT_INVALID_ANGLE;
  if (!isfinite(dev->data.Velocity_RadS))
    reason |= MOTOR_TEST_SLOT_INVALID_SPEED;
  st->Extra_Reason = 0U;
  if (s->Extra_Check != NULL) {
    st->Extra_Reason = s->Extra_Check(dev);
    if (st->Extra_Reason != 0U)
      reason |= MOTOR_TEST_SLOT_EXTRA;
  }
  st->Healthy = reason == 0U;
  return reason;
}

uint8_t Motor_Test_Rig_Step(Motor_Test_Rig_TypeDef *r, uint8_t enabled,
                            uint8_t requested) {
  if (r == NULL || r->Test == NULL || r->Slots == NULL || r->Slot_Count == 0U)
    return 0U;

  r->Required_Settle = Motor_Test_Rig_Cycles(r->Settle_Time, r->Dt);
  r->Debounce_Cycles = Motor_Test_Rig_Cycles(r->Debounce_Time, r->Dt);
  r->Stale_Cycles = Motor_Test_Rig_Cycles(r->Stale_Time, r->Dt);

  r->Enabled = enabled != 0U ? 1U : 0U;
  r->Requested = (r->Enabled && requested != 0U) ? 1U : 0U;
  uint8_t healthy = r->Enabled;
  uint32_t health_mask = 0U, position_mask = 0U, speed_mask = 0U;
  uint32_t moving_mask = 0U, transient_mask = 0U;

  for (uint8_t i = 0U; i < r->Slot_Count; i++) {
    const Motor_Test_Slot_TypeDef *s = &r->Slots[i];
    Motor_Test_Slot_State_TypeDef *st = &r->Slot[i];
    uint32_t bit = 1UL << i;
    if (s->Joint == NULL || s->Joint->dev == NULL) {
      st->Healthy = 0U;
      st->At_Pose = 0U;
      st->Reason = MOTOR_TEST_SLOT_NO_FEEDBACK;
      if (s->Check != 0U) {
        healthy = 0U;
        health_mask |= bit;
      }
      continue;
    }

    motor_device_t *dev = s->Joint->dev;
    float angle = dev->data.Total_Angle_Rad;
    float speed = dev->data.Velocity_RadS;
    uint32_t reason = Motor_Test_Rig_Slot_Health(r, i);

    /* 使能那一拍、或健康恢复的那一拍锁存一次保持位置（Goal 为 NAN 时用它）。
       反馈不是有限值时保留上一次的目标，不把 0 写进位置环。 */
    if (!r->Enabled || st->Captured == 0U) {
      if (isfinite(angle))
        st->Hold = angle;
      st->Captured = (r->Enabled && st->Healthy != 0U) ? 1U : 0U;
    }

    uint8_t is_dut = s->Role == MOTOR_TEST_SLOT_DUT ? 1U : 0U;
    float pos_tol = s->Pos_Tol > 0.0f ? s->Pos_Tol : r->Pos_Tol;
    float spd_tol = s->Speed_Tol > 0.0f ? s->Speed_Tol : r->Speed_Tol;
    if (is_dut == 0U) {
      /* 保持关节：朝 Goal 斜坡走，并把目标交给应用。 */
      if (r->Enabled && st->Healthy != 0U && isfinite(s->Goal))
        Acc_Slow(s->Goal, &st->Hold, r->Move_Speed, r->Dt);
      if (s->Target_Out != NULL)
        *s->Target_Out = st->Hold;
    }

    /* DUT 的准备目标由测试实例产生；不再拿使能时的旧位置卡住就绪。 */
    if (is_dut != 0U && r->Test->Phase == MOTOR_TEST_HOLD &&
        r->Request_Started == 0U)
      st->Hold = Motor_Test_Clamp(r->Test, r->Test->Target);

    uint8_t gate = s->Check != 0U ? 1U : 0U;
    uint8_t moving =
        ((is_dut == 0U && isfinite(s->Goal) && st->Hold != s->Goal) ||
         (is_dut != 0U && r->Test->Phase == MOTOR_TEST_HOLD &&
          r->Request_Started == 0U && r->Test->Angle_Set != st->Hold))
            ? 1U
            : 0U;
    /* 被测关节只在准备阶段（HOLD 且尚未放行）做就位判定：一旦开跑，
       它本来就要离开保持点，再判就位等于每轮必判失败。 */
    uint8_t pose_check = (is_dut == 0U || (r->Test->Phase == MOTOR_TEST_HOLD &&
                                           r->Request_Started == 0U))
                             ? 1U
                             : 0U;
    uint8_t position_bad =
        (pose_check != 0U &&
         (!isfinite(angle) || fabsf(st->Hold - angle) > pos_tol))
            ? 1U
            : 0U;
    uint8_t speed_bad =
        (pose_check != 0U && (!isfinite(speed) || fabsf(speed) > spd_tol)) ? 1U
                                                                           : 0U;
    if (moving)
      reason |= MOTOR_TEST_SLOT_TARGET_MOVING;
    if (position_bad)
      reason |= MOTOR_TEST_SLOT_POSITION_ERROR;
    if (speed_bad)
      reason |= MOTOR_TEST_SLOT_SPEED_TOO_HIGH;
    if (gate != 0U && (position_bad || speed_bad))
      transient_mask |= bit;

    if (position_bad != 0U) {
      if (st->Position_Violation < r->Debounce_Cycles)
        st->Position_Violation++;
    } else {
      st->Position_Violation = 0U;
    }
    if (speed_bad != 0U) {
      if (st->Speed_Violation < r->Debounce_Cycles)
        st->Speed_Violation++;
    } else {
      st->Speed_Violation = 0U;
    }
    uint8_t position_blocked =
        (position_bad && st->Position_Violation >= r->Debounce_Cycles) ? 1U
                                                                       : 0U;
    uint8_t speed_blocked =
        (speed_bad && st->Speed_Violation >= r->Debounce_Cycles) ? 1U : 0U;
    if (gate != 0U && position_blocked)
      position_mask |= bit;
    if (gate != 0U && speed_blocked)
      speed_mask |= bit;
    if (gate != 0U && moving)
      moving_mask |= bit;

    st->At_Pose = (st->Healthy != 0U && moving == 0U && position_bad == 0U &&
                   speed_bad == 0U)
                      ? 1U
                      : 0U;
    /* 原因位在本拍算完整后一次写入，避免读到组合过程的中间值。 */
    st->Reason = reason;
    if (gate == 0U)
      continue; /* 只保持不报错：不参与健康/就位阻塞判定 */

    if (st->Healthy == 0U) {
      healthy = 0U;
      health_mask |= bit;
    }
    if ((health_mask | position_mask | speed_mask | moving_mask) & bit)
      st->Blocked_Cycles++;
  }

  uint32_t block_mask = health_mask | position_mask | speed_mask | moving_mask;
  r->Healthy = healthy;
  r->Health_Mask = health_mask;
  r->Position_Mask = position_mask;
  r->Speed_Mask = speed_mask;
  r->Transient_Mask = transient_mask;
  r->Moving_Mask = moving_mask;
  r->Block_Mask = block_mask;

  uint8_t at_pose =
      (r->Enabled && block_mask == 0U && transient_mask == 0U) ? 1U : 0U;
  r->At_Pose = at_pose;
  if (at_pose == 0U) {
    r->Blocked_Cycles++;
    if (r->Settled != 0U)
      r->Settle_Reset_Count++;
    /* 停机/FAULT 后保留触发前的阻塞来源：FAULT 主动失能 DUT 不能把外部
       故障槽位覆盖成 DUT。当前状态仍由 Block_Mask/Slot[].Reason 实时呈现。 */
    if (r->Enabled && r->Test->Phase != MOTOR_TEST_FAULT && block_mask != 0U) {
      r->Last_Block_Mask = block_mask;
      r->Last_Block_Slot = MOTOR_TEST_RIG_SLOT_NONE;
      for (uint8_t i = 0U; i < r->Slot_Count; i++) {
        if (block_mask & (1UL << i)) {
          r->Last_Block_Slot = i;
          break;
        }
      }
    }
    r->Settled = 0U;
  } else if (r->Settled < r->Required_Settle) {
    r->Settled++;
  }
  r->Ready = r->Settled >= r->Required_Settle ? 1U : 0U;

  /* 请求一旦通过就绪门控就保持到退档：DONE 之后姿态波动不能自动再来一轮。 */
  if (r->Requested == 0U) {
    r->Aborted = 0U;
    r->Request_Started = 0U;
  } else if (r->Ready != 0U) {
    r->Request_Started = 1U;
  }
  r->Test_Req = (r->Requested && r->Request_Started) ? 1U : 0U;

  /* 外部条件不合格：把被测关节钉进 FAULT，等退档后再开始。 */
  Motor_Test_Phase_EnumTypeDef phase = r->Test->Phase;
  if (r->Requested != 0U && block_mask != 0U &&
      (phase == MOTOR_TEST_RAMP || phase == MOTOR_TEST_SWEEP ||
       phase == MOTOR_TEST_SINE || phase == MOTOR_TEST_LOOP)) {
    r->Aborted = 1U;
    Motor_Test_External_Fault(r->Test, MOTOR_TEST_REASON_EXTERNAL_FAULT);
  }
  if (r->Requested && !r->Request_Started && !r->Ready &&
      r->Test->Phase == MOTOR_TEST_HOLD) {
    r->Prepare_Ticks++;
    if (isfinite(r->Prepare_Timeout) && r->Prepare_Timeout > 0.0f &&
        (float)r->Prepare_Ticks * r->Dt >= r->Prepare_Timeout) {
      r->Aborted = 1U;
      Motor_Test_External_Fault(r->Test, MOTOR_TEST_REASON_PREPARE_TIMEOUT);
      /* 保持请求直到退档，避免同拍 Step(req=0) 把刚产生的 FAULT 清掉。 */
      r->Request_Started = 1U;
      r->Test_Req = 1U;
    }
  } else {
    r->Prepare_Ticks = 0U;
  }
  r->Test->Control_Enabled = healthy;
  return r->Test_Req;
}
