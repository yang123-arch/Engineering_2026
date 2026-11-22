//=====================================================================================
//                  chirp_pid_test[关节测试：扫频 / 匀速往返 / 正弦跟踪 /
//                  闭环扫频]
//
//      对一个关节（joint_t：电机 + 位置环 + 速度环）做四种测试，数据经 USB 发给
//      电脑离线处理（单关节调参流程见 plan/test.md）：
//        MOTOR_TEST_TYPE_SWEEP  扫频：辨识对象、算速度环参数
//                               （scripts/speed_loop_id.py）
//        MOTOR_TEST_TYPE_RAMP   匀速往返：辨识摩擦、重力曲线、惯量
//                               （scripts/friction_id.py）
//        MOTOR_TEST_TYPE_SINE   正弦位置跟踪：比较目标和实际角度
//        MOTOR_TEST_TYPE_LOOP
//        闭环扫频：当前参数照常控制，匀速段的力矩上叠加扫频，
//                               实测开环
//                               L、Ms、Mt、裕度（scripts/loop_eval.py）
//
//      每拍调一次 Motor_Test_Step(t, req)，类型由 t->Test 选：
//        req = 0：位置保持。目标从使能时的位置按斜坡走到 Target
//        req = 1，SWEEP：先位置保持；到位并静止 Settle_Time 后换成弱位置环
//                 （带宽 Sweep_Pos_BW，目标是扫频起始角），加上到位期间测到的
//                 保持力矩，叠加扫频。扫完、或离起始角超过 Guard，回到位置保持
//        req = 1，RAMP：按 Ramp_Speeds[] 逐个速度，在安全区间里来回匀速走
//                 Ramp_Passes 趟（每趟最长
//                 Ramp_Pass_Time，含加减速，低速时缩短行程，
//                 以区间中点为中心），两端各停 Ramp_Dwell。走完回到 Target 保持
//        req = 1，SINE：先移到 Target-Sine_Amp 并停稳，再运行指定周期数的
//                 q_ref = Target-Sine_Amp*cos(2π*Sine_Freq*t)，结束后回 Target
//                 仅更新角度目标；解析速度用于记录，不叠加轨迹速度前馈
//        req = 1，LOOP：由 Trajectory_occurs 以 Loop_Speed 在安全区间里来回走
//                 Loop_Passes 趟（速度/加速度受 Trajectory_*_Max
//                 限制），端点实际停稳、
//                 实际巡航连续合格后才在最终力矩处开始叠加 Chirp。
//                 F0~F1、Amp 沿用公共配置，时长扣除准入预算和尾段，不足则拒绝。
//                 显式模式固定
//                 Start→End，自动模式按时长分配行程；本轮参数锁存。 跟踪误差超
//                 Loop_Track_Guard 或准备/巡航超时进 FAULT
//        测试结束后都停在 DONE（位置保持）；再测一次要先把 req 拉回 0
//      所有绝对角度（Target、Safe/Limit、Loop_Start/End 和夹具 Goal）必须
//      与关节位置反馈使用同一坐标。旧零点标定值由应用减 Zero_Offset_Rad，
//      幅值/行程/容差等角度差不偏移；捕获的反馈已经偏移，不能再减一次。
//      安全：目标端点截在 [Safe_Min, Safe_Max]；初始在区外、Limit
//      内时平滑移入。 实际越过 Limit 立刻进 FAULT，撤
//      PID/注入/前馈、清积分，并调用 motor_disable。 req 回
//      0、反馈安全且软件失能后才解锁；需显式重新使能后再请求测试。 单独
//      Control_Enabled=0（非 FAULT）仍可保留前馈，不等于失能。
//      失能不保证安全托举；重力负载须有外部支撑/抱闸，需设备级风险验证。
//
//      每拍经 USB 按 JustFloat 发 7 个小端 float（SI，旧数据需在脚本指定
//      --input-units legacy） + 帧尾 00 00 80 7F：
//        注入信号[N·m]、控制器输出[N·m]、实际下发总力矩[N·m]、速度反馈[rad/s]、
//        角度反馈[rad]、匀速段参考速度[rad/s]（加减速、停留时为 0）、
//        帧序号（每拍加 1，× Dt 即时间）
//      LOOP 模式通道含义同上：第 1 通道是注入扫频，第 6 通道是匀速段速度。
//      SINE 模式仍发相同的 7 通道和帧尾：第 1 通道改为目标角度[rad]，
//      第 5 通道仍为实际角度[rad]，第 6 通道为正弦解析速度[rad/s]（准备时为
//      0）。 通道定义由 Test 决定，包括 HOLD/DONE/FAULT 阶段；SINE
//      数据不用于辨识脚本。
//
//      v2 在上述七列后追加（总共 30 列，SI）：
//        version=2、Test、Phase、Ramp_Step、Ramp_Index、t_control、t_submit、t_feedback、
//        feedback_seq、tau_fb、q_ref、实际注入的轨迹 v_ref、轨迹
//        a_ref、I_Output、
//        saturation、Block_Reason、Kp、Ki、Kpp、速度输出上限、积分上限、USB
//        Drop、 同包软件零点后的总角度 q_feedback。时间单位 s；t_submit
//        是交驱动时刻，非 CAN TX 完成。
//      前七列保持原顺序；反馈 q/v/torque/RX 周期在同一短临界区快照。
//      控制角可有应用换算；q_feedback 直接取同包 Total_Angle_Rad，离线核对坐标后使用。
//      Frame、feedback_seq、Drop 以低 24 位发送，回绕处离线断段；整数不会因
//      float 丢精度。 v2 每帧 124 字节，USB 双缓冲每块 2 帧；旧 7
//      列日志仍可由脚本读取。
//
//      用法（应用层任务里，周期必须等于 Dt）：
//        Motor_Test_Sweep_Init / Motor_Test_Ramp_Init / Motor_Test_Sine_Init /
//        Motor_Test_Loop_Init(&Motor_Test, &joint, 0.002f); //
//        四选一，绑定并选择模式 Motor_Test.Safe_Min = -1.22f;
//        Motor_Test.Safe_Max = 1.22f;  // 按关节填 Motor_Test.Limit_Min =
//        -1.31f; Motor_Test.Limit_Max = 1.31f; 每拍：Motor_Test.Feedforward =
//        重力补偿等前馈[N·m];
//              Motor_Test_Step(&Motor_Test, 请求);
//      USB 发送缓冲只有一份，同一时间只能有一个实例在跑。
//      Motor_Test_Disable_Others 用于"只让被测电机出力"的场合（如腿）；
//      机械臂别的关节要撑住姿态，不要调它
//=====================================================================================
#ifndef __CHIRP_PID_TEST_H__
#define __CHIRP_PID_TEST_H__

#include "chirp.h"
#include "joint_calc.h"
#include <stdint.h>

/* v2 默认 30 通道；需兼容旧上位机时编译期定义 MOTOR_TEST_LOG_VERSION=1。 */
#ifndef MOTOR_TEST_LOG_VERSION
#define MOTOR_TEST_LOG_VERSION 2U
#endif
#if MOTOR_TEST_LOG_VERSION == 2U
#define MOTOR_TEST_CH 30U
#elif MOTOR_TEST_LOG_VERSION == 1U
#define MOTOR_TEST_CH 7U
#else
#error "Unsupported MOTOR_TEST_LOG_VERSION"
#endif
#define MOTOR_TEST_FRAME_BYTES (MOTOR_TEST_CH * 4U + 4U) // 含 JustFloat 帧尾
/* 每块能放的帧数：USB_Send 长度是 uint8_t，一块不能超过 255 字节 */
#define MOTOR_TEST_BUF_FRAMES (255U / MOTOR_TEST_FRAME_BYTES)
#define MOTOR_TEST_RAMP_SPEED_MAX 10U // Ramp_Speeds[] 最多几档

/**
 * @brief 测试类型（req = 1 时做哪一种）
 */
typedef enum {
  MOTOR_TEST_TYPE_SWEEP = 0, // 扫频
  MOTOR_TEST_TYPE_RAMP,      // 匀速往返
  MOTOR_TEST_TYPE_SINE,      // 正弦位置跟踪
  MOTOR_TEST_TYPE_LOOP,      // 闭环扫频（匀速段叠加扫频）
} Motor_Test_Type_EnumTypeDef;

/**
 * @brief 测试阶段
 */
typedef enum {
  MOTOR_TEST_HOLD = 0, // 位置保持；SWEEP 请求时同时做到位判定
  MOTOR_TEST_SWEEP,    // 弱位置环 + 保持力矩 + 扫频
  MOTOR_TEST_RAMP,     // 匀速往返
  MOTOR_TEST_DONE,     // 测完或中止，位置保持，等 req 回 0
  MOTOR_TEST_FAULT, // 撤全部指令并失能；等 req 回 0 且反馈安全才解锁
  MOTOR_TEST_SINE, // 正弦位置跟踪（先到起点停稳）；追加以保留旧阶段数值
  MOTOR_TEST_LOOP, // 闭环扫频（往返中，匀速段叠加扫频）
} Motor_Test_Phase_EnumTypeDef;

/**
 * @brief 匀速往返的子阶段
 */
typedef enum {
  MOTOR_TEST_RAMP_MOVE = 0, // 以 Ramp_Speed 走到这一档的起点（不算数据）
  MOTOR_TEST_RAMP_DWELL,  // 端点停留
  MOTOR_TEST_RAMP_PASS,   // 匀速走一趟（记数据）
  MOTOR_TEST_RAMP_RETURN, // 全部测完，以 Ramp_Speed 回到 Target
} Motor_Test_Ramp_Step_EnumTypeDef;

/* Block_Reason/Fault_Reason 的位定义；0 表示未检测到输出阻塞原因。 */
typedef enum {
  MOTOR_TEST_REASON_DEVICE_DISABLED = 1UL << 0,
  MOTOR_TEST_REASON_CONTROL_DISABLED = 1UL << 1,
  MOTOR_TEST_REASON_INVALID_ANGLE = 1UL << 2,
  MOTOR_TEST_REASON_INVALID_SPEED = 1UL << 3,
  MOTOR_TEST_REASON_ANGLE_LIMIT = 1UL << 4,
  MOTOR_TEST_REASON_SINE_CONFIG = 1UL << 5,
  MOTOR_TEST_REASON_INVALID_REFERENCE = 1UL << 6,
  MOTOR_TEST_REASON_INVALID_CONTROL = 1UL << 7,
  MOTOR_TEST_REASON_DRIVER_ZERO = 1UL << 8,
  MOTOR_TEST_REASON_SEND_FAILED = 1UL << 9,
  MOTOR_TEST_REASON_INVALID_MODE = 1UL << 10,
  MOTOR_TEST_REASON_EXTERNAL_FAULT = 1UL << 11,
  MOTOR_TEST_REASON_FAULT_LATCHED = 1UL << 12,
  MOTOR_TEST_REASON_ZERO_PID_LIMIT = 1UL << 13,
  MOTOR_TEST_REASON_LOOP_CONFIG = 1UL << 14, // 闭环扫频参数不合法或匀速段太短
  MOTOR_TEST_REASON_TRACK_ERROR =
      1UL << 15, // 闭环扫频中跟踪误差超过 Loop_Track_Guard
  MOTOR_TEST_REASON_PREPARE_TIMEOUT = 1UL << 16, // 准备/端点实际停稳超时
  MOTOR_TEST_REASON_LOOP_CRUISE = 1UL
                                  << 17, // 未实际匀速或剩余时间不足，禁止注入
  MOTOR_TEST_REASON_DISABLE_FAILED =
      1UL << 18, // FAULT 失能请求失败（Block_Reason）
  MOTOR_TEST_REASON_TRAJECTORY = 1UL << 19, // Trajectory_occurs 参数/状态错误
} Motor_Test_Reason_EnumTypeDef;

/**
 * @brief 测试数据（调试器里看 / 改）
 */
typedef struct {
  /* ---- 通用参数 ---- */
  Motor_Test_Type_EnumTypeDef Test; // req = 1 时做哪种测试
  float Target; // 保持角[rad]（和位置环反馈同一量纲）
  uint8_t Target_From_Enable; // 1 = 使能时将 Target 设成裁剪后的当前位置；
                              // 0 = 保留配置目标，HOLD 时平滑移到该准备点
  float Ramp_Speed;           // 保持 / 移动时的目标斜坡速度[rad/s]
  uint8_t Control_Enabled; // PID/激励许可；非 FAULT 时 0 撤控制量、保留有限前馈
  float Safe_Min; // 目标端点下限[rad]；初始反馈在区外时允许平滑移入
  float Safe_Max;    // 目标角上限[rad]
  float Limit_Min;   // 实际角度低于它进 FAULT[rad]
  float Limit_Max;   // 实际角度高于它进 FAULT[rad]
  float Feedforward; // 前馈力矩[N·m]（如重力补偿），应用层每拍写，出力时加上

  /* ---- 到位判定（扫频/正弦共用）与扫频参数 ---- */
  float Settle_Tol; // 到位判定：离扫频 Target / 正弦起点不超过[rad]
  float Settle_Speed; // 到位判定：速度不超过[rad/s]
  float Settle_Time;  // 到位判定：连续满足的时长[s]
  float Guard;        // 扫频中离起始角超过[rad]就中止
  float Sweep_Pos_BW; // 扫频时弱位置环带宽[Hz]：拉住漂移，取 F0 的 1/5 左右
  float F0;       // 扫频起始频率[Hz]
  float F1;       // 扫频终止频率[Hz]
  float Duration; // 扫频时长[s]
  float Amp;      // 扫频幅值[N·m]
  Chirp_Type_EnumTypeDef Type;

  /* ---- 匀速往返参数：在开始测试那一拍生效 ---- */
  float Ramp_Speeds[MOTOR_TEST_RAMP_SPEED_MAX]; // 各档速度[rad/s]，从低到高
  uint8_t Ramp_Speed_Num;                       // 用前几档
  uint8_t Ramp_Passes; // 每档走几趟（一趟 = 一个方向）
  float Ramp_Pass_Time; // 每趟最长时间[s]，行程按速度和加减速时间计算
  float Ramp_Dwell; // 端点停留[s]
  float Ramp_Travel; // 0=原按时间分配；>0=固定单程[rad]，用于 A2，可无巡航
  float Ramp_Stage_Timeout; // 每段移动/等待上限[s]；到时进
                            // FAULT，避免无限等待端点
  float Ramp_Accel; // 测试运动请求加速度[rad/s²]；由 Trajectory_occurs 限制
  float Trajectory_V_Max; // 轨迹规划器硬速度上限[rad/s]，应先取保守值
  float Trajectory_A_Max; // 轨迹规划器硬加速度上限[rad/s²]

  /* ---- 正弦参数：请求开始时锁存；修改后须退回 req=0 再开始 ---- */
  float Sine_Amp;       // 位置幅值[rad]，必须 >0；中心使用 Target
  float Sine_Freq;      // 频率[Hz]，必须 >0 且低于采样频率的一半
  uint16_t Sine_Cycles; // 正弦周期数，必须 >0；完成后回 Target 保持

  /* ---- 闭环扫频参数：在开始测试那一拍生效；扫频频段、幅值、类型沿用
     F0/F1/Amp/Type， 加速度、移动速度、端点停留沿用
     Ramp_Accel/Ramp_Speed/Ramp_Dwell ---- */
  float
      Loop_Speed; // 匀速段速度[rad/s]；扫频引起的速度波动要小于它，免得换向卡住
  uint8_t Loop_Passes; // 走几趟（一趟一个方向、一次扫频）
  float
      Loop_Track_Guard; // |目标 - 实际角度| 超过它进 FAULT[rad]，参数不稳时保护
  uint8_t Loop_Use_Explicit_Range; // 0=兼容自动行程，1=首趟严格 Start -> End
  float Loop_Start_Angle; // 首趟起点[rad]；显式模式也须留足跟踪/制动余量
  float Loop_End_Angle;  // 首趟终点[rad]
  float Loop_Settle_Tol; // 端点实际位置容差[rad]
  float Loop_Settle_Speed; // 端点实际速度容差[rad/s]，默认 0.05（容纳反馈量化）
  float Loop_Settle_Time;    // 连续停稳时间[s]
  float Loop_Settle_Timeout; // 准备/返回/端点最长等待[s]
  float Loop_Cruise_Tol; // 注入前滤波后速度(Speed_Filt)与轨迹速度允许差[rad/s]
  float Loop_Lead_Time; // 滤波后速度/跟踪误差连续合格时长[s]
  float Loop_Cruise_Timeout; // 匀速段内等候准入的总预算[s]，>=
                             // Lead_Time；扫频时长 = 匀速段 - 它 - 余量
  /* 开始测试那一拍把上面这些（连同
     F0/F1/Amp/Type、Ramp_Accel/Ramp_Dwell）抄到这里，
     之后整轮只用副本：换段时改配置不会和正在走的轨迹打架，F0 改了也不会让
     Chirp_Init 跳过 4 周期检查。读 Run_* 而不是原字段。 */
  float Run_Loop_Start;
  float Run_Loop_End;
  float Run_Target;
  float Run_Track_Guard;
  float Run_Settle_Tol, Run_Settle_Speed, Run_Settle_Time, Run_Settle_Timeout;
  float Run_Cruise_Tol, Run_Lead_Time, Run_Cruise_Timeout;
  uint8_t Run_Loop_Passes;
  uint32_t Loop_Wait_Ticks, Loop_Settle_Ticks, Loop_Ready_Ticks;
  float Loop_Constant_Time;
  float Run_Loop_Speed;            // 本轮锁存的匀速段速度[rad/s]
  float Run_Ramp_Speed;            // 本轮锁存的移动速度[rad/s]
  float Run_Ramp_Accel;            // 本轮锁存的加速度[rad/s²]
  float Run_Ramp_Dwell;            // 本轮锁存的端点停留[s]
  float Run_F0;                    // 本轮锁存的扫频起始频率[Hz]
  float Run_F1;                    // 本轮锁存的扫频终止频率[Hz]
  float Run_Amp;                   // 本轮锁存的扫频幅值[N·m]
  Chirp_Type_EnumTypeDef Run_Type; // 本轮锁存的扫频类型

  /* ---- 绑定（Motor_Test_Init 写入） ---- */
  joint_t *Joint; // 被测关节：电机设备 + 位置环 + 速度环（PID 参数由应用层填）
  float Dt;       // 调用周期[s]，必须等于任务实际周期

  /* ---- 状态 ---- */
  Motor_Test_Phase_EnumTypeDef Phase;
  float Hold_Torque; // 扫频：到位期间控制器输出的平均值[N·m]，扫频时当常值前馈
  float Sweep_Center; // 扫频：开始时的角度[rad]
  uint32_t Abort;     // 保护中止或正弦配置不合法的次数
  float Angle_Set;    // 本拍实际送入位置环的目标[rad]
  float Chirp_Out;    // 注入信号[N·m]
  float Ctrl_Out; // 控制器及保持前馈输出[N·m]，不含最终 Chirp_Out
  float Total_Out; // 实际下发总力矩[N·m]，含最终 Chirp_Out、驱动限幅和失能结果
  float Speed;     // 本拍 PID 用的速度反馈[rad/s]
  float
      Speed_Filt; // Speed
                  // 的一阶滑动平均[rad/s]，仅供闭环扫频匀速段准入判断，不进控制环
  float V_Ref;    // RAMP 的 Trajectory v_ref / SINE
                  // 解析速度（仅记录）[rad/s]，其余为 0
  uint32_t Frame; // 帧序号
  uint32_t Drop;  // USB 一直没空、缓冲满了丢掉的帧数
  /* v2 时间均相对本实例首次 Step；用 DWT 差分扩展，ISR 不调用全局时间函数。 */
  uint64_t Log_Time_Cycles;
  uint32_t Log_Last_Cycle;
  uint8_t Log_Clock_Started;
  float Log_Control_Time, Log_Submit_Time, Log_Feedback_Time;
  float Log_Feedback_Torque, Log_Feedback_Angle;
  uint32_t Log_Feedback_Count;
  uint32_t Log_Saturation; // bit0 PID，bit1 PID+摩擦，bit2 驱动，bit3
                           // 积分，bit4 位置输出

  uint8_t Run_Last;    // 上一拍设备是否使能
  uint8_t Req_Last;    // 上一拍的 req
  uint32_t Settle_Cnt; // 扫频/正弦：到位条件连续满足的拍数
  float Settle_Sum;    // 扫频：到位期间控制器输出的累加
  Motor_Test_Ramp_Step_EnumTypeDef Ramp_Step;
  uint8_t Ramp_Index;        // 当前第几档
  uint8_t Ramp_Pass;         // 这一档已走完几趟
  float Ramp_Goal;           // 当前要走到的角度[rad]
  uint32_t Ramp_Timer;       // 端点停留计数[拍]
  uint32_t Ramp_Stage_Ticks; // 阶段总计时，不被短暂离开停稳条件清零
  Trajectory_StructTypeDef Trajectory; // 所有点到点测试运动共用的规划器状态
  uint8_t Trajectory_Ready; // 当前参考轨迹已经从反馈位置初始化
  uint8_t Trajectory_Error; // 本拍 Trajectory_Step 失败
  float Sine_Center;        // 本轮锁存的正弦中心[rad]
  float Sine_Amp_Run;       // 本轮锁存的幅值[rad]
  float Sine_Omega;         // 本轮角频率[rad/s]
  float Sine_Duration;      // 本轮正弦总时长[s]，不含准备和返回
  uint32_t Sine_Ticks;      // 正弦阶段拍数，不含准备
  uint8_t Sine_Running; // 0=正在前往起点/等待停稳，1=正弦轨迹运行中
  float Loop_Half;            // 闭环扫频本轮半行程[rad]
  float Loop_Chirp_Time;      // 闭环扫频本轮每趟扫频时长[s]
  uint8_t Loop_Chirp_Started; // 本趟扫频是否已经开始过
  uint32_t Sat_Count; // 闭环扫频中速度环输出顶到 Output_Max 的拍数（应接近 0）
  uint32_t Block_Reason; // 本拍阻塞原因，按 Motor_Test_Reason_EnumTypeDef 解码
  uint32_t Fault_Reason; // 本轮 FAULT 原因；退档解除时清零
  uint32_t Last_Fault_Reason; // 最近故障原因；失能/退档不清，重新 Init 才清
  float Last_Fault_Angle; // 最近故障时的角度快照[rad]
  float Last_Fault_Speed; // 最近故障时的速度快照[rad/s]
  float Command_Out;      // 本拍交给驱动的总力矩指令[N·m]
  int Send_Status; // motor_set_value 返回值；0 不代表电机已执行
  Chirp_Struct_TypeDef Chirp;
  int Disable_Status; // 最近 FAULT 失能请求返回值；非 0 时仍撤指令并重试
} Motor_Test_StructTypeDef;

/* 默认实例：参数已填默认值；安全区间、Limit 默认不限，必须按关节填 */
extern Motor_Test_StructTypeDef Motor_Test;

/**
 * @brief 绑定被测关节、设调用周期，清状态（参数不动）
 * @param joint 被测关节；PID 参数、position_fb 由应用层先填好
 * @param dt    调用周期[s]
 * @return 0 成功，-1 参数不合法
 */
int Motor_Test_Init(Motor_Test_StructTypeDef *t, joint_t *joint, float dt);

/**
 * @brief 模式初始化：绑定关节、设置周期、选择模式并清运行状态；保留配置参数
 * @note  在控制启动前调用，切模式前先停止测试。初始化不发送电机指令。
 *        初始化后按关节填写 Target、Safe/Limit 和对应模式参数，再调用 Step。
 *        Motor_Test_Init 保留兼容旧入口，它保持 t->Test 不变。
 * @return 0 成功，-1 绑定参数不合法；模式参数在请求启动时检查
 */
int Motor_Test_Sweep_Init(Motor_Test_StructTypeDef *t, joint_t *joint,
                          float dt);
int Motor_Test_Ramp_Init(Motor_Test_StructTypeDef *t, joint_t *joint, float dt);
int Motor_Test_Sine_Init(Motor_Test_StructTypeDef *t, joint_t *joint, float dt);
int Motor_Test_Loop_Init(Motor_Test_StructTypeDef *t, joint_t *joint, float dt);

/**
 * @brief 跑一拍：阶段切换、PID、扫频 / 往返 / 正弦、下发力矩、USB 记录一帧
 * @param req 1 = 请求测试（类型由 t->Test 选），0 = 位置保持
 * @note  失能时照常调用：驱动会改发 0 力矩帧，被测电机因此一直有反馈
 */
void Motor_Test_Step(Motor_Test_StructTypeDef *t, uint8_t req);

/**
 * @brief 除 keep 以外，把设备表里还使能着的电机全部失能
 * @note  只测一个电机、别的都不需要出力时用（Robo_Restart 会把所有组都使能，
 *        每拍调一次）
 */
void Motor_Test_Disable_Others(const motor_device_t *keep);

/**
 * @brief 把被测关节直接钉进 FAULT（外部条件不合格，例如别的关节离线/失位）
 * @param reason 追加进 Fault_Reason 的原因位（按
 * Motor_Test_Reason_EnumTypeDef）
 * @note  和内部保护走同一个锁存函数：已经 FAULT 时不重复累加 Abort。
 *        同拍请求被测电机失能并撤全部指令，不失能其它保持关节。
 *        应用层不要再直接写 Phase。
 */
void Motor_Test_External_Fault(Motor_Test_StructTypeDef *t, uint32_t reason);

/*===|==================== 夹具：多关节准备与保持 ====================|===*/
/* 单关节测试时，除被测关节外其余关节要停在准备姿态；它们出问题必须让被测关节
   停下来，而且"全组就位并静止"之后才允许开始。夹具把这些关节描述成一张槽位表
   （由应用层填），本模块只做算法：
     - 逐槽检查反馈新鲜度、使能、角度/速度有限（默认四项），可再加 Extra_Check
     - 保持槽位的斜坡目标、就位/静止判定（带去抖）
     - 全组连续就位计数、请求锁存（就绪后保持到退档）、外部不合格时中止被测关节
   夹具不发送电机指令、不算重力、不调 joint_calc；每拍调用一次，周期等于 Dt。
   不同电机要额外检查的东西（如达妙状态码、抱闸、温度）放进槽位的 Extra_Check，
   不要让本模块去认电机型号。 */

#define MOTOR_TEST_RIG_SLOT_MAX 12U // 槽位表最多几个关节
#define MOTOR_TEST_RIG_SLOT_NONE 0xFFU

/* 槽位角色（策略由应用决定） */
typedef enum {
  MOTOR_TEST_SLOT_DUT =
      0, // 被测关节：目标由 Motor_Test 生成；健康必查，就位只在准备阶段查
  MOTOR_TEST_SLOT_HOLD, // 保持关节：每拍朝 Goal 斜坡移动并保持
} Motor_Test_Slot_Role_EnumTypeDef;

/* 槽位原因位，与 Motor_Test_Reason 分开：这里是"准备/保持"阶段的阻塞原因 */
typedef enum {
  MOTOR_TEST_SLOT_NO_FEEDBACK = 1UL << 0,    // 从没收到过反馈
  MOTOR_TEST_SLOT_STALE_FEEDBACK = 1UL << 1, // 反馈停止刷新超过 Stale_Time
  MOTOR_TEST_SLOT_DEVICE_DISABLED = 1UL << 2, // 驱动没有使能
  MOTOR_TEST_SLOT_INVALID_ANGLE = 1UL << 3,   // 角度非有限值
  MOTOR_TEST_SLOT_INVALID_SPEED = 1UL << 4,   // 速度非有限值
  MOTOR_TEST_SLOT_EXTRA = 1UL << 5,           // Extra_Check 报的原因
  MOTOR_TEST_SLOT_POSITION_ERROR = 1UL << 6,  // 离保持目标超过容差
  MOTOR_TEST_SLOT_SPEED_TOO_HIGH = 1UL << 7,  // 速度超过静止判据
  MOTOR_TEST_SLOT_TARGET_MOVING = 1UL << 8,   // 斜坡还没走到 Goal
} Motor_Test_Slot_Reason_EnumTypeDef;

/**
 * @brief 一个槽位（应用层的静态表项）
 * @note  Target_Out 是本拍写给 joint_calc 的角度目标指针；被测槽位不写（由
 *        Motor_Test 生成），可以给 NULL。Goal 为 NAN
 * 时在使能那一拍锁存当前位置。
 */
typedef struct {
  joint_t *Joint;
  float *Target_Out;
  Motor_Test_Slot_Role_EnumTypeDef Role;
  uint8_t Check; // 1 = 健康/就位不合格要阻塞测试；0 = 只写保持目标、不报错
  float Goal;    // 保持目标[rad]；NAN = 使能时锁存当前位置
  float Pos_Tol; // 就位容差[rad]；<= 0 用夹具默认值
  float Speed_Tol; // 静止判据[rad/s]；<= 0 用夹具默认值
  uint32_t (*Extra_Check)(const motor_device_t *dev); // 追加原因位；NULL = 无
} Motor_Test_Slot_TypeDef;

/**
 * @brief 一个槽位的运行状态（调试器看）
 */
typedef struct {
  float Hold;                  // 本拍交给 Target_Out 的目标角[rad]
  uint32_t Feedback_Count;     // 已收到的反馈帧数
  uint32_t Feedback_Age;       // 距上次反馈过了几拍
  uint16_t Position_Violation; // 位置不合格连续拍数
  uint16_t Speed_Violation;    // 速度不合格连续拍数
  uint32_t Reason; // 本拍原因位，按 Motor_Test_Slot_Reason 解码
  uint32_t Extra_Reason; // Extra_Check 返回的原始原因，便于区分电机种类
  uint32_t Blocked_Cycles; // 本槽位阻塞的累计拍数
  uint8_t Captured;        // 保持位置是否已锁存
  uint8_t Healthy;         // 健康检查通过
  uint8_t At_Pose; // 就位且静止（不含全局使能与稳定计数）
} Motor_Test_Slot_State_TypeDef;

/**
 * @brief 夹具本体（调试器里看 / 改）
 */
typedef struct {
  /* ---- 配置：应用层填 ---- */
  Motor_Test_StructTypeDef *Test;       // 被守护的测试实例
  const Motor_Test_Slot_TypeDef *Slots; // 槽位表（静态）
  uint8_t Slot_Count;
  float Dt;               // 调用周期[s]
  float Move_Speed;       // 保持槽位走向 Goal 的斜坡速度[rad/s]
  float Pos_Tol;          // 默认就位容差[rad]
  float Speed_Tol;        // 默认静止判据[rad/s]
  float Settle_Time;      // 全组就位后要连续满足多久才算稳定[s]
  float Debounce_Time;    // 位置/速度不合格要连续多久才上报[s]
  float Stale_Time;       // 反馈多久没刷新算不新鲜[s]
  float Prepare_Timeout;  // 请求后准备最长时间[s]，Init 默认 30s
  uint32_t Prepare_Ticks; // 本次准备等待拍数

  /* ---- 由配置换算出来的拍数 ---- */
  uint16_t Required_Settle;
  uint16_t Debounce_Cycles;
  uint16_t Stale_Cycles;

  /* ---- 状态 ---- */
  uint8_t Enabled;   // 控制使能（应用给）
  uint8_t Requested; // 请求测试（应用给，通常是遥控器 S 档）
  uint8_t Healthy;   // 所有参与槽位健康
  uint8_t At_Pose;   // 本拍全组就位且静止
  uint8_t Ready;     // 已连续稳定 Required_Settle 拍
  uint8_t Aborted;   // 本轮被外部条件中止过
  uint8_t Request_Started; // 请求已通过 Ready 门控，保持到退档
  uint8_t Test_Req;        // 本拍返回给 Motor_Test_Step 的请求
  uint8_t Last_Block_Slot; // 最近阻塞的首个槽位；FAULT 期间冻结，NONE = 无
  uint16_t Settled;            // 连续就位拍数
  uint16_t Settle_Reset_Count; // 稳定计数被打断的次数
  uint32_t Blocked_Cycles;     // 全组阻塞的累计拍数
  uint32_t Health_Mask;        // 槽位下标位图：健康检查不过
  uint32_t Position_Mask;      // 去抖后位置不过
  uint32_t Speed_Mask;         // 去抖后速度不过
  uint32_t Transient_Mask;     // 本拍位置或速度瞬时不合格
  uint32_t Moving_Mask;        // 斜坡未到 Goal
  uint32_t Block_Mask;         // 上面几项之和
  uint32_t Last_Block_Mask; // 最近一次阻塞时的位图（退档后仍保留）
  Motor_Test_Slot_State_TypeDef Slot[MOTOR_TEST_RIG_SLOT_MAX];
} Motor_Test_Rig_TypeDef;

/**
 * @brief 绑定测试实例与槽位表并清零，随后由应用填配置（Prepare_Timeout 默认
 * 30s）
 * @param slots 应用层静态槽位表，生命周期要覆盖整个过程
 * @return 0 成功，-1 参数不合法
 */
int Motor_Test_Rig_Init(Motor_Test_Rig_TypeDef *r,
                        Motor_Test_StructTypeDef *test,
                        const Motor_Test_Slot_TypeDef *slots, uint8_t count,
                        float dt);

/**
 * @brief 跑一拍准备/保持逻辑，并在需要时把被测关节钉进 FAULT
 * @param enabled   控制使能
 * @param requested 请求测试（应用负责判断模式/档位）
 * @return 交给 Motor_Test_Step 的请求：就绪后为 1 并保持到退档
 * @note  必须在 Motor_Test_Step 之前调用（它写下一拍的目标角）。
 *        槽位 Target_Out 的写入在这一拍 position 计算之前完成。
 */
uint8_t Motor_Test_Rig_Step(Motor_Test_Rig_TypeDef *r, uint8_t enabled,
                            uint8_t requested);

/**
 * @brief 应用未覆盖时的默认准备检查（弱定义）
 * @note  默认不请求测试；应用在自己的任务文件里定义同名强符号覆盖它，
 *        典型实现是三行：填 enabled/requested，调 Motor_Test_Rig_Step。
 */
uint8_t Motor_Test_Prepare(void);

#endif /* __CHIRP_PID_TEST_H__ */
