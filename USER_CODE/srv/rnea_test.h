//=====================================================================================
//                  rnea_test[7轴静态重力辨识姿态序列执行与保护]
//
//      从 Gimbal.c 解耦出的多轴静态辨识采数服务模块：
//        - 姿态数组（Poses，NULL 默认使用 static_poses_waypoints.h 128
//        步序列）与
//          执行步数（Pose_Count）均可配置，方便更换检验姿态或只跑前 N 步；
//        - RNEA_Test_Check_Poses()
//        可在运行前检查全部姿态是否有限、速度/驻留非负、
//          全部落在软/硬限位内，并给出每个关节运动极值与预估总耗时；
//        - 遥控器口径保持不变：C 档（enabled=0）失能、N 档（enabled=1, req=0）
//          锁存当前位置保持、S 档（enabled=1,
//          req=1）执行同步梯形插值与双向趋近；
//        -
//        内置全轴健康、反馈新鲜度、温度、超限、跟踪误差、到位超时及驻留扰动保护。
//=====================================================================================

#ifndef __RNEA_TEST_H__
#define __RNEA_TEST_H__

#include "joint_calc.h"
#include <stdint.h>

#define RNEA_TEST_AXIS_COUNT 7U
#define RNEA_TEST_INVALID_INDEX 0xFFFFU
#define RNEA_TEST_INVALID_AXIS 0xFFU

/**
 * @brief 单步检验/辨识姿态路点（与 static_pose_waypoint_t 字段布局一致，单位
 * SI）
 */
typedef struct {
  uint16_t visit_id;
  uint8_t is_thermal_ref;
  float q_fb[RNEA_TEST_AXIS_COUNT];
  float speed_rad_s;
  float hold_s;
} RNEA_Test_Pose_TypeDef;

/**
 * @brief 测试运行阶段
 */
typedef enum {
  RNEA_TEST_HOLD = 0, // 使能静止保持或待机等待 S 档请求
  RNEA_TEST_MOVE = 1, // 7 轴时间同步梯形插值运动至当前目标路点
  RNEA_TEST_SETTLE = 2, // 到达目标后等待 7 轴同时进入位置与速度稳态窗
  RNEA_TEST_DWELL = 3, // 稳态驻留计时（供 v4 遥测采集双向静态保持窗）
  RNEA_TEST_DONE = 4, // 全部可执行路点运行完毕，安全保持终点姿态直到退回 N/C 档
  RNEA_TEST_FAULT = 5, // 触发保护，冻结序列在安全位置直到退档且健康恢复
} RNEA_Test_Phase_EnumTypeDef;

/**
 * @brief 姿态序列可执行性校验错误位（RNEA_Test_Pose_Check_TypeDef.Error_Mask）
 */
typedef enum {
  RNEA_TEST_POSE_OK = 0U,
  RNEA_TEST_POSE_ERR_NULL = (1U << 0U),
  RNEA_TEST_POSE_ERR_EMPTY = (1U << 1U),
  RNEA_TEST_POSE_ERR_COUNT_RANGE = (1U << 2U),
  RNEA_TEST_POSE_ERR_NONFINITE = (1U << 3U),
  RNEA_TEST_POSE_ERR_BAD_SPEED = (1U << 4U),
  RNEA_TEST_POSE_ERR_BAD_HOLD = (1U << 5U),
  RNEA_TEST_POSE_ERR_SOFT_LIMIT = (1U << 6U),
  RNEA_TEST_POSE_ERR_FAULT_LIMIT = (1U << 7U),
  RNEA_TEST_POSE_ERR_NO_LIMITS = (1U << 8U),
} RNEA_Test_Pose_Error_EnumTypeDef;

/**
 * @brief 运行期故障原因位（Fault_Reason / Last_Fault_Reason）
 */
typedef enum {
  RNEA_TEST_FAULT_NONE = 0U,
  RNEA_TEST_FAULT_BAD_CONFIG = (1U << 0U),
  RNEA_TEST_FAULT_BAD_POSES = (1U << 1U),
  RNEA_TEST_FAULT_NO_FEEDBACK = (1U << 2U),
  RNEA_TEST_FAULT_STALE_FEEDBACK = (1U << 3U),
  RNEA_TEST_FAULT_DISABLED = (1U << 4U),
  RNEA_TEST_FAULT_INVALID_STATE = (1U << 5U),
  RNEA_TEST_FAULT_MOTOR_ERROR = (1U << 6U),
  RNEA_TEST_FAULT_HARD_LIMIT = (1U << 7U),
  RNEA_TEST_FAULT_TRACK_ERROR = (1U << 8U),
  RNEA_TEST_FAULT_SETTLE_TIMEOUT = (1U << 9U),
  RNEA_TEST_FAULT_DWELL_DISTURBED = (1U << 10U),
  RNEA_TEST_FAULT_OVER_TEMP = (1U << 11U),
  RNEA_TEST_FAULT_EXTRA = (1U << 12U),
} RNEA_Test_Fault_Reason_EnumTypeDef;

/**
 * @brief 姿态序列可执行性体检报告（调试器实时查看或函数返回）
 */
typedef struct {
  uint8_t Executable;  // 1 = 全部步数均合法且在限位内、可执行
  uint32_t Error_Mask; // RNEA_TEST_POSE_ERR_* 汇总
  uint16_t Checked_Count; // 配置步数
  uint16_t Valid_Count;   // 实际通过校验的步数
  uint16_t First_Bad_Index; // 首个失败步号（无则 RNEA_TEST_INVALID_INDEX）
  uint8_t First_Bad_Axis; // 首个越限关节号（全局错误为 RNEA_TEST_INVALID_AXIS）
  float Min_Q[RNEA_TEST_AXIS_COUNT];
  float Max_Q[RNEA_TEST_AXIS_COUNT];
  float Max_Step_Delta[RNEA_TEST_AXIS_COUNT];
  float Estimated_Duration_S;
} RNEA_Test_Pose_Check_TypeDef;

/**
 * @brief 单轴绑定槽位（由应用在初始化时填写，与具体电机驱动解耦）
 */
typedef struct {
  joint_t *Joint;
  float *Target_Out; // NULL 时写回 Joint->q_target
  uint32_t (*Extra_Check)(
      const motor_device_t *dev); // 可选额外健康检查，返回 0 为正常
} RNEA_Test_Slot_TypeDef;

/**
 * @brief 单轴运行态（调试器查看各轴阻塞/限位/反馈情况）
 */
typedef struct {
  float Hold;
  float Move_Start;
  float Move_Target;
  float Speed_Filt; /* 一阶低通滤波后的速度反馈 [rad/s]，仅用于 SETTLE/DWELL 判稳 */
  float Soft_Limit_Min;
  float Soft_Limit_Max;
  float Fault_Limit_Min;
  float Fault_Limit_Max;
  uint32_t Feedback_Count;
  uint32_t Feedback_Age;
  uint16_t Track_Violation;
  uint16_t Dwell_Violation;
  uint16_t Dwell_Pos_Violation;
  uint32_t Reason;
  uint32_t Extra_Reason;
  uint8_t Healthy;
  uint8_t Settled;
  uint8_t Captured;
  uint8_t Speed_Filt_Init;
} RNEA_Test_Axis_State_TypeDef;

/**
 * @brief 7 轴静态姿态采数控制器实例
 */
typedef struct {
  /* ---- 配置：支持初始化时传入，或在 HOLD 待机态通过调试器修改 ---- */
  const RNEA_Test_Pose_TypeDef
      *Poses; // NULL 表示使用内置 static_poses_waypoints.h
  uint16_t Pose_Count; // 要执行的姿态步数（可设 <= 默认总步数，如 4/12/128）
  float Dt;                 // 调用周期 [s]
  float Default_Move_Speed; // 路点 speed_rad_s <= 0 时的默认移动速度 [rad/s]
  float Max_Move_Speed;   // 移动速度硬上限 [rad/s]
  float Move_Accel;       // 同步梯形插值加速度上限 [rad/s^2]
  float Pos_Tol;          // 驻留与最终到位位置容差 [rad]
  float Prep_Pos_Tol;     // hold_s == 0 预备点的到位容差 [rad]
  float Speed_Tol;        // 驻留与最终到位静止速度容差 [rad/s]
  float Prep_Speed_Tol;   // hold_s == 0 预备点的速度容差 [rad/s]
  float Settle_Time;      // 驻留计时前须连续稳定的时长 [s]
  float Prep_Settle_Time; // 预备点连续稳定时长 [s]
  float Settle_Timeout;     // 到位收敛超时上限 [s]
  float Debounce_Time;      // 跟踪误差/驻留扰动去抖时长 [s]
  float Speed_Filter_Tau_S; // 判稳用速度一阶低通时间常数 [s]，<= 0 关闭滤波
  float Settle_Glitch_Time; // SETTLE 期间允许忽略的短暂速度毛刺时长 [s]
  uint8_t Max_Dwell_Resettles; // DWELL 期间位置未越限时允许退回 SETTLE 重稳次数上限（0 关闭）
  float Stale_Time;            // 反馈包停更超时 [s]
  float Track_Guard;      // 运动过程中最大允许跟踪误差 [rad]
  float
      Default_Fault_Margin; // 关节未单独设 fault_limit 时在软限位外扩余量 [rad]
  float Max_Temp_C; // 最高允许温度 [degC]，<= 0 关闭温度保护

  /* ---- 绑定槽位（静态生命周期） ---- */
  RNEA_Test_Slot_TypeDef Slots[RNEA_TEST_AXIS_COUNT];
  uint8_t Configured;

  /* ---- 运行与诊断状态 ---- */
  RNEA_Test_Phase_EnumTypeDef Phase;
  uint8_t Enabled;
  uint8_t Requested;
  uint8_t Request_Started;
  uint8_t Healthy;
  uint8_t At_Pose;
  uint8_t Ready;
  uint8_t Aborted;
  uint16_t Step_Index;
  uint16_t Current_Visit_Id;
  uint8_t Is_Thermal_Ref;
  float Move_Elapsed_S;
  float Move_T_Acc_S;
  float Move_T_Cruise_S;
  float Move_Duration_S;
  float Move_Max_Delta;
  float Move_V_Peak;
  float Settle_Elapsed_S;
  float Settle_Wait_Elapsed_S;
  float Settle_Glitch_Elapsed_S;
  float Dwell_Elapsed_S;
  float Dwell_Target_S;
  uint8_t Dwell_Resettle_Count;
  uint32_t Total_Dwell_Resettles;
  uint32_t Fault_Reason;
  uint8_t Fault_Axis;
  uint8_t Last_Settle_Blocker;
  uint32_t Last_Fault_Reason;
  uint8_t Last_Fault_Axis;
  uint32_t Fault_Count;
  uint32_t Completed_Cycles;

  /* ---- 姿态可执行性检验缓存与结果 ---- */
  RNEA_Test_Pose_Check_TypeDef Pose_Check;
  const RNEA_Test_Pose_TypeDef *Checked_Poses_Ptr;
  uint16_t Checked_Pose_Count;

  RNEA_Test_Axis_State_TypeDef Axis[RNEA_TEST_AXIS_COUNT];
} RNEA_Test_TypeDef;

/**
 * @brief 查询内置默认静态辨识姿态总步数（static_poses_waypoints.h）
 */
uint16_t RNEA_Test_Default_Pose_Count(void);

/**
 * @brief 初始化 7
 * 轴静态测试控制器，绑定槽位、填充保守默认保护参数并检查默认姿态
 * @return 0 成功，-1 参数或槽位无效
 */
int RNEA_Test_Init(RNEA_Test_TypeDef *t,
                   const RNEA_Test_Slot_TypeDef slots[RNEA_TEST_AXIS_COUNT],
                   float dt_s);

/**
 * @brief
 * 更换姿态数组与执行步数并立即校验可执行性（仅允许在非运行态或初始化时调用）
 * @param poses 姿态数组指针；传 NULL 表示切回内置 static_poses_waypoints.h
 * @param count 计划执行的姿态步数（> 0）
 * @return 0 更换成功且全部姿态可执行；-1
 * 参数错误、正在执行中或存在不可执行姿态（详情见 t->Pose_Check）
 */
int RNEA_Test_Set_Poses(RNEA_Test_TypeDef *t,
                        const RNEA_Test_Pose_TypeDef *poses, uint16_t count);

/**
 * @brief 校验当前配置的 Poses[0..Pose_Count-1] 是否全部合法、未越限、可执行
 * @param out 可选输出结构体（同时刷新 t->Pose_Check）
 * @return 0 全部可执行，-1 存在错误或不可执行路点
 */
int RNEA_Test_Check_Poses(RNEA_Test_TypeDef *t,
                          RNEA_Test_Pose_Check_TypeDef *out);

/**
 * @brief 每拍推进一次多轴静态采数状态机与全轴安全保护
 * @param enabled   总使能标志（C 档为 0，N/S 档为 1）
 * @param requested 执行序列请求（仅 S 档为 1）
 * @return 1 当前处于主动执行序列阶段（MOVE/SETTLE/DWELL），0 为 HOLD/DONE/FAULT
 * @note  必须在 joint_calc() 之前调用，本函数负责写入各轴本拍目标位置。
 */
uint8_t RNEA_Test_Step(RNEA_Test_TypeDef *t, uint8_t enabled,
                       uint8_t requested);

#endif /* __RNEA_TEST_H__ */
