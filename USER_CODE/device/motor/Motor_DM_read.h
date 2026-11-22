//=====================================================================================
//                    Motor_DM_read[达妙寄存器读写（临时工具）]
//
//      临时用的"寄存器读写驱动"：读/写达妙单机内部的映射范围（PMAX/VMAX/TMAX）
//      和加减速度，核对并统一达妙驱动解码用的 q/v/t_limit。和别的驱动一样在
//      Motor_Driver_Register_All 里注册，设备表里 type_id 填 MOTOR_TYPE_DM_READ
//      的设备挂到本驱动，不经过实际运行的 Motor_DAMIAO_Driver。
//
//      协议（CAN 标准帧，ID_L/ID_H 是电机的 CAN ID，即设备表 tx_id）：
//        读参数   ID 0x7FF：[ID_L, ID_H, 0x33, RID, 0, 0, 0, 0]
//        读应答   ID = MST_ID（设备表 rx_id）：[ID_L, ID_H, 0x33, RID, D4~D7
//        小端 float] 写参数   ID 0x7FF：[ID_L, ID_H, 0x55, RID, D4~D7 小端
//        float] 写应答   ID =
//        MST_ID：回显写入的那一帧（0x55）。写入立即生效，但掉电丢失 存参数   ID
//        0x7FF：[ID_L, ID_H, 0xAA, 0x01] 存应答   ID = MST_ID：[ID_L, ID_H,
//        0xAA, 0x01]
//                 存储只在失能模式下生效，一次性保存全部参数；写片内 flash 最长
//                 30 ms， 擦写寿命约 1 万次，不要在循环里反复发。
//
//      读一个寄存器：motor_set_value(dev, DM_REG_xxx)，应答存进 g_dm_range。
//      ops 只实现 set_value / storage_data，其余为 NULL，所以挂在本驱动上的电机
//      没法被使能。
//
//      工具模式（MOTOR_DM_READ_MODE = 1）：
//        motor_init.c   云台组的达妙行自动挂到 MOTOR_TYPE_DM_READ 并注册本驱动
//        main.c         不启动 RTOS 内核，while 循环里调一次 Motor_DM_Cap_VMax
//        Gimbal.c / Chassis.c 的任务因内核没启动不会跑；RoboControl.c 的
//                       Robo_Restart 不拉起电机，整机保持失能
//        没有内核时发送队列没人消费，本驱动自己等待并手动排空（CAN_TX_Flush）。
//=====================================================================================

#ifndef __MOTOR_DM_READ_H__
#define __MOTOR_DM_READ_H__

#include "motor_core.h"
#include "motor_init.h"
#include <stdint.h>

/*===| 工具模式开关：1 = 整机切到寄存器读写工具，0 = 正常运行 |===*/
#ifndef MOTOR_DM_READ_MODE
#define MOTOR_DM_READ_MODE 0
#endif

/* 本驱动的设备识别号：占达妙段（0x10~0x1F）的最后一个号 */
#define MOTOR_TYPE_DM_READ 0x1FU

/* float 最大值，约 3.402823466e+38f */
#define DM_FMAX 3.402823466e+38f

/* 命令字 */
#define DM_READ_PARAM_CMD 0x33U
#define DM_WRITE_PARAM_CMD 0x55U
#define DM_SAVE_PARAM_CMD 0xAAU
#define DM_SAVE_PARAM_SUB 0x01U /* 存储命令的 D[3] */
#define DM_READ_PARAM_CAN_ID 0x7FFU

/* 寄存器地址 RID */
#define DM_REG_ACC 0x04U  /* 加速度，float，范围 (0.0, fmax) */
#define DM_REG_DEC 0x05U  /* 减速度，float，范围 [-fmax, 0.0) */
#define DM_REG_PMAX 0x15U /* 位置映射范围，float，范围 (0.0, fmax] */
#define DM_REG_VMAX 0x16U /* 速度映射范围，float，范围 (0.0, fmax] */
#define DM_REG_TMAX 0x17U /* 扭矩映射范围，float，范围 (0.0, fmax] */

/* ok_mask 的位：哪个寄存器已经读到 */
#define DM_READ_OK_PMAX (1U << 0)
#define DM_READ_OK_VMAX (1U << 1)
#define DM_READ_OK_TMAX (1U << 2)
#define DM_READ_OK_ACC (1U << 3)
#define DM_READ_OK_DEC (1U << 4)
#define DM_READ_OK_ALL 0x1FU

/* ack_mask 的位：写 / 存储命令是否收到应答（接收中断里置位） */
#define DM_ACK_WRITE (1U << 0)
#define DM_ACK_SAVE (1U << 1)

/* 每台电机的读取状态 */
typedef enum {
  DM_READ_IDLE = 0, // 未读（没挂本驱动的设备一直是它）
  DM_READ_BUSY,     // 读取中
  DM_READ_DONE,     // 全部寄存器都读到了
  DM_READ_FAIL, // 有寄存器重试后仍没应答，看 ok_mask 哪几位是 0
} dm_read_state_t;

/* 电机参数缓存：没读到的字段保持 0（这几个寄存器的合法值都不为 0） */
typedef struct {
  float acc;   /* 加速度 */
  float dec;   /* 减速度，负值 */
  float p_max; /* 位置映射范围[rad] */
  float v_max; /* 速度映射范围[rad/s] */
  float t_max; /* 扭矩映射范围[N·m] */
  volatile uint8_t
      ok_mask; /* 已读到的寄存器（DM_READ_OK_XXX），接收中断里置位 */
  uint8_t state;             /* dm_read_state_t */
  volatile uint8_t ack_mask; /* 写/存储应答（DM_ACK_XXX），接收中断里置位 */
  volatile uint8_t wr_rid; /* 正在等回显的写寄存器地址 */
  volatile float wr_echo;  /* 写应答回显的值 */
} DM_MotorRangeParam_t;

/* 读取结果，下标 = g_motor_devices[] 下标（MOTOR_IDX_XXX） */
extern DM_MotorRangeParam_t g_dm_range[MOTOR_IDX_MAX];

/* 驱动实例 */
extern motor_driver_t Motor_DM_Read_Driver;

/**
 * @brief 注册本驱动（motor_init.c 的 Motor_Driver_Register_All 里调用）
 */
int Motor_DM_Read_Register(void);

/**
 * @brief 读取全部挂在本驱动上的电机（阻塞）
 * @note  先把整机电机强制失能，再逐台、逐个寄存器 motor_set_value(dev, RID)
 *        等应答；电机都在线时约 100ms，每个不在线的电机再多 150ms。
 *        可以在任务里调（用 osDelay 等待），也可以在内核启动前的主循环里调
 *        （用 HAL_Delay + CAN_TX_Flush 等待）
 * @return 全部寄存器都读到的电机台数
 */
int Motor_DM_Read_All(void);

/**
 * @brief 写一个寄存器（立即生效，掉电丢失）
 * @note
 * 只允许写读取表里的寄存器（PMAX/VMAX/TMAX/ACC/DEC），只能写挂本驱动的设备。
 *        重发最多 3
 * 次（写同一个值，幂等）；回显的值必须和写入值逐位相同才算成功
 * @return 0 成功；-1 没收到应答；-2
 * 回显和写入值不一致（电机改了或拒绝了该值）； -3 参数不合法
 */
int Motor_DM_Write_Reg(motor_device_t *dev, uint8_t rid, float value);

/**
 * @brief 把已写入的参数保存进电机 flash
 * @note  只在电机失能时有效（本工具不提供使能，且 Motor_DM_Read_All
 * 会先强制失能）； flash 擦写约 1 万次，函数里最多发 2 次，成功后再等 50ms
 * @return 0 成功；-1 没收到应答；-3 参数不合法
 */
int Motor_DM_Save_Params(motor_device_t *dev);

/*===| 一次性流程：把云台达妙电机的 VMAX 降到上限 |===*/

/* 每台电机的处理结果 */
typedef enum {
  DM_TUNE_NONE = 0,   // 没处理（没挂本驱动，或流程没跑）
  DM_TUNE_SKIP,       // VMAX 已不超过上限，不用写
  DM_TUNE_OFFLINE,    // 读不到 VMAX（离线/没应答），没动它
  DM_TUNE_WRITE_FAIL, // 写 VMAX 没应答或回显不符
  DM_TUNE_SAVE_FAIL,  // 存储没应答（值已写入但掉电会丢）
  DM_TUNE_VERIFY_FAIL, // 存储后复读：VMAX 不对，或别的寄存器被改动
  DM_TUNE_OK,          // 已写入、已存储、复读确认
} dm_tune_result_t;

typedef struct {
  uint8_t result;     // dm_tune_result_t
  float v_max_before; // 第一遍读到的 VMAX（读不到为 0）
  float v_max_after;  // 复读到的 VMAX（没复读为 0）
} DM_VMaxTune_t;

/* 结果，下标 = g_motor_devices[] 下标；调试器里看 */
extern DM_VMaxTune_t g_dm_vmax_tune[MOTOR_IDX_MAX];

/* 上限的下限保护：低于它认为是传错参数，直接拒绝（寄存器合法范围是 (0, fmax]）
 */
#define DM_VMAX_CAP_MIN 1.0f

/**
 * @brief 读全部 -> 把 VMAX 超过 cap 的电机写成 cap -> 存储 -> 再读一遍核对
 * @note  1.
 * 先强制失能整机（存储只在失能时有效）；失能后机械臂会失去支撑，调用前先托住
 *        2. 第一遍读不到 VMAX 的电机不动；已经 <= cap 的不写
 *        3. 复读核对：VMAX == cap，且其余读到的寄存器和第一遍逐位相同
 *        4. 每台电机最多写 1 次 flash（存储命令最多发 2
 * 次），整个流程只应该跑一次
 * @param cap VMAX 上限[rad/s]，必须有限且 >= DM_VMAX_CAP_MIN
 * @return 失败的电机台数（写/存储/复读核对失败，不含离线）；参数不合法返回 -1。
 *         每台的结果看 g_dm_vmax_tune[]，读到的参数看 g_dm_range[]
 */
int Motor_DM_Cap_VMax(float cap);

#endif /* __MOTOR_DM_READ_H__ */
