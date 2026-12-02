#ifndef __CAN_Driver__
#define __CAN_Driver__

#include "main.h"
#include <stdint.h>

/*===| 发送队列元素：一帧 CAN 报文 |===*/
typedef struct {
  uint16_t id;
  uint8_t data[8];
} can_tx_msg_t;

/*===| 单条 FDCAN 总线运行时诊断计数（用于调试器观察与故障定位） |===*/
typedef struct {
  volatile uint32_t tx_enqueue_count;   /* 成功入软件发送队列次数 */
  volatile uint32_t tx_overwrite_count; /* 软件队列满覆盖最旧帧次数 */
  volatile uint32_t tx_sent_count;      /* 成功写入硬件 TX FIFO 次数 */
  volatile uint32_t tx_hw_fail_count;   /* 硬件 TX FIFO 写入失败次数 */
  volatile uint32_t rx_frame_count;     /* RX FIFO0 成功读取帧数 */
  volatile uint32_t rx_lost_count;      /* RX FIFO0 溢出丢帧次数（RF0L） */
  volatile uint32_t err_warning_count;  /* Error Warning 次数（EW） */
  volatile uint32_t err_passive_count;  /* Error Passive 次数（EP） */
  volatile uint32_t bus_off_count;      /* 进入 Bus-Off 次数（BO=1） */
  volatile uint32_t ara_count;          /* 访问保留地址次数（ARA） */
  volatile uint32_t mraf_count;         /* Message RAM 访问失败次数（MRAF） */
  volatile uint32_t wdg_count;          /* Message RAM 看门狗次数（WDI） */
  volatile uint32_t elo_count;          /* 错误记录计数器溢出次数（ELO） */
  volatile uint32_t proto_err_count;    /* 仲裁/数据协议错误次数（PEA/PED） */
  volatile uint32_t recover_req_count;  /* 请求单总线恢复次数 */
  volatile uint32_t recover_ok_count;   /* 单总线恢复成功次数 */
  volatile uint32_t recover_fail_count; /* 单总线恢复失败次数 */
  volatile uint32_t last_error_code;    /* 最近一次 HAL ErrorCode 快照 */
  volatile uint32_t last_psr;           /* 最近一次 FDCAN_PSR 寄存器快照 */
  volatile uint32_t last_ecr;           /* 最近一次 FDCAN_ECR 寄存器快照 */
  volatile uint8_t tec;                 /* 最近一次发送错误计数 TEC */
  volatile uint8_t rec;                 /* 最近一次接收错误计数 REC */
  volatile uint8_t bus_off_active;      /* 最近观测到的 Bus-Off 状态 */
  volatile uint8_t recover_pending;     /* 当前是否有待执行恢复请求 */
} can_bus_diag_t;

extern can_bus_diag_t g_can_bus_diag[3];

void CAN_Init(void);

/*===| 非阻塞发送：入队即返回；队列满时覆盖最旧帧 |===*/
void CAN_Send_Data(FDCAN_HandleTypeDef *hfdcan, uint16_t ID, uint8_t *TX_Data);

void CAN_Filter_Init(FDCAN_HandleTypeDef *hfdcan);

/*===| 单条 CAN 总线恢复接口：仅在任务/初始化上下文阻塞复位该路外设；
        若在 ISR 中调用，自动转为置位恢复请求并唤醒 CAN_TX_Task
        @return 0 = 恢复成功，1 = 冷却中或已转异步调度，-1 = 参数/HAL 失败 |===*/
int CAN_Recover_Bus(FDCAN_HandleTypeDef *hfdcan);

/*===| ISR 安全回调辅助：由 int/can_callback.c 调用，不阻塞不调 HAL 复位 |===*/
void CAN_Request_Bus_Recover_FromISR(FDCAN_HandleTypeDef *hfdcan);
void CAN_Record_Rx_Frames_FromISR(FDCAN_HandleTypeDef *hfdcan, uint32_t frames,
                                  uint8_t lost);
void CAN_Handle_ErrorStatus_FromISR(FDCAN_HandleTypeDef *hfdcan,
                                    uint32_t error_status_its);
void CAN_Handle_Error_FromISR(FDCAN_HandleTypeDef *hfdcan);

/*===| CAN 发送任务：优先级低于控制任务，遍历 3 条 CAN，
        优先处理待恢复总线，再把队列帧塞进硬件 FIFO，空闲则阻塞等通知 |===*/
void CAN_TX_Task(void *argument);

/*===| 手动排空一轮发送队列：只给不启动 RTOS 内核的临时工具用（Motor_DM_read）。
        内核运行时队列由 CAN_TX_Task 消费，不要调用 |===*/
void CAN_TX_Flush(void);

const can_bus_diag_t *CAN_Get_Diag(const FDCAN_HandleTypeDef *hfdcan);

#endif
