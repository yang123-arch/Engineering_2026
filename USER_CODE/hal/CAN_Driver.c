//=====================================================================================
//                    CAN_Driver[CAN通信驱动]
//
//      CAN初始化   CAN_Init(void)
//      CAN发送     CAN_Send_Data(...)   非阻塞：入软件队列，立即返回
//      CAN恢复     CAN_Recover_Bus(...) 单总线安全复位（仅任务上下文阻塞执行）
//      CAN发送任务 CAN_TX_Task
//      优先级低于控制任务：先恢复异常总线，再排空发送队列 CAN接收/错误回调 在
//      INT/can_callback.c 里统一处理
//
//      设计要点：
//        1. 每条 FDCAN 一个 RingBuffer（深度 64），消费者 = CAN_TX_Task；
//           生产者不止一个（控制任务、错误恢复任务、RoboControl 的使能/失能），
//           入队、出队都在临界区里做。
//        2. 队列满时覆盖最旧帧（UDP 风格，保证新指令永远进得来）。
//        3. CAN_TX_Drain 采用“先 Peek、硬件写入成功后再 Skip”策略，
//           防止 AddMessageToTxFifoQ 失败时静默丢帧。
//        4. ISR 仅记录诊断计数并置位单总线恢复请求，经 osThreadFlagsSet
//           （内部走 xTaskNotifyFromISR + portYIELD_FROM_ISR）唤醒
//           CAN_TX_Task， 避免在优先级 5 的 FDCAN ISR 内调用带优先级 15 TIM20
//           HAL_GetTick() 超时的 HAL_FDCAN_Stop/Init 导致死锁。
//=====================================================================================

#include "CAN_Driver.h"
#include "Define.h"
#include "RingBuffer.h"
#include "cmsis_os2.h"
#include "fdcan.h"

/*===| 队列深度（必须是 2 的幂）、恢复退避与任务通知位 |===*/
#define CAN_TX_QUEUE_DEPTH 64U
#define CAN_BUS_COUNT 3U
#define CAN_FLAG_TX_WAKEUP 0x01U
#define CAN_FLAG_BUS_RECOVER 0x02U
#define CAN_RECOVER_COOLDOWN_MS 25U
#define CAN_RECOVER_POLL_TICKS 5U /* 1 kHz tick 下 5 ms 冷却重试等待 */

/*===| 每条 FDCAN 一个软件发送队列 |===*/
RING_BUFFER_DEFINE(s_can1_tx, can_tx_msg_t, CAN_TX_QUEUE_DEPTH);
RING_BUFFER_DEFINE(s_can2_tx, can_tx_msg_t, CAN_TX_QUEUE_DEPTH);
RING_BUFFER_DEFINE(s_can3_tx, can_tx_msg_t, CAN_TX_QUEUE_DEPTH);

typedef struct {
  FDCAN_HandleTypeDef *hfdcan;
  RingBuffer_t *queue;
  volatile uint8_t recover_req;
  uint8_t has_recovered;
  uint32_t last_recover_ms;
} can_bus_tx_t;

static can_bus_tx_t s_can_buses[CAN_BUS_COUNT] = {
    {.hfdcan = &hfdcan1, .queue = &s_can1_tx},
    {.hfdcan = &hfdcan2, .queue = &s_can2_tx},
    {.hfdcan = &hfdcan3, .queue = &s_can3_tx},
};

can_bus_diag_t g_can_bus_diag[CAN_BUS_COUNT];

/* CAN_TX 任务句柄：app_freertos.c 创建，CAN_Driver 用它发通知 */
extern osThreadId_t CAN_TXHandle;

static int8_t CAN_FindBusIndex(const FDCAN_HandleTypeDef *hfdcan) {
  if (hfdcan == NULL)
    return -1;
  for (uint8_t i = 0; i < CAN_BUS_COUNT; i++) {
    if (s_can_buses[i].hfdcan == hfdcan)
      return (int8_t)i;
  }
  return -1;
}

/*===| 队列与状态标志临界区 |===
 *      RingBuffer 本身只支持单生产者单消费者，而同一条总线会有多个任务入队；
 *      队满时入队方还要挪读指针，和 CAN_TX_Task 出队冲突。临界区只包住
 *      一帧（十几字节）的拷贝，关中断时间很短。用 PRIMASK 保存/恢复，
 *      可以嵌套，调度器启动前调用也安全 */
static inline uint32_t CAN_EnterCritical(void) {
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  return primask;
}

static inline void CAN_ExitCritical(uint32_t primask) {
  if (primask == 0U)
    __enable_irq();
}

static void CAN_SampleBusRegs(can_bus_diag_t *diag,
                              const FDCAN_HandleTypeDef *hfdcan) {
  /* PSR 读取一次后同时快照 BO 与错误计数；避免重复读取提前冲掉 LEC */
  uint32_t psr = hfdcan->Instance->PSR;
  uint32_t ecr = hfdcan->Instance->ECR;
  diag->last_psr = psr;
  diag->last_ecr = ecr;
  diag->tec = (uint8_t)((ecr & FDCAN_ECR_TEC) >> FDCAN_ECR_TEC_Pos);
  diag->rec = (uint8_t)((ecr & FDCAN_ECR_REC) >> FDCAN_ECR_REC_Pos);
  diag->bus_off_active = ((psr & FDCAN_PSR_BO) != 0U) ? 1U : 0U;
}

static void CAN_ActivateBusNotifications(FDCAN_HandleTypeDef *hfdcan) {
  /* 启用 TX FIFO 空、RX FIFO0 溢出、Bus-Off/EP/EW 状态变化及硬件致命错中断；
     故意不启用 PEA/PED（仲裁/数据协议错误），防止单节点未上电 NACK 引发 ISR
     风暴 */
  (void)HAL_FDCAN_ActivateNotification(
      hfdcan,
      FDCAN_IT_TX_FIFO_EMPTY | FDCAN_IT_RX_FIFO0_MESSAGE_LOST |
          FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_PASSIVE | FDCAN_IT_ERROR_WARNING |
          FDCAN_IT_RAM_ACCESS_FAILURE | FDCAN_IT_RAM_WATCHDOG |
          FDCAN_IT_RESERVED_ADDRESS_ACCESS | FDCAN_IT_ERROR_LOGGING_OVERFLOW,
      0);
}

/**
 * @brief 非阻塞发送：消息入队，立即返回；队列满时覆盖最旧帧
 * @note  任务上下文调用（可多个任务同时调用）；由 CAN_TX_Task 消费
 */
void CAN_Send_Data(FDCAN_HandleTypeDef *hfdcan, uint16_t ID, uint8_t *TX_Data) {
  int8_t idx = CAN_FindBusIndex(hfdcan);
  if (idx < 0 || TX_Data == NULL)
    return;

  RingBuffer_t *q = s_can_buses[idx].queue;
  can_bus_diag_t *diag = &g_can_bus_diag[idx];

  can_tx_msg_t msg;
  msg.id = ID;
  for (uint8_t i = 0; i < 8U; i++)
    msg.data[i] = TX_Data[i];

  uint32_t primask = CAN_EnterCritical();

  /* 入队前是否为空：空->非空才需要唤醒发送任务；
     非空说明 CAN_TX_Task 已被唤醒过（或正在跑），重复 set flags 只会
     在高优先级 CAN_TX 存在时白白触发一次上下文切换 */
  uint8_t was_empty = (RingBuffer_Count(q) == 0U) ? 1U : 0U;

  /* 队列满时丢最旧帧，给新指令腾位置（UDP 风格） */
  if (RingBuffer_Free(q) == 0U) {
    RingBuffer_Skip(q, 1U);
    diag->tx_overwrite_count++;
  }
  if (RingBuffer_Write(q, &msg, 1U) == RB_OK) {
    diag->tx_enqueue_count++;
  }

  CAN_ExitCritical(primask);

  /* 唤醒发送任务；任务还没创建时 osThreadFlagsSet 会返回错误，忽略 */
  if (was_empty != 0U && CAN_TXHandle != NULL)
    (void)osThreadFlagsSet(CAN_TXHandle, CAN_FLAG_TX_WAKEUP);
}

/**
 * @brief TX FIFO 空中断：硬件 FIFO 全部发完，可以往里塞新数据
 * @note  ISR 上下文：osThreadFlagsSet 内部走 xTaskNotifyFromISR +
 *        portYIELD_FROM_ISR，安全
 */
void HAL_FDCAN_TxFifoEmptyCallback(FDCAN_HandleTypeDef *hfdcan) {
  (void)hfdcan;
  if (CAN_TXHandle != NULL)
    (void)osThreadFlagsSet(CAN_TXHandle, CAN_FLAG_TX_WAKEUP);
}

void CAN_Request_Bus_Recover_FromISR(FDCAN_HandleTypeDef *hfdcan) {
  int8_t idx = CAN_FindBusIndex(hfdcan);
  if (idx < 0)
    return;

  uint32_t primask = CAN_EnterCritical();
  s_can_buses[idx].recover_req = 1U;
  g_can_bus_diag[idx].recover_pending = 1U;
  g_can_bus_diag[idx].recover_req_count++;
  CAN_ExitCritical(primask);

  if (CAN_TXHandle != NULL)
    (void)osThreadFlagsSet(CAN_TXHandle, CAN_FLAG_BUS_RECOVER);
}

void CAN_Record_Rx_Frames_FromISR(FDCAN_HandleTypeDef *hfdcan, uint32_t frames,
                                  uint8_t lost) {
  int8_t idx = CAN_FindBusIndex(hfdcan);
  if (idx < 0)
    return;

  can_bus_diag_t *diag = &g_can_bus_diag[idx];
  diag->rx_frame_count += frames;
  if (lost != 0U)
    diag->rx_lost_count++;
}

void CAN_Handle_ErrorStatus_FromISR(FDCAN_HandleTypeDef *hfdcan,
                                    uint32_t error_status_its) {
  int8_t idx = CAN_FindBusIndex(hfdcan);
  if (idx < 0)
    return;

  can_bus_diag_t *diag = &g_can_bus_diag[idx];
  CAN_SampleBusRegs(diag, hfdcan);

  if ((error_status_its & FDCAN_IT_ERROR_WARNING) != 0U)
    diag->err_warning_count++;
  if ((error_status_its & FDCAN_IT_ERROR_PASSIVE) != 0U)
    diag->err_passive_count++;

  if ((error_status_its & FDCAN_IT_BUS_OFF) != 0U) {
    if (diag->bus_off_active != 0U) {
      /* 进入 Bus-Off：硬件已置 CCCR.INIT=1，调度对应总线在任务上下文复位 */
      diag->bus_off_count++;
      CAN_Request_Bus_Recover_FromISR(hfdcan);
    } else if (CAN_TXHandle != NULL) {
      /* 完成 128×11 隐性位脱离 Bus-Off 后唤醒发送任务继续排水 */
      (void)osThreadFlagsSet(CAN_TXHandle, CAN_FLAG_TX_WAKEUP);
    }
  }
}

void CAN_Handle_Error_FromISR(FDCAN_HandleTypeDef *hfdcan) {
  if (hfdcan == NULL)
    return;

  /* HAL_FDCAN_IRQHandler 不会自动清 hfdcan->ErrorCode，必须在此快照并清零，
     否则后续每次 CAN 中断结束都会重复触发 HAL_FDCAN_ErrorCallback */
  uint32_t err = hfdcan->ErrorCode;
  hfdcan->ErrorCode = HAL_FDCAN_ERROR_NONE;

  int8_t idx = CAN_FindBusIndex(hfdcan);
  if (idx < 0)
    return;

  can_bus_diag_t *diag = &g_can_bus_diag[idx];
  diag->last_error_code = err;
  CAN_SampleBusRegs(diag, hfdcan);

  if ((err & HAL_FDCAN_ERROR_LOG_OVERFLOW) != 0U)
    diag->elo_count++;
  if ((err & HAL_FDCAN_ERROR_RAM_WDG) != 0U)
    diag->wdg_count++;
  if ((err & HAL_FDCAN_ERROR_RAM_ACCESS) != 0U)
    diag->mraf_count++;
  if ((err & HAL_FDCAN_ERROR_RESERVED_AREA) != 0U)
    diag->ara_count++;
  if ((err & (HAL_FDCAN_ERROR_PROTOCOL_ARBT | HAL_FDCAN_ERROR_PROTOCOL_DATA)) !=
      0U)
    diag->proto_err_count++;

  /* 仅在影响总线发送/控制的致命状态（RAM 异常、ARA 限制模式、Bus-Off、HAL
     ERROR）下请求单总线恢复；FIFO_FULL/EMPTY 等软件态返回码不重启总线 */
  uint8_t restricted =
      (HAL_FDCAN_IsRestrictedOperationMode(hfdcan) != 0U) ? 1U : 0U;
  uint32_t fatal_mask = HAL_FDCAN_ERROR_RAM_ACCESS | HAL_FDCAN_ERROR_RAM_WDG |
                        HAL_FDCAN_ERROR_RESERVED_AREA |
                        HAL_FDCAN_ERROR_NOT_STARTED;
  if ((err & fatal_mask) != 0U || restricted != 0U ||
      diag->bus_off_active != 0U || hfdcan->State == HAL_FDCAN_STATE_ERROR) {
    CAN_Request_Bus_Recover_FromISR(hfdcan);
  }
}

/**
 * @brief 对单条 FDCAN 执行安全恢复（重初始化 + 重配滤波器/中断 + 启动）
 * @note  仅允许在任务/初始化上下文阻塞执行；ISR 中误调会转为异步请求避免死锁
 * @return 0 = 恢复成功，1 = 冷却中或已转异步调度，-1 = 参数/HAL 失败
 */
int CAN_Recover_Bus(FDCAN_HandleTypeDef *hfdcan) {
  int8_t idx = CAN_FindBusIndex(hfdcan);
  if (idx < 0)
    return -1;

  if (__get_IPSR() != 0U) {
    CAN_Request_Bus_Recover_FromISR(hfdcan);
    return 1;
  }

  can_bus_tx_t *bus = &s_can_buses[idx];
  can_bus_diag_t *diag = &g_can_bus_diag[idx];
  uint32_t now_ms = HAL_GetTick();

  /* 冷却退避期内保留 recover_req，交由 CAN_TX_Task 延时重试 */
  if (bus->has_recovered != 0U &&
      (uint32_t)(now_ms - bus->last_recover_ms) < CAN_RECOVER_COOLDOWN_MS) {
    return 1;
  }

  uint32_t primask = CAN_EnterCritical();
  bus->recover_req = 0U;
  diag->recover_pending = 0U;
  CAN_ExitCritical(primask);

  /* 先屏蔽本路外设中断线，防止恢复过程被旧中断抢入 */
  CLEAR_BIT(hfdcan->Instance->ILE,
            (FDCAN_INTERRUPT_LINE0 | FDCAN_INTERRUPT_LINE1));

  if (hfdcan->State == HAL_FDCAN_STATE_BUSY) {
    (void)HAL_FDCAN_AbortTxRequest(hfdcan, FDCAN_TX_BUFFER0 | FDCAN_TX_BUFFER1 |
                                               FDCAN_TX_BUFFER2);
    (void)HAL_FDCAN_Stop(hfdcan);
  }

  /* 只清空当前故障总线的软件发送队列，其余两条总线保持不受影响 */
  primask = CAN_EnterCritical();
  RingBuffer_Skip(bus->queue, RingBuffer_Count(bus->queue));
  CAN_ExitCritical(primask);

  hfdcan->Instance->IR = FDCAN_IR_MASK;
  hfdcan->ErrorCode = HAL_FDCAN_ERROR_NONE;

  HAL_StatusTypeDef st = HAL_FDCAN_Init(hfdcan);
  if (st == HAL_OK) {
    hfdcan->Instance->IR = FDCAN_IR_MASK;
    CAN_Filter_Init(hfdcan);
    CAN_ActivateBusNotifications(hfdcan);
    st = HAL_FDCAN_Start(hfdcan);
  }

  bus->last_recover_ms = HAL_GetTick();
  bus->has_recovered = 1U;

  if (st == HAL_OK) {
    diag->recover_ok_count++;
    CAN_SampleBusRegs(diag, hfdcan);
    return 0;
  }

  diag->recover_fail_count++;
  primask = CAN_EnterCritical();
  bus->recover_req = 1U;
  diag->recover_pending = 1U;
  CAN_ExitCritical(primask);
  return -1;
}

static uint8_t CAN_ProcessPendingRecovery(void) {
  uint8_t busy_pending = 0U;

  for (uint8_t i = 0; i < CAN_BUS_COUNT; i++) {
    can_bus_tx_t *bus = &s_can_buses[i];
    if (bus->recover_req != 0U ||
        HAL_FDCAN_IsRestrictedOperationMode(bus->hfdcan) != 0U ||
        bus->hfdcan->State == HAL_FDCAN_STATE_ERROR) {
      if (CAN_Recover_Bus(bus->hfdcan) > 0) {
        busy_pending = 1U;
      }
    }
  }

  return busy_pending;
}

/**
 * @brief 排空一轮：遍历 3 条 CAN，把每条总线上排队的帧尽量塞进硬件 FIFO
 *        （直到队空或 FIFO 满）
 * @return 1 = 本轮至少发出了一帧；0 = 一帧都没发出去
 */
static uint8_t CAN_TX_Drain(void) {
  uint8_t sent = 0U;

  for (uint8_t i = 0; i < CAN_BUS_COUNT; i++) {
    can_bus_tx_t *bus = &s_can_buses[i];
    can_bus_diag_t *diag = &g_can_bus_diag[i];

    /* 待恢复、非运行态或仍处于 Bus-Off 的总线暂不向硬件 TX FIFO 写入 */
    if (bus->recover_req != 0U || bus->hfdcan->State != HAL_FDCAN_STATE_BUSY ||
        (bus->hfdcan->Instance->PSR & FDCAN_PSR_BO) != 0U) {
      continue;
    }

    /* 排空本总线：先 Peek 再写入硬件，成功后再按快照校验并 Skip */
    while (HAL_FDCAN_GetTxFifoFreeLevel(bus->hfdcan) != 0U) {
      can_tx_msg_t msg;
      uint32_t rd_snap = 0U;

      uint32_t primask = CAN_EnterCritical();
      uint8_t pk = (RingBuffer_Count(bus->queue) != 0U)
                       ? RingBuffer_Peek(bus->queue, &msg, 1U)
                       : RB_ERR_NODATA;
      if (pk == RB_OK) {
        rd_snap = bus->queue->readIdx;
      }
      CAN_ExitCritical(primask);

      if (pk != RB_OK)
        break;

      FDCAN_TxHeaderTypeDef hdr = {
          .Identifier = msg.id,
          .IdType = FDCAN_STANDARD_ID,
          .TxFrameType = FDCAN_DATA_FRAME,
          .DataLength = FDCAN_DLC_BYTES_8,
          .ErrorStateIndicator = FDCAN_ESI_ACTIVE,
          .BitRateSwitch = FDCAN_BRS_OFF,
          .FDFormat = FDCAN_CLASSIC_CAN,
          .TxEventFifoControl = FDCAN_NO_TX_EVENTS,
          .MessageMarker = 0,
      };

      if (HAL_FDCAN_AddMessageToTxFifoQ(bus->hfdcan, &hdr, msg.data) !=
          HAL_OK) {
        diag->tx_hw_fail_count++;
        uint32_t err = bus->hfdcan->ErrorCode;
        if ((err & HAL_FDCAN_ERROR_FIFO_FULL) != 0U) {
          bus->hfdcan->ErrorCode &= ~HAL_FDCAN_ERROR_FIFO_FULL;
        }
        if ((err & HAL_FDCAN_ERROR_NOT_STARTED) != 0U ||
            HAL_FDCAN_IsRestrictedOperationMode(bus->hfdcan) != 0U) {
          primask = CAN_EnterCritical();
          bus->recover_req = 1U;
          diag->recover_pending = 1U;
          CAN_ExitCritical(primask);
        }
        break;
      }

      /* 仅当读指针未被高优先级入队溢出覆盖移动时才出队，避免双倍跳过 */
      primask = CAN_EnterCritical();
      if (bus->queue->readIdx == rd_snap &&
          RingBuffer_Count(bus->queue) != 0U) {
        RingBuffer_Skip(bus->queue, 1U);
      }
      CAN_ExitCritical(primask);

      diag->tx_sent_count++;
      sent = 1U;
    }
  }

  return sent;
}

/**
 * @brief 手动排空一轮发送队列（给不启动 RTOS 内核的临时工具用）
 * @note  内核运行时队列由 CAN_TX_Task 消费，不要再调本函数；
 *        否则两边会同时出队（出队虽在临界区里，但帧顺序会乱）
 */
void CAN_TX_Flush(void) { (void)CAN_TX_Drain(); }

/**
 * @brief CAN 发送任务：先处理异常总线恢复请求，再尽量排空三条总线的发送队列；
 *        若一条都发不出去则阻塞等唤醒
 */
void CAN_TX_Task(void *argument) {
  (void)argument;

  for (;;) {
    uint8_t recover_waiting = CAN_ProcessPendingRecovery();
    if (CAN_TX_Drain() == 0U) {
      /* 冷却期内的总线恢复请求用短超时兜底重试，避免丢唤醒后卡死 */
      uint32_t timeout =
          (recover_waiting != 0U) ? CAN_RECOVER_POLL_TICKS : osWaitForever;
      (void)osThreadFlagsWait(CAN_FLAG_TX_WAKEUP | CAN_FLAG_BUS_RECOVER,
                              osFlagsWaitAny, timeout);
    }
  }
}

void CAN_Init(void) {
  static void *const s_queue_bufs[CAN_BUS_COUNT] = {
      s_can1_tx_buf,
      s_can2_tx_buf,
      s_can3_tx_buf,
  };

  for (uint8_t i = 0; i < CAN_BUS_COUNT; i++) {
    can_bus_tx_t *bus = &s_can_buses[i];
    bus->recover_req = 0U;
    bus->has_recovered = 0U;
    bus->last_recover_ms = 0U;
    g_can_bus_diag[i] = (can_bus_diag_t){0};

    RingBuffer_Init(bus->queue, s_queue_bufs[i], CAN_TX_QUEUE_DEPTH,
                    sizeof(can_tx_msg_t));

    /* 关键：HAL_FDCAN_Init()/HAL_FDCAN_Start() 都不会清 IR，而 IR 是写 1 清零。
       ARA（访问保留地址）一旦置位就会一直保留，且 ARA=1 时 M_CAN 处于
       Restricted Operation Mode —— 只收不发，报文根本发不出去。 */
    bus->hfdcan->Instance->IR = FDCAN_IR_MASK;
    bus->hfdcan->ErrorCode = HAL_FDCAN_ERROR_NONE;

    CAN_Filter_Init(bus->hfdcan);
    CAN_ActivateBusNotifications(bus->hfdcan);
    (void)HAL_FDCAN_Start(bus->hfdcan);
  }
}

void CAN_Filter_Init(FDCAN_HandleTypeDef *hfdcan) {
  FDCAN_FilterTypeDef sFilterConfig;

  sFilterConfig.IdType = FDCAN_STANDARD_ID;
  sFilterConfig.FilterIndex = 0;
  sFilterConfig.FilterType = FDCAN_FILTER_RANGE;
  sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  sFilterConfig.FilterID1 = 0x00;
  sFilterConfig.FilterID2 = 0x7FF;

  HAL_FDCAN_ConfigFilter(hfdcan, &sFilterConfig);
  HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_REJECT, FDCAN_REJECT,
                               FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);
  HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
}

const can_bus_diag_t *CAN_Get_Diag(const FDCAN_HandleTypeDef *hfdcan) {
  int8_t idx = CAN_FindBusIndex(hfdcan);
  return (idx >= 0) ? &g_can_bus_diag[idx] : NULL;
}
