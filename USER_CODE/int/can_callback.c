#include "CAN_Driver.h"
#include "Define.h"
#include "INS.h"
#include "RoboControl.h"
#include "fdcan.h"
#include "motor_core.h"
#include "stm32g4xx_hal.h"

/* 硬件 RX FIFO0 深度为 3；单次回调上限设 16 帧以完全排空突发帧并防止异常死循环 */
#define CAN_RX_FIFO0_MAX_DRAIN 16U

static void CAN_DispatchRxFrame(FDCAN_HandleTypeDef *hfdcan,
                                const FDCAN_RxHeaderTypeDef *rx_header,
                                const uint8_t *rx_data) {
  /* 电机反馈：电机框架按设备表里的 (hfdcan, rx_id) 查表并解包，
     本文件不再关心任何具体电机 ID 与协议细节 */
  motor_receive(hfdcan, (uint16_t)rx_header->Identifier, rx_data);
  if (hfdcan == &SuperCap_CAN &&
      rx_header->Identifier == SuperCap_FeedBack_CAN_ID) {
    RoboControl_UpdateSuperCapFeedback((uint8_t *)rx_data);
  }
  if (hfdcan == &IMU_CAN && rx_header->Identifier == IMU_FeedBack_CAN_ID) {
    INS_Get_Data_Call_Back((uint8_t *)rx_data);
  }
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan,
                               uint32_t RxFifo0ITs) {
  if (hfdcan == NULL)
    return;

  uint32_t rx_count = 0U;
  uint8_t rx_lost =
      ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0U) ? 1U : 0U;

  /* HAL 在进入回调前已清除 RF0N/RF0F/RF0L 标志，因此必须循环排空 FIFO0 内的所有报文 */
  while (rx_count < CAN_RX_FIFO0_MAX_DRAIN &&
         HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U) {
    FDCAN_RxHeaderTypeDef rx_header = {0};
    /* 按 HAL 最大 DLC 拷贝上限留足 64 字节缓冲，避免异常 DLC 帧越界写栈 */
    uint8_t rx_data[64] = {0};

    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, rx_data) !=
        HAL_OK) {
      /* 若读空或状态错误提前退出，清掉软件非致命 FIFO_EMPTY 避免误入 ErrorCallback */
      if ((hfdcan->ErrorCode & HAL_FDCAN_ERROR_FIFO_EMPTY) != 0U)
        hfdcan->ErrorCode &= ~HAL_FDCAN_ERROR_FIFO_EMPTY;
      break;
    }

    rx_count++;
    CAN_DispatchRxFrame(hfdcan, &rx_header, rx_data);
  }

  CAN_Record_Rx_Frames_FromISR(hfdcan, rx_count, rx_lost);
}

void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan,
                                   uint32_t ErrorStatusITs) {
  CAN_Handle_ErrorStatus_FromISR(hfdcan, ErrorStatusITs);
}

void HAL_FDCAN_ErrorCallback(FDCAN_HandleTypeDef *hfdcan) {
  CAN_Handle_Error_FromISR(hfdcan);
}
