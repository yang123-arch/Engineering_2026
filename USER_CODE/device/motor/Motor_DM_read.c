//=====================================================================================
//                    Motor_DM_read[达妙寄存器读写（临时工具）]
//
//      协议与用法见 Motor_DM_read.h。
//
//      ops 只有两个：set_value 发读命令（入参是寄存器地址 RID），
//      storage_data 收应答（读应答、写回显、存储应答）。其余为 NULL，框架调用时直接
//      返回 -1：没有 enable，dev->enabled 一直是 0；没有 recover，error_core 判失联
//      也不会拉起电机。
//
//      一次只让一条命令在路上：逐台、逐个寄存器发命令，等应答位被接收中断置上；
//      没等到就重发，重发次数用完记为失败。
//
//      等待方式有两种（dm_wait_ms）：
//        内核已运行  osDelay，发送队列由 CAN_TX_Task 消费
//        内核未运行  HAL_Delay(1) + CAN_TX_Flush()，队列由本驱动手动排空
//=====================================================================================

#include "Motor_DM_read.h"
#include "CAN_Driver.h"
#include "cmsis_os2.h"
#include <math.h>
#include <string.h>

/*===| 读写参数 |===*/
#define DM_READ_TIMEOUT_MS 10U       // 每次读命令等应答的最长时间
#define DM_READ_RETRY_MAX 3U         // 每个寄存器最多发几次
#define DM_READ_DISABLE_WAIT_MS 10U  // 强制失能后，等失能帧发完
#define DM_WRITE_TIMEOUT_MS 10U      // 每次写命令等回显的最长时间
#define DM_WRITE_RETRY_MAX 3U        // 写同一个值，重发幂等
#define DM_SAVE_ACK_TIMEOUT_MS 100U  // 存储应答最长等多久（写 flash 最长 30ms）
#define DM_SAVE_RETRY_MAX 2U         // 存储命令最多发几次（flash 寿命约 1 万次）
#define DM_SAVE_SETTLE_MS 50U        // 存储应答后再等一会儿，给 flash 操作留余量

/**
 * @brief 读取表：寄存器地址与 ok_mask 位一一对应
 */
typedef struct {
  uint8_t rid;
  uint8_t ok_bit;
} dm_read_reg_t;

static const dm_read_reg_t s_dm_read_regs[] = {
    {DM_REG_PMAX, DM_READ_OK_PMAX}, {DM_REG_VMAX, DM_READ_OK_VMAX},
    {DM_REG_TMAX, DM_READ_OK_TMAX}, {DM_REG_ACC, DM_READ_OK_ACC},
    {DM_REG_DEC, DM_READ_OK_DEC},
};
#define DM_READ_REG_NUM (sizeof(s_dm_read_regs) / sizeof(s_dm_read_regs[0]))

DM_MotorRangeParam_t g_dm_range[MOTOR_IDX_MAX];
DM_VMaxTune_t g_dm_vmax_tune[MOTOR_IDX_MAX];

/* Motor_DM_Cap_VMax 第一遍读到的快照，复读后用来确认别的寄存器没被改动 */
static DM_MotorRangeParam_t s_dm_before[MOTOR_IDX_MAX];

static const motor_ops_t s_dm_read_ops; /* 下面定义，写/存函数要比较 ops */

/*===|==================== 等待 / 发送 ====================|===*/

static uint8_t dm_kernel_running(void) {
  return (osKernelGetState() == osKernelRunning) ? 1U : 0U;
}

/**
 * @brief 等 ms 毫秒
 * @note  内核没启动时发送队列没人消费，每毫秒手动排空一轮
 */
static void dm_wait_ms(uint32_t ms) {
  if (dm_kernel_running() != 0U) {
    osDelay(ms);
    return;
  }
  while (ms-- != 0U) {
    CAN_TX_Flush();
    HAL_Delay(1U);
  }
}

/**
 * @brief 发一帧 0x7FF 参数命令（内核没启动时立即排空一次）
 */
static void dm_send(const motor_device_t *dev, uint8_t cmd, uint8_t rid,
                    const float *value) {
  uint8_t data[8] = {(uint8_t)(dev->tx_id & 0xFFU),
                     (uint8_t)(dev->tx_id >> 8),
                     cmd,
                     rid,
                     0U,
                     0U,
                     0U,
                     0U};
  if (value != NULL)
    memcpy(&data[4], value, sizeof(float)); /* D4~D7 小端 */
  CAN_Send_Data(dev->hfdcan, DM_READ_PARAM_CAN_ID, data);
  if (dm_kernel_running() == 0U)
    CAN_TX_Flush();
}

/*===|==================== 寄存器表 ====================|===*/

/**
 * @brief 寄存器地址 -> 读取表项（不在表里返回 NULL）
 */
static const dm_read_reg_t *dm_read_reg_find(uint8_t rid) {
  for (uint32_t k = 0; k < DM_READ_REG_NUM; k++) {
    if (s_dm_read_regs[k].rid == rid)
      return &s_dm_read_regs[k];
  }
  return NULL;
}

/**
 * @brief 寄存器地址 -> 结构体字段
 */
static float *dm_read_field(DM_MotorRangeParam_t *p, uint8_t rid) {
  switch (rid) {
  case DM_REG_ACC:
    return &p->acc;
  case DM_REG_DEC:
    return &p->dec;
  case DM_REG_PMAX:
    return &p->p_max;
  case DM_REG_VMAX:
    return &p->v_max;
  case DM_REG_TMAX:
    return &p->t_max;
  default:
    return NULL;
  }
}

/**
 * @brief 设备 -> 结果槽位
 * @note  结果按 g_motor_devices[] 下标存；设备表有空行时注册序号会和下标
 *        错开，这时对不上就不存（该电机最后记为失败）
 */
static DM_MotorRangeParam_t *dm_read_slot(const motor_device_t *dev) {
  if (dev->index >= g_motor_device_count || dev->index >= MOTOR_IDX_MAX)
    return NULL;
  if (&g_motor_devices[dev->index] != dev)
    return NULL;
  return &g_dm_range[dev->index];
}

/*===|==================== 操作表、probe ====================|===*/

/**
 * @brief set_value：入参是寄存器地址 RID，发一帧读命令（不等应答）
 * @return 0 已发出；-1 不是读取表里的寄存器
 */
static int Motor_DM_Read_Ops_SetValue(motor_device_t *dev, float value) {
  if (value < 0.0f || value > 255.0f)
    return -1;

  uint8_t rid = (uint8_t)value;
  if (dm_read_reg_find(rid) == NULL)
    return -1;

  dm_send(dev, DM_READ_PARAM_CMD, rid, NULL);
  return 0;
}

/**
 * @brief storage_data：应答存进 g_dm_range[设备下标]
 * @note  读应答存值；写应答记回显值并置位；存储应答置位。写/存储应答只在
 *        对应命令正在等的时候才会被采用（发送前已把 ack 位清零）。
 *        格式对不上的帧直接丢掉
 */
static void Motor_DM_Read_Ops_StorageData(motor_device_t *dev,
                                          const uint8_t *data) {
  if (data[0] != (uint8_t)(dev->tx_id & 0xFFU) ||
      data[1] != (uint8_t)(dev->tx_id >> 8))
    return;

  DM_MotorRangeParam_t *p = dm_read_slot(dev);

  switch (data[2]) {
  case DM_READ_PARAM_CMD: {
    dev->data.If_Online = 1U;
    const dm_read_reg_t *reg = dm_read_reg_find(data[3]);
    if (reg == NULL || p == NULL)
      return;
    float *field = dm_read_field(p, reg->rid);
    if (field == NULL)
      return;
    memcpy(field, &data[4], sizeof(float)); /* D4~D7 小端，和本机字节序一致 */
    p->ok_mask |= reg->ok_bit;
    break;
  }
  case DM_WRITE_PARAM_CMD: {
    dev->data.If_Online = 1U;
    if (p == NULL || data[3] != p->wr_rid)
      return;
    float echo;
    memcpy(&echo, &data[4], sizeof(float));
    p->wr_echo = echo; /* 先写值再置位，主线程看到置位时值已经就位 */
    p->ack_mask |= DM_ACK_WRITE;
    break;
  }
  case DM_SAVE_PARAM_CMD:
    dev->data.If_Online = 1U;
    if (p == NULL || data[3] != DM_SAVE_PARAM_SUB)
      return;
    p->ack_mask |= DM_ACK_SAVE;
    break;
  default:
    break;
  }
}

static int Motor_DM_Read_Ops_MatchRx(const motor_device_t *dev,
                                     const uint8_t *data) {
  if (dev == NULL || data == NULL)
    return 0;
  return (data[0] == (uint8_t)(dev->tx_id & 0xFFU) &&
          data[1] == (uint8_t)(dev->tx_id >> 8) &&
          (data[2] == DM_READ_PARAM_CMD || data[2] == DM_WRITE_PARAM_CMD ||
           data[2] == DM_SAVE_PARAM_CMD))
             ? 1
             : 0;
}

static const motor_ops_t s_dm_read_ops = {
    .enable = NULL,
    .disable = NULL,
    .clear = NULL,
    .set_zero = NULL,
    .recover = NULL,
    .storage_data = Motor_DM_Read_Ops_StorageData,
    .set_value = Motor_DM_Read_Ops_SetValue,
    .match_rx = Motor_DM_Read_Ops_MatchRx,
};

static int Motor_DM_Read_Probe(motor_device_t *dev) {
  if (dev->hfdcan == NULL)
    return -1;

  dev->ctx = NULL; /* 结果存在 g_dm_range，不需要私有上下文 */
  dev->channel = 0;
  return 0;
}

motor_driver_t Motor_DM_Read_Driver = {
    .name = "damiao_read",
    .type_id = MOTOR_TYPE_DM_READ,
    .ops = &s_dm_read_ops,
    .probe = Motor_DM_Read_Probe,
    .remove = NULL,
    .next = NULL,
};

int Motor_DM_Read_Register(void) {
  return motor_driver_register(&Motor_DM_Read_Driver);
}

/*===|==================== 读取流程 ====================|===*/

/**
 * @brief 逐台读全部挂本驱动的电机（不失能）
 * @return 全部寄存器都读到的台数
 * @note  每台先把 g_dm_range 整个清零再读，所以读取结果总是最近一遍的
 */
static int dm_read_devices(void) {
  int done = 0;
  for (uint16_t i = 0; i < g_motor_device_count && i < MOTOR_IDX_MAX; i++) {
    motor_device_t *dev = &g_motor_devices[i];
    DM_MotorRangeParam_t *p = &g_dm_range[i];

    if (dev->ops != &s_dm_read_ops)
      continue;

    memset(p, 0, sizeof(*p));
    p->state = DM_READ_BUSY;

    for (uint32_t k = 0; k < DM_READ_REG_NUM; k++) {
      uint8_t bit = s_dm_read_regs[k].ok_bit;

      for (uint32_t n = 0; n < DM_READ_RETRY_MAX && (p->ok_mask & bit) == 0U;
           n++) {
        motor_set_value(dev, (float)s_dm_read_regs[k].rid);
        for (uint32_t t = 0; t < DM_READ_TIMEOUT_MS && (p->ok_mask & bit) == 0U;
             t++)
          dm_wait_ms(1U);
      }
    }

    if (p->ok_mask == DM_READ_OK_ALL) {
      p->state = DM_READ_DONE;
      done++;
    } else {
      p->state = DM_READ_FAIL;
    }
  }

  return done;
}

int Motor_DM_Read_All(void) {
  /* 整机强制失能：motor_disable 不看 enabled 标志，有 disable 操作的驱动
     （凌空等）一定会发失能帧。挂本驱动的达妙没有 disable/enable，
     上电就是失能，也没有人能把它拉起来 */
  for (uint16_t i = 0; i < g_motor_device_count; i++)
    motor_disable(&g_motor_devices[i]);
  dm_wait_ms(DM_READ_DISABLE_WAIT_MS);

  return dm_read_devices();
}

/*===|==================== 写参数 / 存参数 ====================|===*/

/**
 * @brief 检查设备是否可以用本驱动写/存（挂本驱动、有结果槽位）
 */
static DM_MotorRangeParam_t *dm_writable_slot(motor_device_t *dev) {
  if (dev == NULL || dev->ops != &s_dm_read_ops)
    return NULL;
  return dm_read_slot(dev);
}

int Motor_DM_Write_Reg(motor_device_t *dev, uint8_t rid, float value) {
  DM_MotorRangeParam_t *p = dm_writable_slot(dev);
  if (p == NULL || dm_read_reg_find(rid) == NULL || !isfinite(value))
    return -3;

  for (uint32_t n = 0; n < DM_WRITE_RETRY_MAX; n++) {
    p->ack_mask &= (uint8_t)~DM_ACK_WRITE; /* 发送前清掉旧应答 */
    p->wr_rid = rid;
    dm_send(dev, DM_WRITE_PARAM_CMD, rid, &value);

    for (uint32_t t = 0;
         t < DM_WRITE_TIMEOUT_MS && (p->ack_mask & DM_ACK_WRITE) == 0U; t++)
      dm_wait_ms(1U);

    if ((p->ack_mask & DM_ACK_WRITE) != 0U) {
      float echo = p->wr_echo;
      return (memcmp(&echo, &value, sizeof(float)) == 0) ? 0 : -2;
    }
  }
  return -1;
}

int Motor_DM_Save_Params(motor_device_t *dev) {
  DM_MotorRangeParam_t *p = dm_writable_slot(dev);
  if (p == NULL)
    return -3;

  for (uint32_t n = 0; n < DM_SAVE_RETRY_MAX; n++) {
    p->ack_mask &= (uint8_t)~DM_ACK_SAVE;
    dm_send(dev, DM_SAVE_PARAM_CMD, DM_SAVE_PARAM_SUB, NULL);

    for (uint32_t t = 0;
         t < DM_SAVE_ACK_TIMEOUT_MS && (p->ack_mask & DM_ACK_SAVE) == 0U; t++)
      dm_wait_ms(1U);

    if ((p->ack_mask & DM_ACK_SAVE) != 0U) {
      dm_wait_ms(DM_SAVE_SETTLE_MS); /* 给 flash 操作留足时间，再发下一条命令 */
      return 0;
    }
  }
  return -1;
}

/*===|==================== VMAX 上限流程 ====================|===*/

/**
 * @brief 复读核对：VMAX 等于目标值，且两遍都读到的其余寄存器逐位相同
 * @return 1 = 通过
 */
static uint8_t dm_verify(const DM_MotorRangeParam_t *before,
                         const DM_MotorRangeParam_t *after, float cap) {
  if ((after->ok_mask & DM_READ_OK_VMAX) == 0U || after->v_max != cap)
    return 0U;

  uint8_t both = (uint8_t)(before->ok_mask & after->ok_mask);
  if ((both & DM_READ_OK_PMAX) != 0U && before->p_max != after->p_max)
    return 0U;
  if ((both & DM_READ_OK_TMAX) != 0U && before->t_max != after->t_max)
    return 0U;
  if ((both & DM_READ_OK_ACC) != 0U && before->acc != after->acc)
    return 0U;
  if ((both & DM_READ_OK_DEC) != 0U && before->dec != after->dec)
    return 0U;
  return 1U;
}

int Motor_DM_Cap_VMax(float cap) {
  if (!isfinite(cap) || cap < DM_VMAX_CAP_MIN)
    return -1;

  memset(g_dm_vmax_tune, 0, sizeof(g_dm_vmax_tune));

  /* 1. 强制失能整机 + 第一遍读 */
  (void)Motor_DM_Read_All();

  /* 2. 逐台：超过上限的写成 cap，写成功后存储 */
  uint8_t any_written = 0U;
  for (uint16_t i = 0; i < g_motor_device_count && i < MOTOR_IDX_MAX; i++) {
    motor_device_t *dev = &g_motor_devices[i];
    if (dev->ops != &s_dm_read_ops)
      continue;

    DM_MotorRangeParam_t *p = &g_dm_range[i];
    DM_VMaxTune_t *t = &g_dm_vmax_tune[i];
    s_dm_before[i] = *p;

    if ((p->ok_mask & DM_READ_OK_VMAX) == 0U) {
      t->result = DM_TUNE_OFFLINE;
      continue;
    }
    t->v_max_before = p->v_max;
    if (!(p->v_max > cap)) {
      t->result = DM_TUNE_SKIP;
      continue;
    }
    if (Motor_DM_Write_Reg(dev, DM_REG_VMAX, cap) != 0) {
      t->result = DM_TUNE_WRITE_FAIL;
      continue;
    }
    if (Motor_DM_Save_Params(dev) != 0) {
      t->result = DM_TUNE_SAVE_FAIL;
      continue;
    }
    t->result = DM_TUNE_OK; /* 暂记，下面复读核对不过会改成 VERIFY_FAIL */
    any_written = 1U;
  }

  /* 3. 再读一遍核对（不重复失能） */
  if (any_written != 0U)
    (void)dm_read_devices();

  int failed = 0;
  for (uint16_t i = 0; i < g_motor_device_count && i < MOTOR_IDX_MAX; i++) {
    DM_VMaxTune_t *t = &g_dm_vmax_tune[i];

    if (t->result == DM_TUNE_OK) {
      t->v_max_after = g_dm_range[i].v_max;
      if (dm_verify(&s_dm_before[i], &g_dm_range[i], cap) == 0U)
        t->result = DM_TUNE_VERIFY_FAIL;
    }
    if (t->result == DM_TUNE_WRITE_FAIL || t->result == DM_TUNE_SAVE_FAIL ||
        t->result == DM_TUNE_VERIFY_FAIL)
      failed++;
  }

  return failed;
}
