#include "rs485_modbus_test.h"

extern UART_HandleTypeDef huart3;

volatile RS485_ModbusStatus_t g_rs485_modbus_status = RS485_MODBUS_STATUS_IDLE;
volatile uint32_t g_rs485_modbus_ok_count = 0;
volatile uint32_t g_rs485_modbus_error_count = 0;
volatile uint16_t g_rs485_modbus_last_value = 0;
volatile uint8_t g_rs485_modbus_last_exception = 0;
volatile uint8_t g_rs485_modbus_last_rx_len = 0;
volatile uint8_t g_rs485_modbus_last_function = 0;
volatile uint16_t g_rs485_modbus_last_addr = 0;
volatile uint32_t g_rs485_modbus_rx_count = 0;
volatile uint32_t g_rs485_modbus_tx_count = 0;
volatile uint8_t g_rs485_modbus_last_rx_data[RS485_ECHO_RX_BUF_SIZE] = {0};
volatile uint16_t Reg[RS485_MODBUS_REG_COUNT] = {0};

static uint32_t s_last_poll_tick = 0;

/* 保存最近一次接收到的原始数据，供上位机调试寄存器查看。
 * rx_buf: 接收缓冲区指针
 * rx_len: 实际接收到的字节数
 */
static void RS485_SaveRxDebug(const uint8_t *rx_buf, uint8_t rx_len)
{
  g_rs485_modbus_last_rx_len = rx_len;
  for (uint16_t i = 0; i < sizeof(g_rs485_modbus_last_rx_data); i++)
  {
    if (i < rx_len)
    {
      g_rs485_modbus_last_rx_data[i] = rx_buf[i];
    }
    else
    {
      g_rs485_modbus_last_rx_data[i] = 0;
    }
  }
}

/* 切换到接收模式，RS485_DE 拉低后使能收发器接收方向。 */
static void RS485_SetRxMode(void)
{
  HAL_GPIO_WritePin(RS485_DE_GPIO_Port, RS485_DE_Pin, GPIO_PIN_RESET);
}

/* 切换到发送模式，RS485_DE 拉高后使能收发器发送方向。 */
static void RS485_SetTxMode(void)
{
  HAL_GPIO_WritePin(RS485_DE_GPIO_Port, RS485_DE_Pin, GPIO_PIN_SET);
}

/* 通过 USART3 发送一帧 RS485 数据。
 * tx_buf: 待发送数据帧
 * tx_len: 数据长度，单位字节
 * 返回值: HAL_OK 表示发送成功，其他值表示发送失败
 */
static HAL_StatusTypeDef RS485_SendFrame(const uint8_t *tx_buf, uint16_t tx_len)
{
  HAL_StatusTypeDef status;

  HAL_Delay(RS485_MODBUS_RESPONSE_DELAY_MS);
  RS485_SetTxMode();
  HAL_Delay(1);
  status = HAL_UART_Transmit(&huart3, (uint8_t *)tx_buf, tx_len, 100U);
  while (__HAL_UART_GET_FLAG(&huart3, UART_FLAG_TC) == RESET)
  {
  }
  RS485_SetRxMode();

  if (status == HAL_OK)
  {
    g_rs485_modbus_tx_count++;
  }

  return status;
}

/* 计算 Modbus RTU 的 CRC16 校验值。
 * data: 待校验的数据
 * len: 参与计算的字节数
 */
static uint16_t Modbus_Crc16(const uint8_t *data, uint16_t len)
{
  uint16_t crc = 0xFFFFU;

  for (uint16_t i = 0; i < len; i++)
  {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8U; bit++)
    {
      if ((crc & 0x0001U) != 0U)
      {
        crc = (uint16_t)((crc >> 1U) ^ 0xA001U);
      }
      else
      {
        crc >>= 1U;
      }
    }
  }

  return crc;
}

/* 清空 USART3 接收缓冲区和部分错误标志，避免旧数据干扰本次通信。 */
static void UART3_ClearRx(void)
{
  while (__HAL_UART_GET_FLAG(&huart3, UART_FLAG_RXNE) != RESET)
  {
    (void)READ_REG(huart3.Instance->RDR);
  }

  __HAL_UART_CLEAR_FLAG(&huart3, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_FEF | UART_CLEAR_PEF);
}

/* 接收一帧 Modbus 请求报文。
 * rx_buf: 接收缓冲区
 * rx_buf_size: 缓冲区最大长度
 * 返回值: 实际接收到的字节数，0 表示超时或失败
 */
static uint8_t RS485_ReceiveModbusRequest(uint8_t *rx_buf, uint16_t rx_buf_size)
{
  uint8_t rx_len = 0;
  uint8_t function_code;
  uint8_t byte_count;
  uint16_t total_len;

  if (rx_buf_size < 8U)
  {
    return 0;
  }

  if (HAL_UART_Receive(&huart3, &rx_buf[0], 2U, RS485_MODBUS_FIRST_BYTE_TIMEOUT_MS) != HAL_OK)
  {
    return 0;
  }
  rx_len = 2U;
  function_code = rx_buf[1];

  switch (function_code)
  {
    case 0x03U:
    case 0x04U:
    case 0x06U:
      total_len = 8U;
      break;

    case 0x10U:
      if (rx_buf_size < 9U)
      {
        return 0;
      }
      if (HAL_UART_Receive(&huart3, &rx_buf[rx_len], 5U, RS485_MODBUS_INTER_BYTE_TIMEOUT_MS) != HAL_OK)
      {
        return rx_len;
      }
      rx_len += 5U;
      byte_count = rx_buf[6];
      total_len = (uint16_t)(9U + byte_count);
      if (total_len > rx_buf_size)
      {
        return rx_len;
      }
      break;

    default:
      total_len = 8U;
      break;
  }

  if (total_len > rx_len)
  {
    if (HAL_UART_Receive(&huart3, &rx_buf[rx_len], (uint16_t)(total_len - rx_len), RS485_MODBUS_INTER_BYTE_TIMEOUT_MS) != HAL_OK)
    {
      return rx_len;
    }
    rx_len = (uint8_t)total_len;
  }

  return rx_len;
}

/* 按字节接收一帧数据，适合调试回显或不定长报文。
 * rx_buf: 接收缓冲区
 * rx_buf_size: 缓冲区大小
 * first_byte_timeout_ms: 首字节等待超时
 * inter_byte_timeout_ms: 字节间超时
 */
static uint8_t RS485_ReceiveFrame(uint8_t *rx_buf, uint8_t rx_buf_size, uint32_t first_byte_timeout_ms,
                                  uint32_t inter_byte_timeout_ms)
{
  uint8_t rx_len = 0;
  uint8_t byte_data = 0;

  if (HAL_UART_Receive(&huart3, &byte_data, 1U, first_byte_timeout_ms) != HAL_OK)
  {
    return 0;
  }

  rx_buf[rx_len++] = byte_data;

  while (rx_len < rx_buf_size)
  {
    if (HAL_UART_Receive(&huart3, &byte_data, 1U, inter_byte_timeout_ms) != HAL_OK)
    {
      break;
    }
    rx_buf[rx_len++] = byte_data;
  }

  return rx_len;
}

/* 主站轮询从站保持寄存器，用于测试链路是否正常。
 * slave_id: 从站地址
 * start_addr: 起始寄存器地址
 * reg_count: 读取寄存器数量
 * first_value: 返回首个寄存器值，便于快速查看结果
 */
static RS485_ModbusStatus_t RS485_ModbusReadHoldingRegister(uint8_t slave_id, uint16_t start_addr,
                                                             uint16_t reg_count, uint16_t *first_value)
{
  uint8_t tx_buf[8];
  uint8_t rx_buf[16];
  uint16_t crc;
  uint8_t rx_len;

  tx_buf[0] = slave_id;
  tx_buf[1] = 0x03U;
  tx_buf[2] = (uint8_t)(start_addr >> 8U);
  tx_buf[3] = (uint8_t)(start_addr & 0xFFU);
  tx_buf[4] = (uint8_t)(reg_count >> 8U);
  tx_buf[5] = (uint8_t)(reg_count & 0xFFU);
  crc = Modbus_Crc16(tx_buf, 6U);
  tx_buf[6] = (uint8_t)(crc & 0xFFU);
  tx_buf[7] = (uint8_t)(crc >> 8U);

  UART3_ClearRx();
  if (RS485_SendFrame(tx_buf, sizeof(tx_buf)) != HAL_OK)
  {
    return RS485_MODBUS_STATUS_TX_ERROR;
  }

  rx_len = RS485_ReceiveFrame(rx_buf, sizeof(rx_buf), 200U, 20U);
  g_rs485_modbus_last_rx_len = rx_len;

  if (rx_len == 0U)
  {
    return RS485_MODBUS_STATUS_RX_TIMEOUT;
  }

  if ((rx_len >= 5U) && (rx_buf[0] == slave_id) && (rx_buf[1] == (0x03U | 0x80U)))
  {
    crc = Modbus_Crc16(rx_buf, (uint16_t)(rx_len - 2U));
    if ((((uint16_t)rx_buf[rx_len - 1U] << 8U) | rx_buf[rx_len - 2U]) != crc)
    {
      return RS485_MODBUS_STATUS_CRC_ERROR;
    }

    g_rs485_modbus_last_exception = rx_buf[2];
    return RS485_MODBUS_STATUS_EXCEPTION;
  }

  if ((rx_len < 7U) || (rx_buf[0] != slave_id) || (rx_buf[1] != 0x03U) || (rx_buf[2] != (uint8_t)(reg_count * 2U)))
  {
    return RS485_MODBUS_STATUS_FRAME_ERROR;
  }

  crc = Modbus_Crc16(rx_buf, (uint16_t)(rx_len - 2U));
  if ((((uint16_t)rx_buf[rx_len - 1U] << 8U) | rx_buf[rx_len - 2U]) != crc)
  {
    return RS485_MODBUS_STATUS_CRC_ERROR;
  }

  *first_value = ((uint16_t)rx_buf[3] << 8U) | rx_buf[4];
  return RS485_MODBUS_STATUS_OK;
}

/* 在数据帧尾部追加 Modbus CRC16 校验值。
 * buf: 数据帧缓冲区
 * len_without_crc: 不含 CRC 的数据长度
 * 返回值: 追加 CRC 后的总长度
 */
static uint8_t Modbus_AppendCrc(uint8_t *buf, uint8_t len_without_crc)
{
  uint16_t crc = Modbus_Crc16(buf, len_without_crc);

  buf[len_without_crc] = (uint8_t)(crc & 0xFFU);
  buf[len_without_crc + 1U] = (uint8_t)(crc >> 8U);

  return (uint8_t)(len_without_crc + 2U);
}

/* 发送 Modbus 异常响应。
 * slave_id: 从站地址
 * function_code: 原始功能码
 * exception_code: 异常码，例如 0x01 功能码非法、0x02 地址非法、0x03 数据非法
 */
static RS485_ModbusStatus_t RS485_SendException(uint8_t slave_id, uint8_t function_code, uint8_t exception_code)
{
  uint8_t tx_buf[5];
  uint8_t tx_len;

  tx_buf[0] = slave_id;
  tx_buf[1] = function_code | 0x80U;
  tx_buf[2] = exception_code;
  tx_len = Modbus_AppendCrc(tx_buf, 3U);
  g_rs485_modbus_last_exception = exception_code;

  if (RS485_SendFrame(tx_buf, tx_len) != HAL_OK)
  {
    return RS485_MODBUS_STATUS_TX_ERROR;
  }

  return RS485_MODBUS_STATUS_EXCEPTION;
}

/* 处理 0x03 功能码：读取保持寄存器。 */
static RS485_ModbusStatus_t RS485_HandleReadHoldingRegs(const uint8_t *rx_buf, uint8_t rx_len)
{
  uint8_t tx_buf[256];
  uint8_t tx_len;
  uint16_t start_addr;
  uint16_t reg_count;

  if (rx_len != 8U)
  {
    return RS485_MODBUS_STATUS_FRAME_ERROR;
  }

  start_addr = ((uint16_t)rx_buf[2] << 8U) | rx_buf[3];
  reg_count = ((uint16_t)rx_buf[4] << 8U) | rx_buf[5];
  g_rs485_modbus_last_addr = start_addr;

  if ((reg_count == 0U) || (reg_count > RS485_MODBUS_REG_COUNT))
  {
    return RS485_SendException(rx_buf[0], rx_buf[1], 0x03U);
  }

  if ((start_addr >= RS485_MODBUS_REG_COUNT) || ((start_addr + reg_count) > RS485_MODBUS_REG_COUNT))
  {
    return RS485_SendException(rx_buf[0], rx_buf[1], 0x02U);
  }

  tx_buf[0] = rx_buf[0];
  tx_buf[1] = rx_buf[1];
  tx_buf[2] = (uint8_t)(reg_count * 2U);
  tx_len = 3U;

  for (uint16_t i = 0; i < reg_count; i++)
  {
    uint16_t value = Reg[start_addr + i];
    tx_buf[tx_len++] = (uint8_t)(value >> 8U);
    tx_buf[tx_len++] = (uint8_t)(value & 0xFFU);
  }

  tx_len = Modbus_AppendCrc(tx_buf, tx_len);
  if (RS485_SendFrame(tx_buf, tx_len) != HAL_OK)
  {
    return RS485_MODBUS_STATUS_TX_ERROR;
  }

  g_rs485_modbus_last_value = Reg[start_addr];
  return RS485_MODBUS_STATUS_OK;
}

/* 处理 0x04 功能码：读取输入寄存器。
 * 当前工程将输入寄存器与保持寄存器共用一张 Reg 表。
 */
static RS485_ModbusStatus_t RS485_HandleReadInputRegs(const uint8_t *rx_buf, uint8_t rx_len)
{
  return RS485_HandleReadHoldingRegs(rx_buf, rx_len);
}

/* 处理 0x06 功能码：写单个寄存器。 */
static RS485_ModbusStatus_t RS485_HandleWriteSingleReg(const uint8_t *rx_buf, uint8_t rx_len)
{
  uint8_t tx_buf[8];
  uint16_t reg_addr;
  uint16_t value;

  if (rx_len != 8U)
  {
    return RS485_MODBUS_STATUS_FRAME_ERROR;
  }

  reg_addr = ((uint16_t)rx_buf[2] << 8U) | rx_buf[3];
  value = ((uint16_t)rx_buf[4] << 8U) | rx_buf[5];
  g_rs485_modbus_last_addr = reg_addr;

  if (reg_addr >= RS485_MODBUS_REG_COUNT)
  {
    return RS485_SendException(rx_buf[0], rx_buf[1], 0x02U);
  }

  Reg[reg_addr] = value;
  g_rs485_modbus_last_value = value;

  for (uint8_t i = 0; i < sizeof(tx_buf); i++)
  {
    tx_buf[i] = rx_buf[i];
  }

  if (RS485_SendFrame(tx_buf, sizeof(tx_buf)) != HAL_OK)
  {
    return RS485_MODBUS_STATUS_TX_ERROR;
  }

  return RS485_MODBUS_STATUS_OK;
}

/* 处理 0x10 功能码：写多个寄存器。 */
static RS485_ModbusStatus_t RS485_HandleWriteMultipleRegs(const uint8_t *rx_buf, uint8_t rx_len)
{
  uint8_t tx_buf[8];
  uint16_t start_addr;
  uint16_t reg_count;
  uint8_t byte_count;

  if (rx_len < 11U)
  {
    return RS485_MODBUS_STATUS_FRAME_ERROR;
  }

  start_addr = ((uint16_t)rx_buf[2] << 8U) | rx_buf[3];
  reg_count = ((uint16_t)rx_buf[4] << 8U) | rx_buf[5];
  byte_count = rx_buf[6];
  g_rs485_modbus_last_addr = start_addr;

  if ((reg_count == 0U) || (byte_count != (uint8_t)(reg_count * 2U)))
  {
    return RS485_SendException(rx_buf[0], rx_buf[1], 0x03U);
  }

  if ((start_addr >= RS485_MODBUS_REG_COUNT) || ((start_addr + reg_count) > RS485_MODBUS_REG_COUNT))
  {
    return RS485_SendException(rx_buf[0], rx_buf[1], 0x02U);
  }

  for (uint16_t i = 0; i < reg_count; i++)
  {
    Reg[start_addr + i] = ((uint16_t)rx_buf[7U + i * 2U] << 8U) | rx_buf[8U + i * 2U];
  }
  g_rs485_modbus_last_value = Reg[start_addr];

  tx_buf[0] = rx_buf[0];
  tx_buf[1] = rx_buf[1];
  tx_buf[2] = rx_buf[2];
  tx_buf[3] = rx_buf[3];
  tx_buf[4] = rx_buf[4];
  tx_buf[5] = rx_buf[5];
  (void)Modbus_AppendCrc(tx_buf, 6U);

  if (RS485_SendFrame(tx_buf, sizeof(tx_buf)) != HAL_OK)
  {
    return RS485_MODBUS_STATUS_TX_ERROR;
  }

  return RS485_MODBUS_STATUS_OK;
}

void RS485_ModbusTest_Init(void)
{
  for (uint8_t i = 0; i < RS485_MODBUS_REG_COUNT; i++)
  {
    Reg[i] = 0U;
  }

  RS485_SetRxMode();
  UART3_ClearRx();
  s_last_poll_tick = HAL_GetTick() - RS485_MODBUS_POLL_PERIOD_MS;
}

void RS485_ModbusTest_Task(void)
{
  uint16_t value = 0;
  RS485_ModbusStatus_t status;

  if ((HAL_GetTick() - s_last_poll_tick) < RS485_MODBUS_POLL_PERIOD_MS)
  {
    return;
  }
  s_last_poll_tick = HAL_GetTick();

  status = RS485_ModbusReadHoldingRegister(RS485_MODBUS_SLAVE_ID,
                                           RS485_MODBUS_READ_START_ADDR,
                                           RS485_MODBUS_READ_REG_COUNT,
                                           &value);
  g_rs485_modbus_status = status;

  if (status == RS485_MODBUS_STATUS_OK)
  {
    g_rs485_modbus_last_value = value;
    g_rs485_modbus_ok_count++;
  }
  else
  {
    g_rs485_modbus_error_count++;
  }
}

void RS485_ModbusSlave_Task(void)
{
  uint8_t rx_buf[RS485_MODBUS_RX_BUF_SIZE];
  uint8_t rx_len;
  uint16_t crc_calc;
  uint16_t crc_recv;
  RS485_ModbusStatus_t status;

  rx_len = RS485_ReceiveModbusRequest(rx_buf, sizeof(rx_buf));
  if (rx_len == 0U)
  {
    return;
  }

  g_rs485_modbus_rx_count++;
  RS485_SaveRxDebug(rx_buf, rx_len);

  if (rx_len < 4U)
  {
    g_rs485_modbus_status = RS485_MODBUS_STATUS_FRAME_ERROR;
    g_rs485_modbus_error_count++;
    return;
  }

  if ((rx_buf[0] != RS485_MODBUS_SLAVE_ID) && (rx_buf[0] != 0U))
  {
    return;
  }

  crc_calc = Modbus_Crc16(rx_buf, (uint16_t)(rx_len - 2U));
  crc_recv = ((uint16_t)rx_buf[rx_len - 1U] << 8U) | rx_buf[rx_len - 2U];
  if (crc_calc != crc_recv)
  {
    g_rs485_modbus_status = RS485_MODBUS_STATUS_CRC_ERROR;
    g_rs485_modbus_error_count++;
    return;
  }

  g_rs485_modbus_last_function = rx_buf[1];

  switch (rx_buf[1])
  {
    case 0x03U:
      status = RS485_HandleReadHoldingRegs(rx_buf, rx_len);
      break;

    case 0x04U:
      status = RS485_HandleReadInputRegs(rx_buf, rx_len);
      break;

    case 0x06U:
      status = RS485_HandleWriteSingleReg(rx_buf, rx_len);
      break;

    case 0x10U:
      status = RS485_HandleWriteMultipleRegs(rx_buf, rx_len);
      break;

    default:
      status = RS485_SendException(rx_buf[0], rx_buf[1], 0x01U);
      break;
  }

  g_rs485_modbus_status = status;
  if (status == RS485_MODBUS_STATUS_OK)
  {
    g_rs485_modbus_ok_count++;
  }
  else
  {
    g_rs485_modbus_error_count++;
  }
}

void RS485_Echo_Task(void)
{
  uint8_t rx_buf[RS485_ECHO_RX_BUF_SIZE];
  uint8_t rx_len;

  rx_len = RS485_ReceiveFrame(rx_buf, sizeof(rx_buf), 10U, RS485_ECHO_INTER_BYTE_TIMEOUT_MS);
  if (rx_len == 0U)
  {
    return;
  }

  g_rs485_modbus_rx_count++;
  RS485_SaveRxDebug(rx_buf, rx_len);

  if (RS485_SendFrame(rx_buf, rx_len) == HAL_OK)
  {
    g_rs485_modbus_status = RS485_MODBUS_STATUS_OK;
    g_rs485_modbus_ok_count++;
  }
  else
  {
    g_rs485_modbus_status = RS485_MODBUS_STATUS_TX_ERROR;
    g_rs485_modbus_error_count++;
  }
}

void RS485_EchoOneByte_Task(void)
{
  uint8_t rx_byte = 0;

  if (HAL_UART_Receive(&huart3, &rx_byte, 1U, 10U) != HAL_OK)
  {
    return;
  }

  g_rs485_modbus_rx_count++;
  g_rs485_modbus_last_rx_len = 1U;
  g_rs485_modbus_last_rx_data[0] = rx_byte;
  for (uint8_t i = 1; i < sizeof(g_rs485_modbus_last_rx_data); i++)
  {
    g_rs485_modbus_last_rx_data[i] = 0;
  }

  if (RS485_SendFrame(&rx_byte, 1U) == HAL_OK)
  {
    g_rs485_modbus_status = RS485_MODBUS_STATUS_OK;
    g_rs485_modbus_ok_count++;
  }
  else
  {
    g_rs485_modbus_status = RS485_MODBUS_STATUS_TX_ERROR;
    g_rs485_modbus_error_count++;
  }
}

void RS485_EchoFixed8_Task(void)
{
  uint8_t rx_buf[RS485_ECHO_FIXED_LEN];

  if (HAL_UART_Receive(&huart3, rx_buf, RS485_ECHO_FIXED_LEN, 1000U) != HAL_OK)
  {
    g_rs485_modbus_status = RS485_MODBUS_STATUS_RX_TIMEOUT;
    return;
  }

  g_rs485_modbus_rx_count++;
  RS485_SaveRxDebug(rx_buf, RS485_ECHO_FIXED_LEN);

  if (RS485_SendFrame(rx_buf, RS485_ECHO_FIXED_LEN) == HAL_OK)
  {
    g_rs485_modbus_status = RS485_MODBUS_STATUS_OK;
    g_rs485_modbus_ok_count++;
  }
  else
  {
    g_rs485_modbus_status = RS485_MODBUS_STATUS_TX_ERROR;
    g_rs485_modbus_error_count++;
  }
}
