#ifndef __RS485_MODBUS_TEST_H
#define __RS485_MODBUS_TEST_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

#define RS485_MODBUS_SLAVE_ID              1U
#define RS485_MODBUS_READ_START_ADDR       0x0000U
#define RS485_MODBUS_READ_REG_COUNT        1U
#define RS485_MODBUS_POLL_PERIOD_MS        1000U
#define RS485_MODBUS_REG_COUNT             100U
#define RS485_MODBUS_DEFAULT_REG_VALUE     0x0012U
#define RS485_MODBUS_RESPONSE_DELAY_MS     10U
#define RS485_MODBUS_FIRST_BYTE_TIMEOUT_MS 10U
#define RS485_MODBUS_INTER_BYTE_TIMEOUT_MS 100U
#define RS485_ECHO_RX_BUF_SIZE             64U
#define RS485_ECHO_INTER_BYTE_TIMEOUT_MS   100U
#define RS485_ECHO_FIXED_LEN               8U
#define RS485_MODBUS_RX_BUF_SIZE           256U

/*
 * Modbus 保持寄存器定义。
 * Reg[100] 与旧工程 C:\Users\sxy\Desktop\bisai\rs485 的寄存器表保持一致，
 * 上位机可通过 03 / 06 / 10 功能码直接读写这些寄存器。
 */
#define REG_ADC_VOLTAGE                   0U   /* Reg[0]  : ADC 换算电压值 */
#define REG_MASS_INTEGER                  1U   /* Reg[1]  : 质量整数值 */
#define REG_X_DAC_OUTPUT                  2U   /* Reg[2]  : X 轴 DAC 输出值 */
#define REG_R_DAC_OUTPUT                  3U   /* Reg[3]  : R 轴 DAC 输出值 */
#define REG_Z_DAC_OUTPUT                  4U   /* Reg[4]  : Z 轴 DAC 输出值 */
#define REG_X_SERVO_ENABLE                8U   /* Reg[8]  : X 轴伺服使能指令 */
#define REG_R_SERVO_ENABLE                9U   /* Reg[9]  : R 轴伺服使能指令 */
#define REG_Z_SERVO_ENABLE                10U  /* Reg[10] : Z 轴伺服使能指令 */
#define REG_Z_ENCODER_CARRY               11U  /* Reg[11] : Z 轴编码器进位 */
#define REG_Z_ENCODER_COUNT               12U  /* Reg[12] : Z 轴编码器当前计数 */
#define REG_Z_TARGET_POSITION             14U  /* Reg[14] : Z 轴目标位置 */
#define REG_R_ENCODER_CARRY               15U  /* Reg[15] : R 轴编码器进位 */
#define REG_R_ENCODER_COUNT               16U  /* Reg[16] : R 轴编码器当前计数 */
#define REG_R_TARGET_ANGLE                18U  /* Reg[18] : R 轴目标角度 */
#define REG_X_ENCODER_CARRY               19U  /* Reg[19] : X 轴编码器进位 */
#define REG_X_ENCODER_COUNT               20U  /* Reg[20] : X 轴编码器当前计数 */
#define REG_X_TARGET_POSITION             22U  /* Reg[22] : X 轴目标位置 */
#define REG_CONTROL_MODE                  23U  /* Reg[23] : 控制模式，0=位置闭环，非 0=直接 DAC/速度模式 */
#define REG_HOME_COMMAND                  27U  /* Reg[27] : 回零指令 */
#define REG_TARGET_FLOW_OR_FEEDBACK       28U  /* Reg[28] : 目标质量/等效流量设定 */
#define REG_AUTO_RUN_COMMAND              29U  /* Reg[29] : 自动运行指令 */
#define REG_AUTO_X_INIT_POSITION          30U  /* Reg[30] : 自动模式 X 初始位置 */
#define REG_AUTO_R_INIT_ANGLE             31U  /* Reg[31] : 自动模式 R 初始角度 */
#define REG_AUTO_Z_INIT_POSITION          32U  /* Reg[32] : 自动模式 Z 初始位置 */
#define REG_R_CURRENT_ANGLE               36U  /* Reg[36] : 当前 R 轴角度 */
#define REG_R_ANGLE_DELTA                 37U  /* Reg[37] : R 轴角度增量 */
#define REG_ADC_AVERAGE_RAW               43U  /* Reg[43] : ADC 平均原始值 */
#define REG_ADC_ZERO_VALUE                44U  /* Reg[44] : ADC 零点值 */
#define REG_X_MAX_DAC_OFFSET              45U  /* Reg[45] : X 轴最大 DAC 偏移/速度限幅 */
#define REG_R_MAX_DAC_OFFSET              46U  /* Reg[46] : R 轴最大 DAC 偏移/速度限幅 */
#define REG_Z_MAX_DAC_OFFSET              47U  /* Reg[47] : Z 轴最大 DAC 偏移/速度限幅 */
#define REG_DATA_STORE_TRIGGER            48U  /* Reg[48] : 数据存储触发 */
#define REG_FLOW_PID_KP                   49U  /* Reg[49] : 流速 PI/PID 的 Kp */
#define REG_FLOW_PID_KI                   50U  /* Reg[50] : 流速 PI/PID 的 Ki */
#define REG_FLOW_PID_KD                   51U  /* Reg[51] : 流速 PI/PID 的 Kd */
#define REG_FLOW_FEEDBACK_X100            52U  /* Reg[52] : 100 倍质量反馈 */
#define REG_USART3_IRQ_CONTROL            53U  /* Reg[53] : USART3 中断开关控制 */
#define REG_SYSTEM_RESET_COMMAND          54U  /* Reg[54] : 系统复位指令 */
#define REG_AUTO_END_DEBUG_CONTROL        56U  /* Reg[56] : 自动结束调试控制 */
#define REG_R_FEEDBACK_FILTER_COEFF       63U  /* Reg[63] : R 轴反馈滤波系数 */
#define REG_FLOW_PID_OUTPUT_DEN           67U  /* Reg[67] : 流速 PID 输出分母 */
#define REG_FLOW_ERROR_LIMIT              68U  /* Reg[68] : 流速误差限幅 */
#define REG_X_DIST_TO_ENCODER_RATIO       70U  /* Reg[70] : X 轴距离到编码器比例 */
#define REG_R_ANGLE_TO_ENCODER_RATIO      71U  /* Reg[71] : R 轴角度到编码器比例 */
#define REG_Z_DIST_TO_ENCODER_RATIO       72U  /* Reg[72] : Z 轴距离到编码器比例 */

#define REG_X_HOME_STOP_DAC               73U  /* Reg[73] : X home stop DAC */
#define REG_R_HOME_STOP_DAC               74U  /* Reg[74] : R home stop DAC */
#define REG_Z_HOME_STOP_DAC               75U  /* Reg[75] : Z home stop DAC */

#define REG_MASS_FEEDBACK_X100            REG_FLOW_FEEDBACK_X100

typedef enum
{
  RS485_MODBUS_STATUS_IDLE = 0,
  RS485_MODBUS_STATUS_OK,
  RS485_MODBUS_STATUS_TX_ERROR,
  RS485_MODBUS_STATUS_RX_TIMEOUT,
  RS485_MODBUS_STATUS_FRAME_ERROR,
  RS485_MODBUS_STATUS_CRC_ERROR,
  RS485_MODBUS_STATUS_EXCEPTION
} RS485_ModbusStatus_t;

extern volatile RS485_ModbusStatus_t g_rs485_modbus_status;
extern volatile uint32_t g_rs485_modbus_ok_count;
extern volatile uint32_t g_rs485_modbus_error_count;
extern volatile uint16_t g_rs485_modbus_last_value;
extern volatile uint8_t g_rs485_modbus_last_exception;
extern volatile uint8_t g_rs485_modbus_last_rx_len;
extern volatile uint8_t g_rs485_modbus_last_function;
extern volatile uint16_t g_rs485_modbus_last_addr;
extern volatile uint32_t g_rs485_modbus_rx_count;
extern volatile uint32_t g_rs485_modbus_tx_count;
extern volatile uint8_t g_rs485_modbus_last_rx_data[RS485_ECHO_RX_BUF_SIZE];
extern volatile uint16_t Reg[RS485_MODBUS_REG_COUNT];

void RS485_ModbusTest_Init(void);
void RS485_ModbusTest_Task(void);
void RS485_ModbusSlave_Task(void);
void RS485_Echo_Task(void);
void RS485_EchoOneByte_Task(void);
void RS485_EchoFixed8_Task(void);

#ifdef __cplusplus
}
#endif

#endif /* __RS485_MODBUS_TEST_H */
