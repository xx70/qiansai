#ifndef __APP_CONTROL_H
#define __APP_CONTROL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "rs485_modbus_test.h"

typedef enum
{
  APP_AXIS_X = 0,
  APP_AXIS_R = 1,
  APP_AXIS_Z = 2,
  APP_AXIS_COUNT = 3
} AppAxisId_t;

typedef struct
{
  uint8_t left_limit_sensor;
  uint8_t right_limit_sensor;
  uint8_t home_sensor;
  uint8_t srv_state;
  uint8_t home_flag;
  uint16_t dac_num;
  int32_t speed_feedback;
  uint16_t dac_voltage;
  uint16_t position;
  int32_t v_speed;
  int32_t target_position;
  int32_t target_speed;
  int32_t direction;
  uint16_t carry_flag;
  uint8_t end_flag;
  uint16_t raw_count;
} AppAxisControl_t;

typedef struct
{
  int32_t bias;
  int32_t last_bias;
  int32_t last_last_bias;
  int32_t target;
  int32_t feedback;
  int32_t filter;
  int32_t out;
} AppPid_t;

extern AppAxisControl_t g_app_axes[APP_AXIS_COUNT];
extern AppPid_t g_app_pid[APP_AXIS_COUNT];

void AppControl_Init(void);
void AppControl_StartAdcDma(void);
void AppControl_Task(void);

void AppControl_UpdateEncoder(AppAxisId_t axis, uint16_t carry, uint16_t count, uint8_t direction);
void AppControl_UpdateAdc(uint16_t adc_avg);

void AppHw_SetServo(AppAxisId_t axis, uint8_t enable);
void AppHw_SetDac(uint16_t x, uint16_t r, uint16_t z);
uint8_t AppHw_ReadHomeSensor(AppAxisId_t axis);
uint8_t AppHw_ReadLeftLimit(AppAxisId_t axis);
uint8_t AppHw_ReadRightLimit(AppAxisId_t axis);
void AppHw_SystemReset(void);
void AppHw_DataStoreTrigger(void);

#ifdef __cplusplus
}
#endif

#endif /* __APP_CONTROL_H */
