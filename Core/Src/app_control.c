#include "app_control.h"
#include "adc.h"
#include "tim.h"

#include <math.h>

extern DAC_HandleTypeDef hdac1;
extern DAC_HandleTypeDef hdac2;

/*
 * Control pipeline
 * 1. Refresh encoder, ADC mass feedback, and limit/home inputs.
 * 2. Process one-shot commands such as system reset and delayed auto-stop.
 * 3. Apply servo enable/disable rules. During homing, a homed axis is forced off.
 * 4. If Reg[27] homing is active, each axis runs its own homing sequence and
 *    normal/auto motion is skipped.
 * 5. Position or direct-DAC mode writes base outputs.
 * 6. Auto mode, when Reg[29] is set, first moves X/R/Z to Reg[30]/[31]/[32],
 *    then uses mass feedback Reg[52] against target Reg[28] to increase R angle.
 *    X/Z follow R by the same geometry used in the reference rs485 project.
 */

#define APP_DAC_CENTER              2048
#define APP_DAC_MIN                 0
#define APP_DAC_MAX                 4095
#define APP_DEFAULT_R_START_ANGLE   125
#define APP_DEFAULT_X_INIT_POS      160
#define APP_DEFAULT_Z_INIT_POS      70
#define APP_X_HOME_CARRY            101U
#define APP_R_HOME_CARRY            2U
#define APP_Z_HOME_CARRY            101U
#define APP_X_HOME_DAC              1848U
#define APP_R_HOME_DAC              1548U
#define APP_Z_HOME_DAC              1748U
#define APP_X_HOME_TARGET_POS       100U
#define APP_R_HOME_TARGET_ANGLE     90U
#define APP_Z_HOME_TARGET_POS       100U
#define APP_GEOMETRY_D              142.76f
#define APP_DEG_TO_RAD              0.0174532925f
#define APP_GEOMETRY_PHI            0.2831f
#define APP_R_FLOW_POLARITY         (1L)
#define APP_ADC_SAMPLE_COUNT        80U
#define APP_ADC_UPDATE_PERIOD_MS    10U
#define APP_AUTO_X_READY_TOL_COUNT  1000L
#define APP_AUTO_R_READY_TOL_COUNT  4000L
#define APP_AUTO_Z_READY_TOL_COUNT  2000L

AppAxisControl_t g_app_axes[APP_AXIS_COUNT];
AppPid_t g_app_pid[APP_AXIS_COUNT];

static int32_t s_r_angle_count;
static int32_t s_x_distance_count;
static int32_t s_z_distance_count;
static int32_t s_r_angle_increase;
static int32_t s_x_distance_increase;
static int32_t s_z_distance_increase;
static uint8_t s_end_delay_active;
static uint32_t s_end_delay_tick;
static uint16_t s_encoder_last_count[APP_AXIS_COUNT];
static int32_t s_encoder_abs_count[APP_AXIS_COUNT];
static uint8_t s_encoder_inited[APP_AXIS_COUNT];
static uint16_t s_adc_samples[APP_ADC_SAMPLE_COUNT];
static uint8_t s_adc_dma_started;
static uint32_t s_last_adc_update_tick;
static uint8_t s_last_home_command;
static uint8_t s_last_auto_run_command;
static uint8_t s_auto_initial_reached;

/* Local helpers are grouped by the order they are used in AppControl_Task(). */
static void app_refresh_encoder_inputs(void);
static void app_sync_encoder_axis(AppAxisId_t axis, TIM_HandleTypeDef *htim, uint16_t reg_index);
static void app_reset_runtime_state(void);
static void app_update_adc_from_dma(void);

/* Maintain a signed 32-bit encoder position from a 16-bit hardware timer. */
static void app_sync_encoder_axis(AppAxisId_t axis, TIM_HandleTypeDef *htim, uint16_t reg_index)
{
  uint16_t curr = (uint16_t)__HAL_TIM_GET_COUNTER(htim);
  int32_t diff;

  if (s_encoder_inited[axis] == 0U)
  {
    s_encoder_inited[axis] = 1U;
    s_encoder_last_count[axis] = curr;
    s_encoder_abs_count[axis] = ((int32_t)g_app_axes[axis].carry_flag * 65536L) + curr;
    Reg[reg_index] = g_app_axes[axis].carry_flag;
    AppControl_UpdateEncoder(axis, g_app_axes[axis].carry_flag, curr, (__HAL_TIM_IS_TIM_COUNTING_DOWN(htim) != 0U) ? 1U : 0U);
    return;
  }

  diff = (int32_t)curr - (int32_t)s_encoder_last_count[axis];
  if (diff > 32767L)
  {
    diff -= 65536L;
  }
  else if (diff < -32768L)
  {
    diff += 65536L;
  }

  s_encoder_abs_count[axis] += diff;
  s_encoder_last_count[axis] = curr;
  g_app_axes[axis].carry_flag = (uint16_t)(s_encoder_abs_count[axis] >> 16);
  AppControl_UpdateEncoder(axis, g_app_axes[axis].carry_flag, curr, (diff < 0) ? 1U : 0U);
  Reg[reg_index] = g_app_axes[axis].carry_flag;
}

/* Clamp a requested DAC value into the 12-bit DAC range. */
static uint16_t clamp_dac(int32_t value)
{
  if (value < APP_DAC_MIN)
  {
    return APP_DAC_MIN;
  }
  if (value > APP_DAC_MAX)
  {
    return APP_DAC_MAX;
  }
  return (uint16_t)value;
}

/* Treat a Modbus register as a signed 16-bit command, used by Reg[37]. */
static int32_t reg_s(uint16_t index)
{
  return (int16_t)Reg[index];
}

/* Allow a writable register to fall back to a safe default when it is zero. */
static uint16_t nonzero_reg(uint16_t index, uint16_t fallback)
{
  return (Reg[index] == 0U) ? fallback : Reg[index];
}

/* Stop value used after one axis has reached home. Default is DAC center. */
static uint16_t app_home_stop_dac(AppAxisId_t axis)
{
  uint16_t value = APP_DAC_CENTER;

  if (axis == APP_AXIS_X)
  {
    value = nonzero_reg(REG_X_HOME_STOP_DAC, APP_DAC_CENTER);
  }
  else if (axis == APP_AXIS_R)
  {
    value = nonzero_reg(REG_R_HOME_STOP_DAC, APP_DAC_CENTER);
  }
  else if (axis == APP_AXIS_Z)
  {
    value = nonzero_reg(REG_Z_HOME_STOP_DAC, APP_DAC_CENTER);
  }

  return clamp_dac(value);
}

/* Power-on defaults, also documenting the register contract used by the UI. */
static void app_set_default_regs(void)
{
  Reg[REG_X_DAC_OUTPUT] = APP_DAC_CENTER;
  Reg[REG_R_DAC_OUTPUT] = APP_DAC_CENTER;
  Reg[REG_Z_DAC_OUTPUT] = APP_DAC_CENTER;

  Reg[REG_X_SERVO_ENABLE] = 0U;
  Reg[REG_R_SERVO_ENABLE] = 0U;
  Reg[REG_Z_SERVO_ENABLE] = 0U;

  Reg[REG_X_DIST_TO_ENCODER_RATIO] = 1000U;
  Reg[REG_R_ANGLE_TO_ENCODER_RATIO] = 4000U;
  Reg[REG_Z_DIST_TO_ENCODER_RATIO] = 2000U;

  Reg[REG_FLOW_ERROR_LIMIT] = 500U;
  Reg[REG_FLOW_PID_OUTPUT_DEN] = 100U;
  Reg[REG_R_FEEDBACK_FILTER_COEFF] = 0U;

  Reg[REG_FLOW_PID_KP] = 10U;
  Reg[REG_FLOW_PID_KI] = 120U;
  Reg[REG_FLOW_PID_KD] = 0U;

  Reg[REG_X_MAX_DAC_OFFSET] = 100U;
  Reg[REG_R_MAX_DAC_OFFSET] = 120U;
  Reg[REG_Z_MAX_DAC_OFFSET] = 150U;

  Reg[REG_Z_TARGET_POSITION] = 100U;
  Reg[REG_R_TARGET_ANGLE] = 90U;
  Reg[REG_X_TARGET_POSITION] = 100U;

  Reg[REG_Z_ENCODER_CARRY] = APP_Z_HOME_CARRY;
  Reg[REG_R_ENCODER_CARRY] = APP_R_HOME_CARRY;
  Reg[REG_X_ENCODER_CARRY] = APP_X_HOME_CARRY;

  Reg[REG_AUTO_X_INIT_POSITION] = APP_DEFAULT_X_INIT_POS;
  Reg[REG_AUTO_R_INIT_ANGLE] = APP_DEFAULT_R_START_ANGLE;
  Reg[REG_AUTO_Z_INIT_POSITION] = APP_DEFAULT_Z_INIT_POS;

  Reg[REG_X_HOME_STOP_DAC] = APP_DAC_CENTER;
  Reg[REG_R_HOME_STOP_DAC] = APP_DAC_CENTER;
  Reg[REG_Z_HOME_STOP_DAC] = APP_DAC_CENTER;

  Reg[REG_HOME_COMMAND] = 0U;
  Reg[REG_TARGET_FLOW_OR_FEEDBACK] = 0U;
  Reg[REG_MASS_FEEDBACK_X100] = 0U;
  Reg[REG_FLOW_FEEDBACK_X100] = 0U;
  Reg[REG_AUTO_RUN_COMMAND] = 0U;
  Reg[REG_R_ANGLE_DELTA] = 0U;
  Reg[REG_DATA_STORE_TRIGGER] = 0U;
  Reg[REG_SYSTEM_RESET_COMMAND] = 0U;
  Reg[REG_AUTO_END_DEBUG_CONTROL] = 0U;
}

/* Clear controller state without touching the peripheral initialization. */
static void app_reset_runtime_state(void)
{
  s_r_angle_count = 0;
  s_x_distance_count = 0;
  s_z_distance_count = 0;
  s_r_angle_increase = 0;
  s_x_distance_increase = 0;
  s_z_distance_increase = 0;
  s_end_delay_active = 0U;
  s_end_delay_tick = 0U;
  s_adc_dma_started = 0U;
  s_last_adc_update_tick = 0U;
  s_last_home_command = 0U;
  s_last_auto_run_command = 0U;
  s_auto_initial_reached = 0U;

  for (uint8_t axis = 0; axis < APP_AXIS_COUNT; axis++)
  {
    g_app_axes[axis].left_limit_sensor = 0U;
    g_app_axes[axis].right_limit_sensor = 0U;
    g_app_axes[axis].home_sensor = 0U;
    g_app_axes[axis].srv_state = 0U;
    g_app_axes[axis].home_flag = 0U;
    g_app_axes[axis].dac_num = APP_DAC_CENTER;
    g_app_axes[axis].speed_feedback = 0;
    g_app_axes[axis].dac_voltage = 0U;
    g_app_axes[axis].position = 0U;
    g_app_axes[axis].target_speed = 0;
    g_app_axes[axis].direction = 0;
    g_app_axes[axis].end_flag = 0U;
    g_app_axes[axis].raw_count = 0U;

    g_app_pid[axis].bias = 0;
    g_app_pid[axis].last_bias = 0;
    g_app_pid[axis].last_last_bias = 0;
    g_app_pid[axis].target = 0;
    g_app_pid[axis].feedback = 0;
    g_app_pid[axis].filter = 0;
    g_app_pid[axis].out = 0;

    s_encoder_last_count[axis] = 0U;
    s_encoder_inited[axis] = 1U;
  }

  g_app_axes[APP_AXIS_X].v_speed = Reg[REG_X_MAX_DAC_OFFSET];
  g_app_axes[APP_AXIS_R].v_speed = 200;
  g_app_axes[APP_AXIS_Z].v_speed = 400;

  g_app_axes[APP_AXIS_X].target_position = Reg[REG_X_TARGET_POSITION];
  g_app_axes[APP_AXIS_R].target_position = Reg[REG_R_TARGET_ANGLE];
  g_app_axes[APP_AXIS_Z].target_position = Reg[REG_Z_TARGET_POSITION];

  g_app_axes[APP_AXIS_X].carry_flag = Reg[REG_X_ENCODER_CARRY];
  g_app_axes[APP_AXIS_R].carry_flag = Reg[REG_R_ENCODER_CARRY];
  g_app_axes[APP_AXIS_Z].carry_flag = Reg[REG_Z_ENCODER_CARRY];

  s_encoder_abs_count[APP_AXIS_X] = (int32_t)Reg[REG_X_ENCODER_CARRY] * 65536L;
  s_encoder_abs_count[APP_AXIS_R] = (int32_t)Reg[REG_R_ENCODER_CARRY] * 65536L;
  s_encoder_abs_count[APP_AXIS_Z] = (int32_t)Reg[REG_Z_ENCODER_CARRY] * 65536L;
}

/* Average PB12 ADC1_IN11 DMA samples and update Reg[43]/Reg[44]/Reg[52]. */
static void app_update_adc_from_dma(void)
{
  uint32_t now;
  uint32_t sum = 0U;

  if (s_adc_dma_started == 0U)
  {
    return;
  }

  now = HAL_GetTick();
  if ((now - s_last_adc_update_tick) < APP_ADC_UPDATE_PERIOD_MS)
  {
    return;
  }
  s_last_adc_update_tick = now;

  for (uint16_t i = 0; i < APP_ADC_SAMPLE_COUNT; i++)
  {
    sum += s_adc_samples[i];
  }

  AppControl_UpdateAdc((uint16_t)(sum / APP_ADC_SAMPLE_COUNT));
}

/*
 * 三轴位置环的通用P控制计算。
 * target_count：目标编码器绝对值；feedback：进位*65536+当前计数。
 * bias先限幅，再乘gain得到DAC偏移，最后叠加2048中点电压。
 */
/* 三轴通用位置 P 环。
 * axis: 轴编号；target_count: 目标编码器绝对值；
 * carry/encoder: 当前 32 位反馈；bias_limit: 偏差限幅；
 * gain: 偏差到 DAC 的比例；max_out: DAC 最大偏移。
 */
/* 三轴位置环统一控制函数。
 * target_count: 目标编码器绝对计数
 * carry/encoder: 当前编码器高低 16 位组成的绝对位置
 * bias_limit: 偏差限幅
 * gain: 偏差到 DAC 偏移量的比例系数
 * max_out: DAC 输出最大偏移量
 */
/*
 * Common position loop.
 * target_count is an absolute encoder count. feedback = carry * 65536 + count.
 * Output is a P controller around 2048 DAC center.
 */
static int32_t axis_position_pid(AppAxisId_t axis, int32_t target_count, uint16_t carry, uint16_t encoder,
                                  int32_t bias_limit, int32_t gain, int32_t max_out)
{
  AppPid_t *pid = &g_app_pid[axis];

  pid->target = target_count;
  pid->feedback = ((int32_t)carry * 65536L) + encoder;
  if (axis == APP_AXIS_Z)
  {
    pid->feedback += 3;
  }

  if (axis == APP_AXIS_R)
  {
    uint16_t filter_coeff = Reg[REG_R_FEEDBACK_FILTER_COEFF];
    if (filter_coeff > 100U)
    {
      filter_coeff = 100U;
    }
    pid->filter = ((int32_t)filter_coeff * pid->filter + (int32_t)(100U - filter_coeff) * pid->feedback) / 100L;
    pid->bias = pid->target - pid->filter;
  }
  else
  {
    pid->bias = pid->target - pid->feedback;
  }

  if (pid->bias > bias_limit)
  {
    pid->bias = bias_limit;
  }
  if (pid->bias < -bias_limit)
  {
    pid->bias = -bias_limit;
  }

  pid->out = gain * pid->bias;
  if (pid->out > max_out)
  {
    pid->out = max_out;
  }
  if (pid->out < -max_out)
  {
    pid->out = -max_out;
  }

  return APP_DAC_CENTER + pid->out;
}

/* X轴普通位置模式：位置单位按旧工程100mm为零点，1000个编码器计数约等于1mm。 */
/* X 轴位置模式换算。
 * target_pos: 目标位置，单位 mm，100 为零点。
 */
/* X 轴位置模式换算：以 100mm 为零点。 */
/* Manual/position mode X target: position is absolute mm, home reference is 100 mm. */
static int32_t set_x_position(int32_t target_pos, uint16_t carry, uint16_t encoder)
{
  int32_t target_count = 1000L * (target_pos - 100L) + (int32_t)APP_X_HOME_CARRY * 65536L;
  return axis_position_pid(APP_AXIS_X, target_count, carry, encoder, 200L, 1L, 100L);
}

/* R轴普通位置模式：90度为零点，4000个编码器计数约等于1度。 */
/* R 轴位置模式换算。
 * target_angle: 目标角度，单位 degree，90 为零点。
 */
/* R 轴位置模式换算：以 90 度为零点。 */
/* Manual/position mode R target: angle is absolute degree, home reference is 90 deg. */
static int32_t set_r_position(int32_t target_angle, uint16_t carry, uint16_t encoder)
{
  int32_t target_count = 4000L * (target_angle - 90L) + (int32_t)APP_R_HOME_CARRY * 65536L;
  return axis_position_pid(APP_AXIS_R, target_count, carry, encoder, 500L, 1L, g_app_axes[APP_AXIS_R].v_speed);
}

/* Z轴普通位置模式：100mm为零点，方向与X相反，2000个编码器计数约等于1mm。 */
/* Z 轴位置模式换算。
 * target_pos: 目标位置，单位 mm，100 为零点，方向与 X 相反。
 */
/* Z 轴位置模式换算：以 100mm 为零点，方向与 X 轴相反。 */
/* Manual/position mode Z target: position is absolute mm, positive direction is opposite X. */
static int32_t set_z_position(int32_t target_pos, uint16_t carry, uint16_t encoder)
{
  int32_t target_count = 2000L * (100L - target_pos) + (int32_t)APP_Z_HOME_CARRY * 65536L;
  return axis_position_pid(APP_AXIS_Z, target_count, carry, encoder, 500L, 1L, 800L);
}

/* 自动模式X轴目标换算，Reg[70]允许上位机修改距离到编码器比例。 */
/* 自动模式下 X 轴距离换算。
 * target_count: 几何补偿后的距离目标值。
 */
/* 自动模式下 X 轴距离换算，比例由 Reg[70] 决定。 */
/* Auto mode X target uses Reg[70] scaled distance units, matching the rs485 project. */
static int32_t set_x_distance(int32_t target_count, uint16_t carry, uint16_t encoder)
{
  uint16_t ratio = nonzero_reg(REG_X_DIST_TO_ENCODER_RATIO, 1000U);
  int32_t converted = (1000L * target_count / ratio) - 100000L + (int32_t)APP_X_HOME_CARRY * 65536L;
  return axis_position_pid(APP_AXIS_X, converted, carry, encoder, 500L, 1L, g_app_axes[APP_AXIS_X].v_speed);
}

/* 自动模式R轴目标换算，Reg[71]允许上位机修改角度到编码器比例。 */
/* 自动模式下 R 轴角度换算。
 * target_count: 角度换算后的目标编码器值。
 */
/* 自动模式下 R 轴角度换算，比例由 Reg[71] 决定。 */
/* Auto mode R target is Reg[71] scaled absolute angle. Use int64 to avoid overflow. */
static int32_t set_r_angle_count(int32_t target_count, uint16_t carry, uint16_t encoder)
{
  uint16_t ratio = nonzero_reg(REG_R_ANGLE_TO_ENCODER_RATIO, 4000U);
  int64_t converted = ((int64_t)4000 * target_count / ratio) -
                      360000LL +
                      (int64_t)APP_R_HOME_CARRY * 65536LL;
  return axis_position_pid(APP_AXIS_R, (int32_t)converted, carry, encoder, 200L, 1L, g_app_axes[APP_AXIS_R].v_speed);
}

/* 自动模式Z轴目标换算，Reg[72]允许上位机修改距离到编码器比例。 */
/* 自动模式下 Z 轴距离换算。
 * target_count: 几何补偿后的距离目标值。
 */
/* 自动模式下 Z 轴距离换算，比例由 Reg[72] 决定。 */
/* Auto mode Z target uses Reg[72] scaled distance units, with the reference Z formula. */
static int32_t set_z_distance(int32_t target_count, uint16_t carry, uint16_t encoder)
{
	
	
  uint16_t ratio = nonzero_reg(REG_Z_DIST_TO_ENCODER_RATIO, 2000U);
  int32_t converted = 200000L - (2000L * target_count / ratio) + (int32_t)APP_Z_HOME_CARRY * 65536L;
  return axis_position_pid(APP_AXIS_Z, converted, carry, encoder, 300L, 3L, g_app_axes[APP_AXIS_Z].v_speed);
}

/* 流速/质量闭环的增量式PID，输出为R轴角度增量的编码器计数。 */
/* 流速/质量闭环的增量式 PID。
 * target: 目标值；feedback: 实际反馈值。
 */
/* 流速/质量闭环的增量式 PID，输出 R 轴角度增量。 */
/*
 * Mass-hold PI loop.
 * Reg[28] is the target mass/flow equivalent value, Reg[52] is measured mass x100.
 * The output is accumulated R angle delta in encoder-count units.
 */
static int32_t set_angle_pi(int32_t target, int32_t feedback)
{
  int32_t bias = target - feedback;
  int32_t limit = nonzero_reg(REG_FLOW_ERROR_LIMIT, 500U);
  int32_t den = nonzero_reg(REG_FLOW_PID_OUTPUT_DEN, 100U);
  int32_t max_out;

  if (bias > limit)
  {
    bias = limit;
  }
  if (bias < -limit)
  {
    bias = -limit;
  }

  s_r_angle_increase += ((int32_t)Reg[REG_FLOW_PID_KP] * (bias - g_app_pid[APP_AXIS_R].last_bias) +
                         (int32_t)Reg[REG_FLOW_PID_KI] * bias +
                         (int32_t)Reg[REG_FLOW_PID_KD] *
                             (bias - 2L * g_app_pid[APP_AXIS_R].last_bias + g_app_pid[APP_AXIS_R].last_last_bias)) /
                        den;

  g_app_pid[APP_AXIS_R].last_last_bias = g_app_pid[APP_AXIS_R].last_bias;
  g_app_pid[APP_AXIS_R].last_bias = bias;

  if (APP_R_FLOW_POLARITY >= 0L)
  {
    max_out = (int32_t)nonzero_reg(REG_R_ANGLE_TO_ENCODER_RATIO, 4000U) *
              (180L - (int32_t)Reg[REG_AUTO_R_INIT_ANGLE]);
  }
  else
  {
    max_out = (int32_t)nonzero_reg(REG_R_ANGLE_TO_ENCODER_RATIO, 4000U) *
              ((int32_t)Reg[REG_AUTO_R_INIT_ANGLE] - 90L);
  }
  if (max_out < 0)
  {
    max_out = 0;
  }
  if (s_r_angle_increase > max_out)
  {
    s_r_angle_increase = max_out;
  }
  if (s_r_angle_increase < 0)
  {
    s_r_angle_increase = 0;
  }

  return s_r_angle_increase;
}

/* 读取原点和左右限位输入。旧工程传感器为低电平触发，所以硬件层返回1表示触发。 */
/* 读取三轴原点和左右限位输入。 */
/* Read active-low home/left/right limit sensors into the three axis states. */
static void app_read_limit_inputs(void)
{
  g_app_axes[APP_AXIS_X].home_sensor = AppHw_ReadHomeSensor(APP_AXIS_X);
  g_app_axes[APP_AXIS_X].left_limit_sensor = AppHw_ReadLeftLimit(APP_AXIS_X);
  g_app_axes[APP_AXIS_X].right_limit_sensor = AppHw_ReadRightLimit(APP_AXIS_X);

  g_app_axes[APP_AXIS_R].home_sensor = AppHw_ReadHomeSensor(APP_AXIS_R);
  g_app_axes[APP_AXIS_R].left_limit_sensor = AppHw_ReadLeftLimit(APP_AXIS_R);
  g_app_axes[APP_AXIS_R].right_limit_sensor = AppHw_ReadRightLimit(APP_AXIS_R);

  g_app_axes[APP_AXIS_Z].home_sensor = AppHw_ReadHomeSensor(APP_AXIS_Z);
  g_app_axes[APP_AXIS_Z].left_limit_sensor = AppHw_ReadLeftLimit(APP_AXIS_Z);
  g_app_axes[APP_AXIS_Z].right_limit_sensor = AppHw_ReadRightLimit(APP_AXIS_Z);
}

/* 伺服使能控制；任意左右限位触发时立即关闭对应轴伺服并清零使能寄存器。 */
/* 根据伺服使能寄存器和限位状态控制三轴伺服。 */
/* 伺服使能控制：限位触发时强制关闭对应轴伺服。 */
/*
 * Servo enable arbitration.
 * If an axis hits a left/right limit, or it has already homed while Reg[27] is active,
 * only that axis is disabled. Other axes continue their own state machine.
 */
static void app_servo_control(void)
{
  if ((g_app_axes[APP_AXIS_X].left_limit_sensor != 0U) ||
      (g_app_axes[APP_AXIS_X].right_limit_sensor != 0U) ||
      ((Reg[REG_HOME_COMMAND] != 0U) && (g_app_axes[APP_AXIS_X].home_flag != 0U)))
  {
    HAL_GPIO_WritePin(SRV_X_ON_GPIO_Port, SRV_X_ON_Pin, GPIO_PIN_SET);
    Reg[REG_X_SERVO_ENABLE] = 0U;
    g_app_axes[APP_AXIS_X].srv_state = 0U;
  }
  else
  {
    if (Reg[REG_X_SERVO_ENABLE] == 0U)
    {
      HAL_GPIO_WritePin(SRV_X_ON_GPIO_Port, SRV_X_ON_Pin, GPIO_PIN_SET);
      g_app_axes[APP_AXIS_X].srv_state = 0U;
    }
    if (Reg[REG_X_SERVO_ENABLE] != 0U)
    {
      HAL_GPIO_WritePin(SRV_X_ON_GPIO_Port, SRV_X_ON_Pin, GPIO_PIN_RESET);
      g_app_axes[APP_AXIS_X].srv_state = 1U;
    }
  }

  if ((g_app_axes[APP_AXIS_R].left_limit_sensor != 0U) ||
      (g_app_axes[APP_AXIS_R].right_limit_sensor != 0U) ||
      ((Reg[REG_HOME_COMMAND] != 0U) && (g_app_axes[APP_AXIS_R].home_flag != 0U)))
  {
    HAL_GPIO_WritePin(SRV_R_ON_GPIO_Port, SRV_R_ON_Pin, GPIO_PIN_SET);
    Reg[REG_R_SERVO_ENABLE] = 0U;
    g_app_axes[APP_AXIS_R].srv_state = 0U;
  }
  else
  {
    if (Reg[REG_R_SERVO_ENABLE] == 0U)
    {
      HAL_GPIO_WritePin(SRV_R_ON_GPIO_Port, SRV_R_ON_Pin, GPIO_PIN_SET);
      g_app_axes[APP_AXIS_R].srv_state = 0U;
    }
    if (Reg[REG_R_SERVO_ENABLE] != 0U)
    {
      HAL_GPIO_WritePin(SRV_R_ON_GPIO_Port, SRV_R_ON_Pin, GPIO_PIN_RESET);
      g_app_axes[APP_AXIS_R].srv_state = 1U;
    }
  }

  if ((g_app_axes[APP_AXIS_Z].left_limit_sensor != 0U) ||
      (g_app_axes[APP_AXIS_Z].right_limit_sensor != 0U) ||
      ((Reg[REG_HOME_COMMAND] != 0U) && (g_app_axes[APP_AXIS_Z].home_flag != 0U)))
  {
    HAL_GPIO_WritePin(SRV_Z_ON_GPIO_Port, SRV_Z_ON_Pin, GPIO_PIN_SET);
    Reg[REG_Z_SERVO_ENABLE] = 0U;
    g_app_axes[APP_AXIS_Z].srv_state = 0U;
  }
  else
  {
    if (Reg[REG_Z_SERVO_ENABLE] == 0U)
    {
      HAL_GPIO_WritePin(SRV_Z_ON_GPIO_Port, SRV_Z_ON_Pin, GPIO_PIN_SET);
      g_app_axes[APP_AXIS_Z].srv_state = 0U;
    }
    if (Reg[REG_Z_SERVO_ENABLE] != 0U)
    {
      HAL_GPIO_WritePin(SRV_Z_ON_GPIO_Port, SRV_Z_ON_Pin, GPIO_PIN_RESET);
      g_app_axes[APP_AXIS_Z].srv_state = 1U;
    }
  }
}

/* 判断轴是否触发左右限位。 */
/* 判断某一轴是否有左右限位触发。 */
/* 判断某一轴是否已经触发限位。 */
/* True when one axis has either left or right limit active. */
static uint8_t app_axis_limit_active(AppAxisId_t axis)
{
  return ((g_app_axes[axis].left_limit_sensor != 0U) || (g_app_axes[axis].right_limit_sensor != 0U)) ? 1U : 0U;
}

/* 只有伺服已使能且未触发左右限位时，才允许该轴输出运动DAC。 */
/* 判断某一轴是否允许输出运动 DAC。 */
/* 只有伺服已使能且未触发限位时，才允许该轴输出 DAC。 */
/* DAC motion is allowed only when servo is enabled and no limit is active. */
static uint8_t app_axis_can_drive(AppAxisId_t axis)
{
  return ((g_app_axes[axis].srv_state != 0U) && (app_axis_limit_active(axis) == 0U)) ? 1U : 0U;
}

/* 安全DAC：未使能或限位触发时回中点2048，避免轴继续运动。 */
/* 限位或未使能时，将 DAC 拉回中点。 */
/* 安全 DAC：未使能或限位触发时，输出回中点 2048。 */
/* Force DAC center when the axis is not allowed to move. */
static uint16_t app_safe_axis_dac(AppAxisId_t axis, uint16_t value)
{
  if (app_axis_can_drive(axis) == 0U)
  {
    return APP_DAC_CENTER;
  }
  return clamp_dac(value);
}

/* 处理复位、数据存储和自动结束等一次性命令。 */
/* 处理系统复位、数据存储、自动结束等一次性命令。 */
/* 处理复位、数据存储和自动结束调试等一次性命令。 */
/* One-shot commands from Modbus registers: reset, data store, delayed auto stop. */
static void app_handle_commands(void)
{
  if (Reg[REG_SYSTEM_RESET_COMMAND] != 0U)
  {
    Reg[REG_X_SERVO_ENABLE] = 0U;
    Reg[REG_R_SERVO_ENABLE] = 0U;
    Reg[REG_Z_SERVO_ENABLE] = 0U;
    AppHw_SystemReset();
    Reg[REG_SYSTEM_RESET_COMMAND] = 0U;
  }

  if (Reg[REG_DATA_STORE_TRIGGER] != 0U)
  {
    AppHw_DataStoreTrigger();
    Reg[REG_DATA_STORE_TRIGGER] = 0U;
  }

  if ((Reg[REG_AUTO_END_DEBUG_CONTROL] != 0U) && (s_end_delay_active == 0U))
  {
    s_end_delay_tick = HAL_GetTick();
    s_end_delay_active = 1U;
  }

  if ((s_end_delay_active != 0U) && ((HAL_GetTick() - s_end_delay_tick) >= 5000U))
  {
    Reg[REG_X_SERVO_ENABLE] = 0U;
    Reg[REG_R_SERVO_ENABLE] = 0U;
    Reg[REG_Z_SERVO_ENABLE] = 0U;
    s_end_delay_active = 0U;
  }
}

/* 回零标志处理：原点传感器触发后，该轴允许进入后续位置闭环。 */
/* 处理回零命令和原点触发后的标志位。 */
/* 回零命令处理：当对应轴原点传感器触发时，置位 home_flag。 */
/* 回零命令接管DAC：未触发原点时给固定偏置，触发后重置编码器基准。 */
/*
 * Homing is deliberately written per axis instead of using a shared helper.
 * Each axis drives toward home until its own sensor is active; then only that axis:
 * servo off, DAC to stop value, encoder and PID state reset to the home base.
 */
static uint8_t app_home_control(void)
{
  if (Reg[REG_HOME_COMMAND] == 0U)
  {
    s_last_home_command = 0U;
    return 0U;
  }

  if (s_last_home_command == 0U)
  {
    g_app_axes[APP_AXIS_X].home_flag = 0U;
    g_app_axes[APP_AXIS_R].home_flag = 0U;
    g_app_axes[APP_AXIS_Z].home_flag = 0U;
    s_last_home_command = 1U;
  }

  if (g_app_axes[APP_AXIS_X].home_flag == 0U)
  {
    if (g_app_axes[APP_AXIS_X].home_sensor == 0U)
    {
      Reg[REG_X_DAC_OUTPUT] = app_safe_axis_dac(APP_AXIS_X, APP_X_HOME_DAC);
      g_app_axes[APP_AXIS_X].dac_num = Reg[REG_X_DAC_OUTPUT];
      HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, Reg[REG_X_DAC_OUTPUT]);
    }
    else
    {
      HAL_GPIO_WritePin(SRV_X_ON_GPIO_Port, SRV_X_ON_Pin, GPIO_PIN_SET);
      Reg[REG_X_SERVO_ENABLE] = 0U;
      g_app_axes[APP_AXIS_X].srv_state = 0U;

      Reg[REG_X_DAC_OUTPUT] = app_home_stop_dac(APP_AXIS_X);
      g_app_axes[APP_AXIS_X].dac_num = Reg[REG_X_DAC_OUTPUT];
      HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, Reg[REG_X_DAC_OUTPUT]);

      (void)HAL_TIM_Encoder_Stop(&htim4, TIM_CHANNEL_ALL);
      __HAL_TIM_SET_COUNTER(&htim4, 0U);
      g_app_axes[APP_AXIS_X].carry_flag = APP_X_HOME_CARRY;
      g_app_axes[APP_AXIS_X].raw_count = 0U;
      g_app_axes[APP_AXIS_X].direction = 0;
      Reg[REG_X_ENCODER_CARRY] = APP_X_HOME_CARRY;
      Reg[REG_X_ENCODER_COUNT] = 0U;
      s_encoder_inited[APP_AXIS_X] = 1U;
      s_encoder_last_count[APP_AXIS_X] = 0U;
      s_encoder_abs_count[APP_AXIS_X] = (int32_t)APP_X_HOME_CARRY * 65536L;
      g_app_pid[APP_AXIS_X].bias = 0;
      g_app_pid[APP_AXIS_X].last_bias = 0;
      g_app_pid[APP_AXIS_X].last_last_bias = 0;
      g_app_pid[APP_AXIS_X].target = s_encoder_abs_count[APP_AXIS_X];
      g_app_pid[APP_AXIS_X].feedback = s_encoder_abs_count[APP_AXIS_X];
      g_app_pid[APP_AXIS_X].filter = s_encoder_abs_count[APP_AXIS_X];
      g_app_pid[APP_AXIS_X].out = 0;
      g_app_axes[APP_AXIS_X].target_position = APP_X_HOME_TARGET_POS;
      Reg[REG_X_TARGET_POSITION] = APP_X_HOME_TARGET_POS;
      (void)HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
      g_app_axes[APP_AXIS_X].home_flag = 1U;
    }
  }
  else
  {
    HAL_GPIO_WritePin(SRV_X_ON_GPIO_Port, SRV_X_ON_Pin, GPIO_PIN_SET);
    Reg[REG_X_SERVO_ENABLE] = 0U;
    g_app_axes[APP_AXIS_X].srv_state = 0U;
    Reg[REG_X_DAC_OUTPUT] = app_home_stop_dac(APP_AXIS_X);
    g_app_axes[APP_AXIS_X].dac_num = Reg[REG_X_DAC_OUTPUT];
    HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, Reg[REG_X_DAC_OUTPUT]);
  }

  if (g_app_axes[APP_AXIS_R].home_flag == 0U)
  {
    if (g_app_axes[APP_AXIS_R].home_sensor == 0U)
    {
      Reg[REG_R_DAC_OUTPUT] = app_safe_axis_dac(APP_AXIS_R, APP_R_HOME_DAC);
      g_app_axes[APP_AXIS_R].dac_num = Reg[REG_R_DAC_OUTPUT];
      HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_2, DAC_ALIGN_12B_R, Reg[REG_R_DAC_OUTPUT]);
    }
    else
    {
      HAL_GPIO_WritePin(SRV_R_ON_GPIO_Port, SRV_R_ON_Pin, GPIO_PIN_SET);
      Reg[REG_R_SERVO_ENABLE] = 0U;
      g_app_axes[APP_AXIS_R].srv_state = 0U;

      Reg[REG_R_DAC_OUTPUT] = app_home_stop_dac(APP_AXIS_R);
      g_app_axes[APP_AXIS_R].dac_num = Reg[REG_R_DAC_OUTPUT];
      HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_2, DAC_ALIGN_12B_R, Reg[REG_R_DAC_OUTPUT]);

      (void)HAL_TIM_Encoder_Stop(&htim1, TIM_CHANNEL_ALL);
      __HAL_TIM_SET_COUNTER(&htim1, 0U);
      g_app_axes[APP_AXIS_R].carry_flag = APP_R_HOME_CARRY;
      g_app_axes[APP_AXIS_R].raw_count = 0U;
      g_app_axes[APP_AXIS_R].direction = 0;
      Reg[REG_R_ENCODER_CARRY] = APP_R_HOME_CARRY;
      Reg[REG_R_ENCODER_COUNT] = 0U;
      s_encoder_inited[APP_AXIS_R] = 1U;
      s_encoder_last_count[APP_AXIS_R] = 0U;
      s_encoder_abs_count[APP_AXIS_R] = (int32_t)APP_R_HOME_CARRY * 65536L;
      g_app_pid[APP_AXIS_R].bias = 0;
      g_app_pid[APP_AXIS_R].last_bias = 0;
      g_app_pid[APP_AXIS_R].last_last_bias = 0;
      g_app_pid[APP_AXIS_R].target = s_encoder_abs_count[APP_AXIS_R];
      g_app_pid[APP_AXIS_R].feedback = s_encoder_abs_count[APP_AXIS_R];
      g_app_pid[APP_AXIS_R].filter = s_encoder_abs_count[APP_AXIS_R];
      g_app_pid[APP_AXIS_R].out = 0;
      g_app_axes[APP_AXIS_R].target_position = APP_R_HOME_TARGET_ANGLE;
      Reg[REG_R_TARGET_ANGLE] = APP_R_HOME_TARGET_ANGLE;
      (void)HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);
      g_app_axes[APP_AXIS_R].home_flag = 1U;
    }
  }
  else
  {
    HAL_GPIO_WritePin(SRV_R_ON_GPIO_Port, SRV_R_ON_Pin, GPIO_PIN_SET);
    Reg[REG_R_SERVO_ENABLE] = 0U;
    g_app_axes[APP_AXIS_R].srv_state = 0U;
    Reg[REG_R_DAC_OUTPUT] = app_home_stop_dac(APP_AXIS_R);
    g_app_axes[APP_AXIS_R].dac_num = Reg[REG_R_DAC_OUTPUT];
    HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_2, DAC_ALIGN_12B_R, Reg[REG_R_DAC_OUTPUT]);
  }

  if (g_app_axes[APP_AXIS_Z].home_flag == 0U)
  {
    if (g_app_axes[APP_AXIS_Z].home_sensor == 0U)
    {
      Reg[REG_Z_DAC_OUTPUT] = app_safe_axis_dac(APP_AXIS_Z, APP_Z_HOME_DAC);
      g_app_axes[APP_AXIS_Z].dac_num = Reg[REG_Z_DAC_OUTPUT];
      HAL_DAC_SetValue(&hdac2, DAC_CHANNEL_1, DAC_ALIGN_12B_R, Reg[REG_Z_DAC_OUTPUT]);
    }
    else
    {
      HAL_GPIO_WritePin(SRV_Z_ON_GPIO_Port, SRV_Z_ON_Pin, GPIO_PIN_SET);
      Reg[REG_Z_SERVO_ENABLE] = 0U;
      g_app_axes[APP_AXIS_Z].srv_state = 0U;

      Reg[REG_Z_DAC_OUTPUT] = app_home_stop_dac(APP_AXIS_Z);
      g_app_axes[APP_AXIS_Z].dac_num = Reg[REG_Z_DAC_OUTPUT];
      HAL_DAC_SetValue(&hdac2, DAC_CHANNEL_1, DAC_ALIGN_12B_R, Reg[REG_Z_DAC_OUTPUT]);

      (void)HAL_TIM_Encoder_Stop(&htim5, TIM_CHANNEL_ALL);
      __HAL_TIM_SET_COUNTER(&htim5, 0U);
      g_app_axes[APP_AXIS_Z].carry_flag = APP_Z_HOME_CARRY;
      g_app_axes[APP_AXIS_Z].raw_count = 0U;
      g_app_axes[APP_AXIS_Z].direction = 0;
      Reg[REG_Z_ENCODER_CARRY] = APP_Z_HOME_CARRY;
      Reg[REG_Z_ENCODER_COUNT] = 0U;
      s_encoder_inited[APP_AXIS_Z] = 1U;
      s_encoder_last_count[APP_AXIS_Z] = 0U;
      s_encoder_abs_count[APP_AXIS_Z] = (int32_t)APP_Z_HOME_CARRY * 65536L;
      g_app_pid[APP_AXIS_Z].bias = 0;
      g_app_pid[APP_AXIS_Z].last_bias = 0;
      g_app_pid[APP_AXIS_Z].last_last_bias = 0;
      g_app_pid[APP_AXIS_Z].target = s_encoder_abs_count[APP_AXIS_Z];
      g_app_pid[APP_AXIS_Z].feedback = s_encoder_abs_count[APP_AXIS_Z];
      g_app_pid[APP_AXIS_Z].filter = s_encoder_abs_count[APP_AXIS_Z];
      g_app_pid[APP_AXIS_Z].out = 0;
      g_app_axes[APP_AXIS_Z].target_position = APP_Z_HOME_TARGET_POS;
      Reg[REG_Z_TARGET_POSITION] = APP_Z_HOME_TARGET_POS;
      (void)HAL_TIM_Encoder_Start(&htim5, TIM_CHANNEL_ALL);
      g_app_axes[APP_AXIS_Z].home_flag = 1U;
    }
  }
  else
  {
    HAL_GPIO_WritePin(SRV_Z_ON_GPIO_Port, SRV_Z_ON_Pin, GPIO_PIN_SET);
    Reg[REG_Z_SERVO_ENABLE] = 0U;
    g_app_axes[APP_AXIS_Z].srv_state = 0U;
    Reg[REG_Z_DAC_OUTPUT] = app_home_stop_dac(APP_AXIS_Z);
    g_app_axes[APP_AXIS_Z].dac_num = Reg[REG_Z_DAC_OUTPUT];
    HAL_DAC_SetValue(&hdac2, DAC_CHANNEL_1, DAC_ALIGN_12B_R, Reg[REG_Z_DAC_OUTPUT]);
  }

  return 1U;
}

/* 根据Reg[23]选择控制模式：0为位置闭环，非0为直接DAC/速度模式。 */
/* 位置模式和直接 DAC/速度模式切换控制。 */
/* 控制模式切换：0 为位置闭环，非 0 为直接 DAC/速度模式。 */
/* Reg[23] selects base control: 0 = position loop, nonzero = direct DAC mode. */
static void app_position_or_dac_control(void)
{
  if (Reg[REG_CONTROL_MODE] != 0U)
  {
    Reg[REG_X_DAC_OUTPUT] = app_safe_axis_dac(APP_AXIS_X, Reg[REG_X_DAC_OUTPUT]);
    Reg[REG_R_DAC_OUTPUT] = app_safe_axis_dac(APP_AXIS_R, Reg[REG_R_DAC_OUTPUT]);
    Reg[REG_Z_DAC_OUTPUT] = app_safe_axis_dac(APP_AXIS_Z, Reg[REG_Z_DAC_OUTPUT]);
    AppHw_SetDac(Reg[REG_X_DAC_OUTPUT], Reg[REG_R_DAC_OUTPUT], Reg[REG_Z_DAC_OUTPUT]);
    return;
  }

  g_app_axes[APP_AXIS_X].target_position = Reg[REG_X_TARGET_POSITION];
  g_app_axes[APP_AXIS_R].target_position = Reg[REG_R_TARGET_ANGLE];
  g_app_axes[APP_AXIS_Z].target_position = Reg[REG_Z_TARGET_POSITION];

  Reg[REG_X_DAC_OUTPUT] = app_safe_axis_dac(APP_AXIS_X,
                                            set_x_position(g_app_axes[APP_AXIS_X].target_position,
                                                           Reg[REG_X_ENCODER_CARRY],
                                                           Reg[REG_X_ENCODER_COUNT]));
  Reg[REG_R_DAC_OUTPUT] = app_safe_axis_dac(APP_AXIS_R,
                                            set_r_position(g_app_axes[APP_AXIS_R].target_position,
                                                           Reg[REG_R_ENCODER_CARRY],
                                                           Reg[REG_R_ENCODER_COUNT]));
  Reg[REG_Z_DAC_OUTPUT] = app_safe_axis_dac(APP_AXIS_Z,
                                            set_z_position(g_app_axes[APP_AXIS_Z].target_position,
                                                           Reg[REG_Z_ENCODER_CARRY],
                                                           Reg[REG_Z_ENCODER_COUNT]));

  AppHw_SetDac(Reg[REG_X_DAC_OUTPUT], Reg[REG_R_DAC_OUTPUT], Reg[REG_Z_DAC_OUTPUT]);
}

/*
 * 自动运行轨迹控制。
 * R轴作为主动轴，按流速PID或Reg[37]生成角度增量；
 * X/Z轴根据几何关系随R轴角度计算补偿距离。
 */
/* 自动运行逻辑：R 轴主动，X/Z 轴按几何关系补偿。 */
/* 自动运行逻辑：R 轴作主轴，X/Z 轴按几何关系进行补偿。 */
/*
 * Auto run sequence.
 * Stage 1: move X/R/Z to initial posture from Reg[30]/Reg[31]/Reg[32].
 * Stage 2: hold mass feedback. Reg[28] is target, Reg[52] is feedback x100.
 * Stage 3: R is the master axis; X/Z follow the outlet geometry.
 */
static void app_auto_control(void)
{
  uint16_t x_ratio = nonzero_reg(REG_X_DIST_TO_ENCODER_RATIO, 1000U);
  uint16_t r_ratio = nonzero_reg(REG_R_ANGLE_TO_ENCODER_RATIO, 4000U);
  uint16_t z_ratio = nonzero_reg(REG_Z_DIST_TO_ENCODER_RATIO, 2000U);
  int32_t theta_count;
  int32_t r_start_angle;
  int32_t r_start_relative_angle;
  int32_t r_relative_angle;
  int32_t r_signed_angle_increase;
  int32_t x_start_count;
  int32_t r_start_count;
  int32_t z_start_count;
  int32_t x_target_abs_count;
  int32_t r_target_abs_count;
  int32_t z_target_abs_count;
  int32_t x_feedback_abs_count;
  int32_t r_feedback_abs_count;
  int32_t z_feedback_abs_count;
  int32_t x_error;
  int32_t r_error;
  int32_t z_error;
  float r_start_relative_deg;
  float theta_deg;

  /* Reg[30]/[31]/[32] are absolute initial positions in this project. */
  r_start_angle = (int32_t)Reg[REG_AUTO_R_INIT_ANGLE];
  r_start_relative_angle = r_start_angle - 90L;
  x_start_count = (int32_t)x_ratio * (int32_t)Reg[REG_AUTO_X_INIT_POSITION];
  r_start_count = (int32_t)r_ratio * r_start_angle;
  z_start_count = (int32_t)z_ratio * (int32_t)Reg[REG_AUTO_Z_INIT_POSITION];

  r_feedback_abs_count = ((int32_t)Reg[REG_R_ENCODER_CARRY] * 65536L) + Reg[REG_R_ENCODER_COUNT];
  theta_count = r_feedback_abs_count - ((int32_t)APP_R_HOME_CARRY * 65536L);
  theta_deg = (float)theta_count / 4000.0f;
  r_relative_angle = theta_count / 4000L;
  if (r_relative_angle < 0)
  {
    Reg[REG_R_CURRENT_ANGLE] = 0U;
  }
  else if (r_relative_angle > 65535L)
  {
    Reg[REG_R_CURRENT_ANGLE] = 65535U;
  }
  else
  {
    Reg[REG_R_CURRENT_ANGLE] = (uint16_t)r_relative_angle;
  }

  /* No auto command: keep the state machine idle and let base control run. */
  if (Reg[REG_AUTO_RUN_COMMAND] == 0U)
  {
    s_last_auto_run_command = 0U;
    s_auto_initial_reached = 0U;
    return;
  }

  g_app_axes[APP_AXIS_X].v_speed = Reg[REG_X_MAX_DAC_OFFSET];

  /* Rising edge of Reg[29]: restart the auto run state and mass PI history. */
  if (s_last_auto_run_command == 0U)
  {
    s_last_auto_run_command = 1U;
    s_auto_initial_reached = 0U;
    s_r_angle_increase = 0;
    s_x_distance_increase = 0;
    s_z_distance_increase = 0;
    g_app_pid[APP_AXIS_R].last_bias = 0;
    g_app_pid[APP_AXIS_R].last_last_bias = 0;
  }

  /* During pouring/angle-test, use tunable speed limits Reg[45]/[46]/[47]. */
  if ((Reg[REG_TARGET_FLOW_OR_FEEDBACK] != 0U) || (Reg[REG_R_ANGLE_DELTA] != 0U))
  {
    g_app_axes[APP_AXIS_X].v_speed = Reg[REG_X_MAX_DAC_OFFSET];
    g_app_axes[APP_AXIS_R].v_speed = Reg[REG_R_MAX_DAC_OFFSET];
    g_app_axes[APP_AXIS_Z].v_speed = Reg[REG_Z_MAX_DAC_OFFSET];
  }

  /* Stage 1: wait until all axes are close enough to the initial posture. */
  if (s_auto_initial_reached == 0U)
  {
    x_target_abs_count = 1000L * ((int32_t)Reg[REG_AUTO_X_INIT_POSITION] - 100L) +
                         ((int32_t)APP_X_HOME_CARRY * 65536L);
    r_target_abs_count = 4000L * (r_start_angle - 90L) + ((int32_t)APP_R_HOME_CARRY * 65536L);
    z_target_abs_count = 2000L * (100L - (int32_t)Reg[REG_AUTO_Z_INIT_POSITION]) +
                         ((int32_t)APP_Z_HOME_CARRY * 65536L);
    x_feedback_abs_count = ((int32_t)Reg[REG_X_ENCODER_CARRY] * 65536L) + Reg[REG_X_ENCODER_COUNT];
    z_feedback_abs_count = ((int32_t)Reg[REG_Z_ENCODER_CARRY] * 65536L) + Reg[REG_Z_ENCODER_COUNT] + 3L;

    x_error = x_target_abs_count - x_feedback_abs_count;
    r_error = r_target_abs_count - r_feedback_abs_count;
    z_error = z_target_abs_count - z_feedback_abs_count;
    if (x_error < 0)
    {
      x_error = -x_error;
    }
    if (r_error < 0)
    {
      r_error = -r_error;
    }
    if (z_error < 0)
    {
      z_error = -z_error;
    }

    if ((x_error <= APP_AUTO_X_READY_TOL_COUNT) &&
        (r_error <= APP_AUTO_R_READY_TOL_COUNT) &&
        (z_error <= APP_AUTO_Z_READY_TOL_COUNT))
    {
      s_auto_initial_reached = 1U;
    }
  }

  if (s_auto_initial_reached == 0U)
  {
    s_r_angle_increase = 0;
    s_x_distance_increase = 0;
    s_z_distance_increase = 0;
    /* Stage 2: PI mass loop creates an R angle delta. Reg[37] exposes it. */
    if (Reg[REG_TARGET_FLOW_OR_FEEDBACK] != 0U)
    {
      Reg[REG_R_ANGLE_DELTA] = 0U;
    }
  }
  else
  {
    if (Reg[REG_TARGET_FLOW_OR_FEEDBACK] != 0U)
    {
      s_r_angle_increase = set_angle_pi(Reg[REG_TARGET_FLOW_OR_FEEDBACK], Reg[REG_MASS_FEEDBACK_X100]);
      Reg[REG_R_ANGLE_DELTA] = (uint16_t)(s_r_angle_increase / r_ratio);
    }
    else
    {
      s_r_angle_increase = (int32_t)r_ratio * reg_s(REG_R_ANGLE_DELTA);
    }

    /* Stage 3: X/Z geometry compensation starts after R passes the initial angle. */
    if (((APP_R_FLOW_POLARITY >= 0L) && (r_relative_angle >= r_start_relative_angle)) ||
        ((APP_R_FLOW_POLARITY < 0L) && (r_relative_angle <= r_start_relative_angle)))
    {
      r_start_relative_deg = (float)r_start_relative_angle;
      s_x_distance_increase =
          (int32_t)(-APP_GEOMETRY_D * x_ratio *
                        cosf(r_start_relative_deg * APP_DEG_TO_RAD - APP_GEOMETRY_PHI) +
                    APP_GEOMETRY_D * x_ratio *
                        cosf(theta_deg * APP_DEG_TO_RAD - APP_GEOMETRY_PHI));
      s_z_distance_increase =
          (int32_t)(-APP_GEOMETRY_D * z_ratio *
                        sinf(r_start_relative_deg * APP_DEG_TO_RAD - APP_GEOMETRY_PHI) +
                    APP_GEOMETRY_D * z_ratio *
                        sinf(theta_deg * APP_DEG_TO_RAD - APP_GEOMETRY_PHI));
    }
    else
    {
      s_x_distance_increase = 0;
      s_z_distance_increase = 0;
    }
  }

  /* Final scaled targets. X/Z formulas match my_code.c, but use absolute init values. */
  r_signed_angle_increase = APP_R_FLOW_POLARITY * s_r_angle_increase;
  s_r_angle_count = r_start_count + r_signed_angle_increase;
  s_x_distance_count = x_start_count - s_x_distance_increase;
  s_z_distance_count = z_start_count + s_z_distance_increase;

  if (app_axis_can_drive(APP_AXIS_R) != 0U)
  {
    Reg[REG_R_DAC_OUTPUT] = clamp_dac(set_r_angle_count(s_r_angle_count,
                                                        Reg[REG_R_ENCODER_CARRY],
                                                        Reg[REG_R_ENCODER_COUNT]));
  }
  else
  {
    Reg[REG_R_DAC_OUTPUT] = APP_DAC_CENTER;
  }

  if (app_axis_can_drive(APP_AXIS_X) != 0U)
  {
    Reg[REG_X_DAC_OUTPUT] = clamp_dac(set_x_distance(s_x_distance_count,
                                                     Reg[REG_X_ENCODER_CARRY],
                                                     Reg[REG_X_ENCODER_COUNT]));
  }
  else
  {
    Reg[REG_X_DAC_OUTPUT] = APP_DAC_CENTER;
  }

  if (app_axis_can_drive(APP_AXIS_Z) != 0U)
  {
    Reg[REG_Z_DAC_OUTPUT] = clamp_dac(set_z_distance(s_z_distance_count,
                                                     Reg[REG_Z_ENCODER_CARRY],
                                                     Reg[REG_Z_ENCODER_COUNT]));
  }
  else
  {
    Reg[REG_Z_DAC_OUTPUT] = APP_DAC_CENTER;
  }

  AppHw_SetDac(Reg[REG_X_DAC_OUTPUT], Reg[REG_R_DAC_OUTPUT], Reg[REG_Z_DAC_OUTPUT]);
}

/* 应用初始化：设置寄存器默认值、速度限幅和编码器进位初值。 */
/* 控制模块初始化：默认寄存器、初始速度、进位初值。 */
/* 控制模块初始化：设置默认寄存器值、初始速度和编码器基准。 */
/* Initialize register defaults and leave all servos/DACs in a safe state. */
void AppControl_Init(void)
{
  app_set_default_regs();
  app_reset_runtime_state();

  AppHw_SetDac(APP_DAC_CENTER, APP_DAC_CENTER, APP_DAC_CENTER);
  AppHw_SetServo(APP_AXIS_X, 0U);
  AppHw_SetServo(APP_AXIS_R, 0U);
  AppHw_SetServo(APP_AXIS_Z, 0U);
}

/* Start continuous ADC DMA sampling for PB12 / ADC1_IN11 mass sensor input. */
void AppControl_StartAdcDma(void)
{
  for (uint16_t i = 0; i < APP_ADC_SAMPLE_COUNT; i++)
  {
    s_adc_samples[i] = 0U;
  }

  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)s_adc_samples, APP_ADC_SAMPLE_COUNT) == HAL_OK)
  {
    s_adc_dma_started = 1U;
    s_last_adc_update_tick = HAL_GetTick();
  }
  else
  {
    s_adc_dma_started = 0U;
  }
}

/* 主控制任务：刷新编码器、读取限位、处理命令、更新伺服和DAC输出。 */
/* 控制任务主入口：每个主循环执行一次。 */
/* 控制主任务：每次循环刷新编码器、读取限位、处理命令并更新输出。 */
/*
 * Main control task called from while(1).
 * Homing has priority: when Reg[27] is active, it owns the DAC output and
 * app_auto_control() is not executed in that cycle.
 */
void AppControl_Task(void)
{
  app_refresh_encoder_inputs();
  app_update_adc_from_dma();
  app_read_limit_inputs();
  app_handle_commands();
  app_servo_control();
  if (app_home_control() != 0U)
  {
    return;
  }
  app_position_or_dac_control();
  app_auto_control();
}

/* 将硬件编码器读数写入Reg表，供上位机观察和位置环计算。 */
/* 更新某一轴的编码器寄存器。
 * axis: 轴编号；carry: 高 16 位进位；count: 当前计数；direction: 方向位。
 */
/* 更新某一轴的编码器寄存器。
 * axis: 轴编号
 * carry: 编码器高 16 位进位
 * count: 当前 16 位计数
 * direction: 方向标志，1 表示反向计数
 */
/* Copy encoder state into axis cache and Modbus registers. */
void AppControl_UpdateEncoder(AppAxisId_t axis, uint16_t carry, uint16_t count, uint8_t direction)
{
  if (axis >= APP_AXIS_COUNT)
  {
    return;
  }

  g_app_axes[axis].carry_flag = carry;
  g_app_axes[axis].raw_count = count;
  g_app_axes[axis].direction = direction;

  if (axis == APP_AXIS_X)
  {
    Reg[REG_X_ENCODER_CARRY] = carry;
    Reg[REG_X_ENCODER_COUNT] = count;
  }
  else if (axis == APP_AXIS_R)
  {
    Reg[REG_R_ENCODER_CARRY] = carry;
    Reg[REG_R_ENCODER_COUNT] = count;
  }
  else
  {
    Reg[REG_Z_ENCODER_CARRY] = carry;
    Reg[REG_Z_ENCODER_COUNT] = count;
  }
}

/* ADC平均值换算：更新电压、零点、100倍质量/流速反馈等寄存器。 */
/* 更新 ADC 原始值、电压值、质量/流速反馈寄存器。
 * adc_avg: ADC 多次采样后的平均原始值。
 */
/* 更新 ADC 平均值、换算电压和流速反馈寄存器。
 * adc_avg: ADC 多次采样后的平均原始值
 */
/* Convert averaged PB12 ADC value to Reg[52] mass feedback, using Reg[44] as zero. */
void AppControl_UpdateAdc(uint16_t adc_avg)
{
  int32_t mass_x100;

  Reg[REG_ADC_AVERAGE_RAW] = adc_avg;
  Reg[REG_ADC_VOLTAGE] = (uint16_t)(((uint32_t)adc_avg * 825U) / 1024U);

  if (Reg[REG_ADC_ZERO_VALUE] == 0U)
  {
    Reg[REG_ADC_ZERO_VALUE] = adc_avg;
  }

  mass_x100 = ((int32_t)adc_avg - (int32_t)Reg[REG_ADC_ZERO_VALUE]) * 50L / 6L;
  if (mass_x100 < 0)
  {
    mass_x100 = 0;
  }
  if (mass_x100 > 65535L)
  {
    mass_x100 = 65535L;
  }

  Reg[REG_MASS_FEEDBACK_X100] = (uint16_t)mass_x100;
  Reg[REG_MASS_INTEGER] = (uint16_t)((uint16_t)mass_x100 / 100U);
}

/* ????????????? */
/* Poll all encoder timers once. */
static void app_refresh_encoder_inputs(void)
{
  app_sync_encoder_axis(APP_AXIS_X, &htim4, REG_X_ENCODER_CARRY);
  app_sync_encoder_axis(APP_AXIS_R, &htim1, REG_R_ENCODER_CARRY);
  app_sync_encoder_axis(APP_AXIS_Z, &htim5, REG_Z_ENCODER_CARRY);
}

/* 编码器定时器溢出/下溢时更新高16位进位，形成32位位置反馈。 */
/* 定时器周期中断回调。
 * 用于维护编码器高位进位，也兼容控制节拍。
 */
/* ???????????????? 16 ????TIM8 ???????????? */
/* Timer callbacks keep encoder absolute positions fresh between main-loop passes. */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM4)
  {
    app_sync_encoder_axis(APP_AXIS_X, htim, REG_X_ENCODER_CARRY);
  }
  else if (htim->Instance == TIM1)
  {
    app_sync_encoder_axis(APP_AXIS_R, htim, REG_R_ENCODER_CARRY);
  }
  else if (htim->Instance == TIM5)
  {
    app_sync_encoder_axis(APP_AXIS_Z, htim, REG_Z_ENCODER_CARRY);
  }
  else if (htim->Instance == TIM8)
  {
    app_refresh_encoder_inputs();
  }
}
/* ??????????????????? */
/* Servo ON pins are active-low: enable -> RESET, disable -> SET. */
void AppHw_SetServo(AppAxisId_t axis, uint8_t enable)
{
  GPIO_PinState pin_state = (enable != 0U) ? GPIO_PIN_RESET : GPIO_PIN_SET;

  if (axis == APP_AXIS_X)
  {
    HAL_GPIO_WritePin(SRV_X_ON_GPIO_Port, SRV_X_ON_Pin, pin_state);
  }
  else if (axis == APP_AXIS_R)
  {
    HAL_GPIO_WritePin(SRV_R_ON_GPIO_Port, SRV_R_ON_Pin, pin_state);
  }
  else if (axis == APP_AXIS_Z)
  {
    HAL_GPIO_WritePin(SRV_Z_ON_GPIO_Port, SRV_Z_ON_Pin, pin_state);
  }
}

/* 实际DAC输出：X=hdac1 CH1，R=hdac1 CH2，Z=hdac2 CH1。 */
/* 实际 DAC 输出。
 * x/r/z: 三轴 12 位 DAC 数值。
 */
/* ?? DAC ??? */
/* Actual DAC mapping: X=DAC1_CH1, R=DAC1_CH2, Z=DAC2_CH1. */
void AppHw_SetDac(uint16_t x, uint16_t r, uint16_t z)
{
  HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, clamp_dac(x));
  HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_2, DAC_ALIGN_12B_R, clamp_dac(r));
  HAL_DAC_SetValue(&hdac2, DAC_CHANNEL_1, DAC_ALIGN_12B_R, clamp_dac(z));
}

/* ???????????? 1 ????? */
/* All home/limit inputs in this project are active-low. */
static uint8_t read_active_low_input(GPIO_TypeDef *gpio_port, uint16_t gpio_pin)
{
  return (HAL_GPIO_ReadPin(gpio_port, gpio_pin) == GPIO_PIN_RESET) ? 1U : 0U;
}

/* 原点传感器读取。 */
/* 读取某一轴原点传感器。
 * axis: 轴编号。
 */
/* ???????????? */
/* Read one axis home sensor. */
uint8_t AppHw_ReadHomeSensor(AppAxisId_t axis)
{
  if (axis == APP_AXIS_X)
  {
    return read_active_low_input(X_C_o_GPIO_Port, X_C_o_Pin);
  }
  if (axis == APP_AXIS_R)
  {
    return read_active_low_input(R_C_o_GPIO_Port, R_C_o_Pin);
  }
  if (axis == APP_AXIS_Z)
  {
    return read_active_low_input(Z_C_o_GPIO_Port, Z_C_o_Pin);
  }
  return 0U;
}

/* 左限位传感器读取。 */
/* 读取某一轴左限位传感器。
 * axis: 轴编号。
 */
/* ????????????? */
/* Read one axis left limit. */
uint8_t AppHw_ReadLeftLimit(AppAxisId_t axis)
{
  if (axis == APP_AXIS_X)
  {
    return read_active_low_input(X_L_o_GPIO_Port, X_L_o_Pin);
  }
  if (axis == APP_AXIS_R)
  {
    return read_active_low_input(R_L_o_GPIO_Port, R_L_o_Pin);
  }
  if (axis == APP_AXIS_Z)
  {
    return read_active_low_input(Z_L_O_GPIO_Port, Z_L_O_Pin);
  }
  return 0U;
}

/* 右限位传感器读取。 */
/* 读取某一轴右限位传感器。
 * axis: 轴编号。
 */
/* ????????????? */
/* Read one axis right limit. */
uint8_t AppHw_ReadRightLimit(AppAxisId_t axis)
{
  if (axis == APP_AXIS_X)
  {
    return read_active_low_input(X_R_o_GPIO_Port, X_R_o_Pin);
  }
  if (axis == APP_AXIS_R)
  {
    return read_active_low_input(R_R_o_GPIO_Port, R_R_o_Pin);
  }
  if (axis == APP_AXIS_Z)
  {
    return read_active_low_input(Z_R_o_GPIO_Port, Z_R_o_Pin);
  }
  return 0U;
}

/* ??????? */
/* System reset command from Reg[54]. */
void AppHw_SystemReset(void)
{
  NVIC_SystemReset();
}

/* ?????????????? */
/* Reserved hook for Reg[48] data-store trigger. */
void AppHw_DataStoreTrigger(void)
{
}
