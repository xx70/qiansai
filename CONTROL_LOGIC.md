# RS485 Modbus 控制逻辑说明

本文档说明当前工程的 RS485 Modbus 通信、寄存器映射、速度模式、位置闭环、编码器反馈、自动运行和安全保护逻辑。

## 1. 程序总体结构

当前工程使用 USART3 + RS485 作为 Modbus RTU 从站通信接口。上位机通过 03/04/06/10 功能码读写保持寄存器 `Reg[100]`。

核心文件：

- `Core/Src/rs485_modbus_test.c`：当前正在使用的 Modbus RTU 从站协议，不使用旧工程的 Modbus 协议栈。
- `Core/Inc/rs485_modbus_test.h`：Modbus 参数、寄存器地址宏和 `Reg[100]` 声明。
- `Core/Src/app_control.c`：三轴控制逻辑、速度模式、位置闭环、自动运行、限位保护和硬件输出。
- `Core/Src/tim.c`：编码器定时器和控制节拍定时器初始化。
- `Core/Src/main.c`：外设初始化、Modbus 初始化、控制任务循环。

主循环逻辑：

```c
while (1)
{
  AppControl_Task();
  RS485_ModbusSlave_Task();
}
```

`AppControl_Task()` 负责控制计算，`RS485_ModbusSlave_Task()` 负责上位机通信。

## 2. 硬件对应关系

硬件引脚按旧工程 `C:\Users\sxy\Desktop\bisai\rs485` 对齐。

### 2.1 RS485

- USART3_TX：PC10
- USART3_RX：PC11
- RS485 方向控制：PA15
- PA15 = 0：接收
- PA15 = 1：发送

### 2.2 伺服使能

旧工程为低电平使能：

| 轴 | 引脚 | 使能电平 |
| --- | --- | --- |
| X | PC4 | 低电平 |
| R | PB0 | 低电平 |
| Z | PB2 | 低电平 |

### 2.3 DAC 输出

DAC 为 12 位输出，范围 0 到 4095，中点 2048。

| 轴 | DAC通道 | 引脚 |
| --- | --- | --- |
| X | DAC1_CH1 | PA4 |
| R | DAC1_CH2 | PA5 |
| Z | DAC2_CH1 | PA6 |

### 2.4 编码器

| 轴 | 定时器 | 通道引脚 | 寄存器 |
| --- | --- | --- | --- |
| X | TIM4 | PB6/PB7 | Reg[19]/Reg[20] |
| R | TIM1 | PC0/PC1 | Reg[15]/Reg[16] |
| Z | TIM5 | PA0/PA1 | Reg[11]/Reg[12] |

当前计数寄存器是 16 位定时器计数，进位寄存器是软件维护的高 16 位。完整反馈值计算为：

```text
feedback = carry * 65536 + encoder_count
```

### 2.5 原点和限位

传感器按旧工程逻辑为低电平触发，程序内部用 `1` 表示触发。

| 轴 | 原点 | 左限位 | 右限位 |
| --- | --- | --- | --- |
| X | PB13 | PB14 | PB15 |
| R | PA9 | PA10 | PA11 |
| Z | PC7 | PC8 | PC9 |

## 3. 主要寄存器

| 寄存器 | 含义 |
| --- | --- |
| Reg[2] | X轴 DAC 输出 |
| Reg[3] | R轴 DAC 输出 |
| Reg[4] | Z轴 DAC 输出 |
| Reg[8] | X轴伺服使能 |
| Reg[9] | R轴伺服使能 |
| Reg[10] | Z轴伺服使能 |
| Reg[11]/Reg[12] | Z轴编码器进位/当前计数 |
| Reg[14] | Z轴目标位置 |
| Reg[15]/Reg[16] | R轴编码器进位/当前计数 |
| Reg[18] | R轴目标角度 |
| Reg[19]/Reg[20] | X轴编码器进位/当前计数 |
| Reg[22] | X轴目标位置 |
| Reg[23] | 控制模式，0为位置模式，非0为直接DAC/速度模式 |
| Reg[27] | 回零指令 |
| Reg[28] | 期望流速或目标反馈值 |
| Reg[29] | 自动运行指令 |
| Reg[30]/Reg[31]/Reg[32] | 自动模式 X/R/Z 初始值 |
| Reg[36] | 当前R轴角度 |
| Reg[37] | R轴角度增量 |
| Reg[45]/Reg[46]/Reg[47] | X/R/Z 最大 DAC 偏移或速度限幅 |
| Reg[49]/Reg[50]/Reg[51] | 流速 PID 的 Kp/Ki/Kd |
| Reg[52] | 100倍质量/流速反馈 |
| Reg[67] | 流速 PID 输出分母 |
| Reg[68] | 流速误差限幅 |
| Reg[70]/Reg[71]/Reg[72] | X/R/Z 编码器比例 |

## 4. 速度模式

速度模式由 `Reg[23] != 0` 进入。此时上位机直接写 DAC 输出寄存器：

```text
Reg[2] = X轴DAC
Reg[3] = R轴DAC
Reg[4] = Z轴DAC
```

程序会先判断对应轴是否允许输出：

```text
允许输出 = 伺服已使能 && 左右限位未触发
```

如果允许输出，则写入 DAC；如果不允许，DAC 强制回中点：

```text
DAC = 2048
```

速度模式调试建议：

1. 写 `Reg[23] = 1`。
2. 写对应伺服使能，例如 X 轴 `Reg[8] = 1`。
3. 写 `Reg[2] = 2048`，确认 PA4 为中点电压。
4. 写 `Reg[2] = 2100` 或 `Reg[2] = 1900`，观察 X 轴速度方向。

## 5. 位置模式

位置模式由 `Reg[23] = 0` 进入。此时上位机写目标位置，程序自动计算 DAC 输出。

### 5.1 X轴位置计算

X轴目标寄存器：

```text
target_pos = Reg[22]
```

旧工程以 `100 mm` 为零点，比例默认：

```text
1000 encoder_count = 1 mm
```

目标编码器绝对值：

```text
target_count = 1000 * (target_pos - 100) + 101 * 65536
```

实际反馈：

```text
feedback = Reg[19] * 65536 + Reg[20]
```

偏差：

```text
bias = target_count - feedback
```

偏差限幅：

```text
bias = limit(bias, -200, 200)
```

输出：

```text
out = bias
out = limit(out, -50, 50)
Reg[2] = 2048 + out
```

### 5.2 R轴位置计算

R轴目标寄存器：

```text
target_angle = Reg[18]
```

旧工程以 `90度` 为零点，默认：

```text
4000 encoder_count = 1 degree
```

目标编码器绝对值：

```text
target_count = 4000 * (target_angle - 90) + 2 * 65536
```

实际反馈：

```text
feedback = Reg[15] * 65536 + Reg[16]
```

R轴可选滤波：

```text
filter = (Reg[63] * old_filter + (100 - Reg[63]) * feedback) / 100
bias = target_count - filter
```

偏差限幅：

```text
bias = limit(bias, -500, 500)
```

输出限幅由 `Reg[46]` 或默认速度限制决定：

```text
out = limit(bias, -R_speed_limit, R_speed_limit)
Reg[3] = 2048 + out
```

### 5.3 Z轴位置计算

Z轴目标寄存器：

```text
target_pos = Reg[14]
```

旧工程以 `100 mm` 为零点，方向与 X 轴相反，默认：

```text
2000 encoder_count = 1 mm
```

目标编码器绝对值：

```text
target_count = 2000 * (100 - target_pos) + 101 * 65536
```

实际反馈：

```text
feedback = Reg[11] * 65536 + Reg[12] + 3
```

偏差和输出：

```text
bias = target_count - feedback
bias = limit(bias, -500, 500)
out = limit(bias, -800, 800)
Reg[4] = 2048 + out
```

## 6. 编码器进位逻辑

TIM1、TIM4、TIM5 工作在编码器模式。每个定时器当前计数是 16 位，因此软件用 `carry` 扩展成高位。

中断触发时判断方向：

```text
if counting_down:
    carry--
else:
    carry++
```

然后写入对应寄存器：

```text
X: Reg[19] = carry, Reg[20] = current_count
R: Reg[15] = carry, Reg[16] = current_count
Z: Reg[11] = carry, Reg[12] = current_count
```

如果上位机读这些寄存器不变化，优先检查：

1. 编码器 A/B 相是否接到对应引脚。
2. TIM 对应引脚是否确实为复用功能。
3. 电机运动时 A/B 相是否有脉冲。
4. 编码器电源和地是否可靠。
5. 是否因为伺服未使能或限位触发，轴没有真正运动。

## 7. 自动运行逻辑

自动运行由 `Reg[29] = 1` 启动。自动模式中 R 轴为主动轴，X/Z 轴根据 R 轴角度做几何补偿。

### 7.1 R轴角度增量

如果 `Reg[28] != 0`，说明有目标流速或目标反馈值，程序使用增量式 PID 计算 R 轴角度增量：

```text
error = Reg[28] - Reg[52]
error = limit(error, -Reg[68], Reg[68])

delta_out += (Kp * (error - last_error)
              + Ki * error
              + Kd * (error - 2 * last_error + last_last_error)) / Reg[67]
```

其中：

```text
Kp = Reg[49]
Ki = Reg[50]
Kd = Reg[51]
```

输出限幅：

```text
0 <= delta_out <= Reg[71] * (90 - Reg[31])
```

最后：

```text
Reg[37] = delta_out / Reg[71]
```

如果 `Reg[28] = 0`，则不使用流速闭环，直接用上位机写入的 `Reg[37]`：

```text
R_angle_increase = Reg[71] * Reg[37]
```

### 7.2 自动模式R轴目标

```text
R_angle_count = Reg[71] * (90 + Reg[31]) + R_angle_increase
```

`Reg[31]` 是自动模式 R 轴初始角度。

### 7.3 当前R轴角度

```text
theta_count = Reg[15] * 65536 + Reg[16] - 2 * 65536
Reg[36] = theta_count / Reg[71]
```

### 7.4 X/Z从动轴几何补偿

当当前 R 轴角度大于等于初始角度 `Reg[31]` 时，开始计算 X/Z 补偿。

设：

```text
D = 142.76
phi = 0.2831 rad
theta = 当前R轴角度
theta0 = Reg[31]
```

X 轴补偿：

```text
X_increase =
  -D * Reg[70] * cos(theta0 * DEG_TO_RAD - phi)
  +D * Reg[70] * cos(theta  * DEG_TO_RAD - phi)
```

Z 轴补偿：

```text
Z_increase =
  -D * Reg[72] * sin(theta0 * DEG_TO_RAD - phi)
  +D * Reg[72] * sin(theta  * DEG_TO_RAD - phi)
```

自动模式 X/Z 目标：

```text
X_distance_count = Reg[70] * (100 + Reg[30]) - X_increase
Z_distance_count = Reg[72] * (100 - Reg[32]) + Z_increase
```

然后分别进入 X/Z 位置闭环。

## 8. 安全保护

每个控制周期都会读取限位输入：

```text
home_sensor
left_limit_sensor
right_limit_sensor
```

左右限位触发时：

1. 对应轴伺服使能寄存器清零。
2. 对应轴伺服输出关闭。
3. 对应轴 DAC 回中点 2048。

这可以避免到达限位后控制环继续给运动输出。

## 9. 调试建议

### 9.1 先确认通信

读取 `Reg[0]` 或写入 `Reg[23]`，确认上位机能正常读写。

### 9.2 再确认速度模式

```text
Reg[23] = 1
Reg[8] = 1
Reg[2] = 2048, 2100, 1900
```

确认 X 轴 DAC 和运动方向正常。

### 9.3 再确认编码器

手动转动或低速运行轴，读取：

```text
X: Reg[19], Reg[20]
R: Reg[15], Reg[16]
Z: Reg[11], Reg[12]
```

至少当前计数寄存器应变化。若完全不变，位置闭环不能正常工作。

### 9.4 最后测试位置模式

```text
Reg[23] = 0
Reg[8] = 1
Reg[22] = 目标X位置
```

观察：

- `Reg[20]` 是否随运动变化。
- `Reg[2]` 是否从 2048 偏移，并在接近目标后回到 2048 附近。
- 限位触发后 `Reg[8]` 是否变为 0，`Reg[2]` 是否回到 2048。

R/Z 同理。

## 10. 软件模块详细设计

本节依据总体框图，从顶层调度、通信接口、控制算法、编码器反馈、硬件输出到底层外设驱动逐级说明软件设计。系统采用“寄存器表作为数据中心”的结构：上位机通过 RS485 Modbus 读写 `Reg[100]`，控制任务周期性读取寄存器、编码器和限位传感器，计算三轴 DAC 输出并驱动伺服。

### 10.1 软件总体框图

```mermaid
flowchart TD
  PC["上位机 / 触摸屏"] -->|Modbus RTU: 03/04/06/10| RS485["RS485 + USART3"]
  RS485 --> MODBUS["Modbus 从站模块\nrs485_modbus_test.c"]
  MODBUS <--> REG["保持寄存器表 Reg[100]"]

  REG --> CTRL["控制调度模块\nAppControl_Task"]
  ENC["编码器采集\nTIM1/TIM4/TIM5"] --> CTRL
  LIM["原点 / 左右限位输入\nGPIO"] --> CTRL
  ADC["ADC 采样接口\nAppControl_UpdateAdc"] --> REG

  CTRL --> PID["位置环 / 流速PID / 自动几何补偿"]
  PID --> SAFE["伺服与限位安全门控"]
  SAFE --> DAC["DAC 输出\nX/R/Z"]
  SAFE --> SERVO["伺服使能输出\nX/R/Z"]
  DAC --> ACT["三轴执行机构"]
  SERVO --> ACT
  ACT --> ENC
```

### 10.2 模块分层设计

| 层级 | 模块/文件 | 具体设计说明 | 关键输入 | 关键输出 |
| --- | --- | --- | --- | --- |
| 顶层调度层 | `Core/Src/main.c` | 完成 HAL、时钟、GPIO、DAC、TIM、USART3 初始化；启动编码器和定时器；在主循环中依次执行控制任务与 Modbus 从站任务。 | 上电复位、外设初始化结果 | 主循环调度、外设句柄 `huart3/hdac1/hdac2/htimx` |
| 通信寄存器层 | `Core/Src/rs485_modbus_test.c`、`Core/Inc/rs485_modbus_test.h` | 实现 Modbus RTU 从站，支持 03/04 读寄存器、06 写单寄存器、10 写多寄存器；所有控制命令和状态均通过 `Reg[100]` 交换。 | USART3 接收帧、CRC、从站地址 | `Reg[]` 更新、响应帧、通信状态计数 |
| 控制决策层 | `Core/Src/app_control.c` | 以 `AppControl_Task()` 为入口，完成编码器刷新、限位读取、命令处理、伺服使能、回零、位置/速度控制和自动运行控制。 | `Reg[]`、编码器计数、限位/原点、ADC反馈 | `Reg[2]/[3]/[4]`、DAC 实际输出、伺服使能 |
| 编码器反馈层 | `Core/Src/tim.c`、`Core/Src/stm32g4xx_it.c`、`app_sync_encoder_axis()` | TIM1/TIM4/TIM5 工作在编码器模式，软件维护高位计数，将 16 位定时器计数扩展为 32 位绝对位置。 | TIM 当前计数、上次计数、方向差值 | `Reg[11]/[12]`、`Reg[15]/[16]`、`Reg[19]/[20]` |
| 安全与硬件抽象层 | `AppHw_*` 系列函数 | 屏蔽 GPIO/DAC 具体引脚，提供伺服使能、DAC 输出、限位读取、系统复位等硬件接口；安全门控保证未使能或限位触发时 DAC 回中点。 | 轴编号、使能命令、DAC 数值、GPIO 状态 | 伺服引脚电平、DAC 电压、传感器触发值 |
| 底层外设层 | HAL/CubeMX 初始化函数 | 配置系统时钟、GPIO、DAC、USART3、编码器定时器和周期定时器。 | MCU 硬件资源 | 外设可用状态、中断入口 |

### 10.3 顶层函数流程

#### 10.3.1 `main()`

```mermaid
flowchart TD
  A["main() 入口"] --> B["HAL_Init()"]
  B --> C["SystemClock_Config()"]
  C --> D["MX_GPIO_Init()"]
  D --> E["MX_DAC1_Init() / MX_DAC2_Init()"]
  E --> F["MX_TIM4/1/5_Init()\n编码器定时器"]
  F --> G["MX_USART3_UART_Init()"]
  G --> H["MX_TIM8/16/17_Init()\n周期定时器"]
  H --> I["RS485_ModbusTest_Init()\n清零 Reg 并置接收模式"]
  I --> J["AppControl_Init()\n写入默认寄存器和控制初值"]
  J --> K["启动 TIM 中断和编码器"]
  K --> L{"while(1)"}
  L --> M["AppControl_Task()"]
  M --> N["RS485_ModbusSlave_Task()"]
  N --> L
```

| 函数 | 关键输入 | 关键输出/影响 |
| --- | --- | --- |
| `main()` | 上电复位、CubeMX 外设配置 | 初始化系统并进入主循环 |
| `SystemClock_Config()` | HSE、PLL 参数 | 系统时钟、AHB/APB 时钟 |
| `MX_GPIO_Init()` | 引脚宏、GPIO 模式 | RS485_DE、伺服使能、限位/原点输入、DAC 模拟引脚 |
| `MX_DAC1_Init()` | DAC1 配置 | X轴 `DAC1_CH1`、R轴 `DAC1_CH2` 初始为 2048 |
| `MX_DAC2_Init()` | DAC2 配置 | Z轴 `DAC2_CH1` 初始为 2048 |
| `MX_USART3_UART_Init()` | 115200、8N1 | USART3 用于 RS485 Modbus |

### 10.4 通信模块设计

通信模块将 RS485 报文转换为对 `Reg[100]` 的读写。`Reg[]` 是上位机、控制算法、编码器反馈之间的共享数据接口。

#### 10.4.1 `RS485_ModbusTest_Init()`

```mermaid
flowchart TD
  A["RS485_ModbusTest_Init()"] --> B["Reg[0..99] 清零"]
  B --> C["RS485_SetRxMode()\nDE=0 接收模式"]
  C --> D["UART3_ClearRx()\n清空残留接收数据和错误标志"]
  D --> E["记录轮询起始 tick"]
```

| 关键输入 | 关键输出 |
| --- | --- |
| `Reg[]`、USART3、RS485_DE 引脚 | `Reg[] = 0`，RS485 进入接收模式，清空 UART 接收状态 |

#### 10.4.2 `RS485_ModbusSlave_Task()`

```mermaid
flowchart TD
  A["RS485_ModbusSlave_Task()"] --> B["RS485_ReceiveModbusRequest()"]
  B --> C{"rx_len == 0?"}
  C -->|是| Z["返回，等待下一轮"]
  C -->|否| D["保存调试数据\nRS485_SaveRxDebug()"]
  D --> E{"长度 >= 4?"}
  E -->|否| ERR1["状态=FRAME_ERROR\n错误计数++"]
  E -->|是| F{"地址为本机ID或广播0?"}
  F -->|否| Z
  F -->|是| G["Modbus_Crc16() 校验"]
  G --> H{"CRC 正确?"}
  H -->|否| ERR2["状态=CRC_ERROR\n错误计数++"]
  H -->|是| I{"功能码"}
  I -->|0x03| J["RS485_HandleReadHoldingRegs()"]
  I -->|0x04| K["RS485_HandleReadInputRegs()"]
  I -->|0x06| L["RS485_HandleWriteSingleReg()"]
  I -->|0x10| M["RS485_HandleWriteMultipleRegs()"]
  I -->|其他| N["RS485_SendException(0x01)"]
  J --> O["更新通信状态和计数"]
  K --> O
  L --> O
  M --> O
  N --> O
```

| 函数 | 关键输入变量 | 关键输出变量 |
| --- | --- | --- |
| `RS485_ReceiveModbusRequest(rx_buf, rx_buf_size)` | USART3 字节流、功能码、超时时间 | `rx_buf[]`、`rx_len` |
| `RS485_SaveRxDebug(rx_buf, rx_len)` | 接收帧 | `g_rs485_modbus_last_rx_len`、`g_rs485_modbus_last_rx_data[]` |
| `Modbus_Crc16(data, len)` | 待校验数据 | CRC16 校验值 |
| `RS485_HandleReadHoldingRegs(rx_buf, rx_len)` | 起始地址、寄存器数量、`Reg[]` | 读响应帧、`g_rs485_modbus_last_value` |
| `RS485_HandleReadInputRegs(rx_buf, rx_len)` | 同 0x03 | 当前工程复用保持寄存器读函数 |
| `RS485_HandleWriteSingleReg(rx_buf, rx_len)` | 寄存器地址、写入值 | `Reg[addr]`、回显响应帧 |
| `RS485_HandleWriteMultipleRegs(rx_buf, rx_len)` | 起始地址、数量、字节数、数据区 | 连续更新 `Reg[start+i]`、写响应帧 |
| `RS485_SendException(slave_id, function_code, exception_code)` | 异常码 | 异常响应帧、`g_rs485_modbus_last_exception` |
| `RS485_SendFrame(tx_buf, tx_len)` | 待发送帧 | RS485_DE 发送/接收切换、`g_rs485_modbus_tx_count` |
| `UART3_ClearRx()` | USART3 状态 | 清除 RXNE 和错误标志 |

### 10.5 控制模块设计

#### 10.5.1 `AppControl_Init()`

```mermaid
flowchart TD
  A["AppControl_Init()"] --> B["清除三轴 home_flag / srv_state"]
  B --> C["app_set_default_regs()\n写默认比例、PID、限幅、目标值"]
  C --> D["设置三轴默认速度限幅 v_speed"]
  D --> E["从 Reg 读取编码器进位初值\n写入 g_app_axes[].carry_flag"]
```

| 关键输入 | 关键输出 |
| --- | --- |
| `Reg[]` 初始状态 | 默认寄存器、`g_app_axes[].v_speed`、`g_app_axes[].carry_flag` |

`app_set_default_regs()` 写入的关键默认值包括：X/R/Z 编码器比例 `Reg[70]/[71]/[72]`、流速 PID 参数 `Reg[49]/[50]/[51]/[67]/[68]`、三轴 DAC 限幅 `Reg[45]/[46]/[47]`、初始目标位置和自动模式初值。

#### 10.5.2 `AppControl_Task()`

```mermaid
flowchart TD
  A["AppControl_Task()"] --> B["app_refresh_encoder_inputs()"]
  B --> C["app_read_limit_inputs()"]
  C --> D["app_handle_commands()"]
  D --> E["app_servo_control()"]
  E --> F["app_home_control()"]
  F --> G{"正在回零?"}
  G -->|是| Z["返回\n本周期由回零逻辑接管 DAC"]
  G -->|否| H["app_position_or_dac_control()"]
  H --> I["app_auto_control()"]
```

| 步骤 | 设计说明 | 关键输入 | 关键输出 |
| --- | --- | --- | --- |
| 编码器刷新 | 将 TIM 计数转换为 32 位反馈并写入寄存器 | TIM1/TIM4/TIM5 当前计数 | 编码器进位和当前计数寄存器 |
| 限位读取 | 读取三轴原点、左右限位 | GPIO 输入 | `g_app_axes[].home_sensor/left_limit_sensor/right_limit_sensor` |
| 命令处理 | 处理复位、数据存储、自动结束调试命令 | `Reg[48]`、`Reg[54]`、`Reg[56]` | 复位动作、清命令、延时关闭伺服 |
| 伺服控制 | 根据使能寄存器和限位状态开关伺服 | `Reg[8]/[9]/[10]`、限位状态 | 伺服 GPIO、`g_app_axes[].srv_state` |
| 回零控制 | 回零命令优先级最高，未完成时接管 DAC | `Reg[27]`、原点传感器 | 回零 DAC、编码器基准、`home_flag` |
| 位置/速度控制 | 根据 `Reg[23]` 选择直接 DAC 或位置环 | 目标寄存器、编码器反馈、使能状态 | `Reg[2]/[3]/[4]`、DAC 输出 |
| 自动运行 | R 轴主动，X/Z 轴随动几何补偿 | `Reg[29]`、`Reg[28]`、R 轴反馈 | 自动目标和三轴 DAC |

### 10.6 编码器反馈模块设计

#### 10.6.1 `app_refresh_encoder_inputs()` 与 `app_sync_encoder_axis()`

```mermaid
flowchart TD
  A["app_refresh_encoder_inputs()"] --> B["同步 X: TIM4 -> Reg[19]/Reg[20]"]
  B --> C["同步 R: TIM1 -> Reg[15]/Reg[16]"]
  C --> D["同步 Z: TIM5 -> Reg[11]/Reg[12]"]

  subgraph SYNC["app_sync_encoder_axis(axis, htim, reg_index)"]
    S1["读取 curr = TIM counter"] --> S2{"该轴首次同步?"}
    S2 -->|是| S3["初始化 last_count 和 abs_count"]
    S3 --> S4["AppControl_UpdateEncoder() 写入寄存器"]
    S2 -->|否| S5["diff = curr - last_count"]
    S5 --> S6{"是否跨 16 位边界?"}
    S6 -->|diff > 32767| S7["diff -= 65536"]
    S6 -->|diff < -32768| S8["diff += 65536"]
    S6 -->|否| S9["保持 diff"]
    S7 --> S10["abs_count += diff"]
    S8 --> S10
    S9 --> S10
    S10 --> S11["更新 carry = abs_count >> 16"]
    S11 --> S4
  end
```

| 函数 | 关键输入变量 | 关键输出变量 |
| --- | --- | --- |
| `app_refresh_encoder_inputs()` | `htim4/htim1/htim5` | 三轴编码器寄存器刷新 |
| `app_sync_encoder_axis(axis, htim, reg_index)` | `axis`、`TIM counter`、`s_encoder_last_count[]`、`s_encoder_abs_count[]` | `s_encoder_abs_count[]`、`g_app_axes[].carry_flag`、`Reg[carry/count]` |
| `AppControl_UpdateEncoder(axis, carry, count, direction)` | 轴号、高16位、低16位、方向 | `g_app_axes[].raw_count/direction/carry_flag`、对应 `Reg[]` |
| `app_reset_encoder_axis(axis, htim, carry)` | 轴号、定时器、回零基准进位 | 定时器计数清零、绝对计数重置、PID 状态清零 |

### 10.7 限位、伺服和安全输出设计

#### 10.7.1 `app_read_limit_inputs()`、`app_servo_control()`、`app_safe_axis_dac()`

```mermaid
flowchart TD
  A["app_read_limit_inputs()"] --> B["读取 X/R/Z 原点"]
  B --> C["读取 X/R/Z 左限位"]
  C --> D["读取 X/R/Z 右限位"]
  D --> E["app_servo_control()"]
  E --> F{"某轴左右限位触发?"}
  F -->|是| G["清对应 Reg[servo_enable]\n强制 enable=0"]
  F -->|否| H["enable = Reg[servo_enable] != 0"]
  G --> I["AppHw_SetServo(axis, enable)"]
  H --> I
  I --> J["app_safe_axis_dac(axis, value)"]
  J --> K{"伺服已使能且无限位?"}
  K -->|是| L["clamp_dac(value)"]
  K -->|否| M["返回 2048 中点"]
```

| 函数 | 关键输入变量 | 关键输出变量 |
| --- | --- | --- |
| `app_read_limit_inputs()` | GPIO 输入 | `g_app_axes[].home_sensor/left_limit_sensor/right_limit_sensor` |
| `app_servo_control()` | `Reg[8]/[9]/[10]`、限位状态 | `g_app_axes[].srv_state`、伺服使能 GPIO、限位时清使能寄存器 |
| `app_axis_limit_active(axis)` | `g_app_axes[axis].left/right_limit_sensor` | 限位触发标志 |
| `app_axis_can_drive(axis)` | `srv_state`、限位触发标志 | 是否允许输出运动 DAC |
| `app_safe_axis_dac(axis, value)` | 轴状态、期望 DAC | 安全后的 DAC，必要时回 2048 |
| `clamp_dac(value)` | 任意整型 DAC 值 | 限制在 0 到 4095 |

### 10.8 回零模块设计

#### 10.8.1 `app_home_control()` 与 `app_finish_home_axis()`

```mermaid
flowchart TD
  A["app_home_control()"] --> B{"Reg[27] == 0?"}
  B -->|是| C["清 s_last_home_command\n返回 0"]
  B -->|否| D{"本次命令刚开始?"}
  D -->|是| E["清三轴 home_flag"]
  D -->|否| F["逐轴判断"]
  E --> F
  F --> G{"某轴 home_flag == 0?"}
  G -->|否| H{"三轴均完成?"}
  G -->|是| I{"原点传感器触发?"}
  I -->|否| J["输出固定回零 DAC\nX=1848 R=1548 Z=1748"]
  I -->|是| K["app_finish_home_axis(axis)"]
  K --> L["重置编码器基准\n写目标位置\n置 home_flag=1"]
  J --> H
  L --> H
  H -->|是| M["返回 0\n退出回零接管"]
  H -->|否| N["AppHw_SetDac()\n返回 1"]
```

| 函数 | 关键输入变量 | 关键输出变量 |
| --- | --- | --- |
| `app_home_control()` | `Reg[27]`、三轴原点传感器、`home_flag` | 回零 DAC、`home_flag`、返回值 1 表示本周期由回零逻辑接管 |
| `app_finish_home_axis(axis)` | 轴号、原点触发状态 | 编码器基准、目标寄存器、对应 DAC 寄存器、`home_flag=1` |
| `app_reset_encoder_axis(axis, htim, carry)` | 回零后应使用的高16位基准 | TIM 计数清零、`s_encoder_abs_count[]` 重置、PID 状态重置 |

### 10.9 位置模式和直接 DAC 模式设计

#### 10.9.1 `app_position_or_dac_control()`

```mermaid
flowchart TD
  A["app_position_or_dac_control()"] --> B{"Reg[23] != 0?"}
  B -->|是：直接DAC/速度模式| C["读取 Reg[2]/[3]/[4]"]
  C --> D["app_safe_axis_dac() 安全门控"]
  D --> E["AppHw_SetDac() 输出"]
  E --> Z["返回"]
  B -->|否：位置闭环模式| F["读取目标\nX=Reg[22], R=Reg[18], Z=Reg[14]"]
  F --> G["set_x_position()"]
  G --> H["set_r_position()"]
  H --> I["set_z_position()"]
  I --> J["三轴 app_safe_axis_dac()"]
  J --> K["写 Reg[2]/[3]/[4]"]
  K --> L["AppHw_SetDac() 输出"]
```

| 模式 | 关键输入 | 关键输出 |
| --- | --- | --- |
| 直接 DAC/速度模式 | `Reg[23] != 0`、`Reg[2]/[3]/[4]`、伺服/限位状态 | 安全后的三轴 DAC |
| 位置闭环模式 | `Reg[22]`、`Reg[18]`、`Reg[14]`、编码器反馈 | 由位置环计算的 `Reg[2]/[3]/[4]` |

#### 10.9.2 三轴位置换算与 `axis_position_pid()`

```mermaid
flowchart TD
  A["set_x/r/z_position()"] --> B["将物理目标换算为目标编码器绝对值"]
  B --> C["axis_position_pid()"]
  C --> D["feedback = carry * 65536 + encoder"]
  D --> E{"轴为 Z?"}
  E -->|是| F["feedback += 3"]
  E -->|否| G["保持 feedback"]
  F --> H{"轴为 R?"}
  G --> H
  H -->|是| I["按 Reg[63] 对反馈滤波"]
  H -->|否| J["直接计算 bias = target - feedback"]
  I --> K["bias = target - filter"]
  J --> L["bias 限幅"]
  K --> L
  L --> M["out = gain * bias"]
  M --> N["out 限幅"]
  N --> O["返回 2048 + out"]
```

| 函数 | 目标换算 | 关键输入 | 关键输出 |
| --- | --- | --- | --- |
| `set_x_position(target_pos, carry, encoder)` | `1000*(target_pos-100)+101*65536` | `Reg[22]`、`Reg[19]/[20]` | X 轴 DAC 计算值 |
| `set_r_position(target_angle, carry, encoder)` | `4000*(target_angle-90)+2*65536` | `Reg[18]`、`Reg[15]/[16]`、`g_app_axes[R].v_speed` | R 轴 DAC 计算值 |
| `set_z_position(target_pos, carry, encoder)` | `2000*(100-target_pos)+101*65536` | `Reg[14]`、`Reg[11]/[12]` | Z 轴 DAC 计算值 |
| `axis_position_pid(axis, target_count, carry, encoder, bias_limit, gain, max_out)` | 通用 P 环 | 目标绝对计数、反馈高低16位、限幅参数、滤波参数 | `g_app_pid[axis]`、`2048 + out` |

### 10.10 自动运行模块设计

自动运行由 `Reg[29]` 控制。R 轴作为主动轴，X/Z 根据 R 轴当前角度做几何补偿；当 `Reg[28] != 0` 时，R 轴角度增量由流速/质量反馈闭环生成，否则直接采用上位机写入的 `Reg[37]`。

#### 10.10.1 `app_auto_control()`

```mermaid
flowchart TD
  A["app_auto_control()"] --> B{"Reg[28] != 0?"}
  B -->|是| C["读取 Reg[45]/[46]/[47]\n更新三轴速度限幅"]
  C --> D["set_angle_pi(Reg[28], Reg[52])"]
  D --> E["Reg[37] = R角度增量 / Reg[71]"]
  B -->|否| F["s_r_angle_increase = Reg[71] * signed(Reg[37])"]
  E --> G{"Reg[29] == 0?"}
  F --> G
  G -->|是| Z["返回"]
  G -->|否| H["计算 R 轴目标角度计数"]
  H --> I["根据 R 编码器反馈计算 Reg[36] 当前角度"]
  I --> J{"Reg[36] >= Reg[31]?"}
  J -->|是| K["计算 X/Z 几何补偿量"]
  J -->|否| L["保持上一次补偿量"]
  K --> M["计算 X/Z 自动目标距离计数"]
  L --> M
  M --> N{"R/X/Z 是否已回零且允许驱动?"}
  N -->|是| O["set_r_angle_count()\nset_x_distance()\nset_z_distance()"]
  N -->|否| P["对应轴 DAC=2048"]
  O --> Q["写 Reg[2]/[3]/[4]\nAppHw_SetDac()"]
  P --> Q
```

| 变量 | 含义 |
| --- | --- |
| `Reg[29]` | 自动运行启动命令 |
| `Reg[28]` | 期望流速或目标反馈；非0时启用流速/质量闭环 |
| `Reg[52]` | 100 倍质量/流速反馈 |
| `Reg[30]/[31]/[32]` | 自动模式 X/R/Z 初始位置或角度 |
| `Reg[36]` | 当前 R 轴角度 |
| `Reg[37]` | R 轴角度增量 |
| `s_r_angle_count` | 自动模式 R 轴目标编码器计数 |
| `s_x_distance_count`、`s_z_distance_count` | 自动模式 X/Z 目标距离计数 |
| `s_x_distance_increase`、`s_z_distance_increase` | X/Z 几何补偿量 |

#### 10.10.2 `set_angle_pi()`

```mermaid
flowchart TD
  A["set_angle_pi(target, feedback)"] --> B["bias = target - feedback"]
  B --> C["按 Reg[68] 限幅 bias"]
  C --> D["增量式 PID\nKp=Reg[49], Ki=Reg[50], Kd=Reg[51]"]
  D --> E["除以 Reg[67] 得到增量"]
  E --> F["累加到 s_r_angle_increase"]
  F --> G["更新 last_bias / last_last_bias"]
  G --> H["按 Reg[71]*(90-Reg[31]) 限制输出上限"]
  H --> I["限制输出不小于0"]
  I --> J["返回 s_r_angle_increase"]
```

| 函数 | 关键输入变量 | 关键输出变量 |
| --- | --- | --- |
| `set_angle_pi(target, feedback)` | `Reg[28]`、`Reg[52]`、`Reg[49]/[50]/[51]/[67]/[68]` | `s_r_angle_increase`、R 轴 PID 历史误差 |
| `set_r_angle_count(target_count, carry, encoder)` | 自动 R 轴目标、R 编码器反馈、`Reg[71]` | R 轴 DAC |
| `set_x_distance(target_count, carry, encoder)` | 自动 X 目标、X 编码器反馈、`Reg[70]` | X 轴 DAC |
| `set_z_distance(target_count, carry, encoder)` | 自动 Z 目标、Z 编码器反馈、`Reg[72]` | Z 轴 DAC |

### 10.11 ADC/流速反馈接口设计

当前代码提供 `AppControl_UpdateAdc()` 作为 ADC 平均值写入接口，用于把外部采样值换算为电压、质量整数和流速/质量反馈寄存器。该接口需要由 ADC 采样任务或中断在获得平均值后调用。

```mermaid
flowchart TD
  A["AppControl_UpdateAdc(adc_avg)"] --> B["Reg[43] = adc_avg"]
  B --> C["Reg[0] = adc_avg * 825 / 1024"]
  C --> D{"Reg[44] == 0?"}
  D -->|是| E["Reg[44] = adc_avg\n记录零点"]
  D -->|否| F["保持零点"]
  E --> G["feedback = (adc_avg - Reg[44]) * 50 / 6"]
  F --> G
  G --> H{"feedback < 0?"}
  H -->|是| I["feedback = 0"]
  H -->|否| J["保持 feedback"]
  I --> K["Reg[52] = feedback\nReg[1] = feedback / 100"]
  J --> K
```

| 关键输入 | 关键输出 |
| --- | --- |
| `adc_avg`、`Reg[44]` 零点 | `Reg[43]` 原始平均值、`Reg[0]` 电压、`Reg[52]` 100倍反馈、`Reg[1]` 整数质量/流速 |

### 10.12 定时器和中断模块设计

#### 10.12.1 定时器用途

| 定时器 | 用途 | 关键配置 | 输出 |
| --- | --- | --- | --- |
| TIM1 | R 轴编码器 | PC0/PC1，编码器模式 TI12，周期 65535 | `Reg[15]/[16]` |
| TIM4 | X 轴编码器 | PB6/PB7，编码器模式 TI12，周期 65535 | `Reg[19]/[20]` |
| TIM5 | Z 轴编码器 | PA0/PA1，编码器模式 TI12，周期 65535 | `Reg[11]/[12]` |
| TIM8 | 1 ms 控制节拍/编码器刷新 | Prescaler=169，Period=999 | 触发 `app_refresh_encoder_inputs()` |
| TIM16 | 预留周期定时器 | Prescaler=16999，Period=9 | 当前未在回调中单独处理 |
| TIM17 | 慢速控制/流速 PI 预留节拍 | Prescaler=16999，Period=9 | 当前中断入口已配置，回调中未单独处理 |

#### 10.12.2 中断入口与回调流程

```mermaid
flowchart TD
  A["TIMx IRQHandler"] --> B["HAL_TIM_IRQHandler(&htimx)"]
  B --> C["HAL_TIM_PeriodElapsedCallback(htim)"]
  C --> D{"htim->Instance"}
  D -->|TIM4| E["同步 X 编码器"]
  D -->|TIM1| F["同步 R 编码器"]
  D -->|TIM5| G["同步 Z 编码器"]
  D -->|TIM8| H["刷新三轴编码器"]
  D -->|其他| I["当前无处理"]
```

| 函数 | 关键输入 | 关键输出 |
| --- | --- | --- |
| `TIM1_UP_TIM16_IRQHandler()` | TIM1/TIM16 中断 | 调用 HAL 中断处理 |
| `TIM1_TRG_COM_TIM17_IRQHandler()` | TIM1/TIM17 中断 | 调用 HAL 中断处理 |
| `TIM4_IRQHandler()` | TIM4 中断 | 调用 HAL 中断处理 |
| `TIM5_IRQHandler()` | TIM5 中断 | 调用 HAL 中断处理 |
| `TIM8_UP_IRQHandler()` | TIM8 中断 | 调用 HAL 中断处理 |
| `HAL_TIM_PeriodElapsedCallback(htim)` | HAL 回传的定时器句柄 | 编码器同步或三轴刷新 |

### 10.13 硬件抽象函数设计

| 函数 | 具体设计 | 关键输入 | 关键输出 |
| --- | --- | --- | --- |
| `AppHw_SetServo(axis, enable)` | 伺服为低电平使能，`enable=1` 时输出 RESET，`enable=0` 时输出 SET。 | `axis`、`enable` | `SRV_X_ON`、`SRV_R_ON`、`SRV_Z_ON` 引脚电平 |
| `AppHw_SetDac(x, r, z)` | 三轴 DAC 实际输出，内部再次调用 `clamp_dac()` 防止越界。 | 三轴 DAC 数值 | DAC1_CH1、DAC1_CH2、DAC2_CH1 |
| `read_active_low_input(gpio_port, gpio_pin)` | 低电平触发输入统一转换，低电平返回 1。 | GPIO 端口和引脚 | 触发标志 |
| `AppHw_ReadHomeSensor(axis)` | 按轴读取原点传感器。 | `axis` | `home_sensor` |
| `AppHw_ReadLeftLimit(axis)` | 按轴读取左限位。 | `axis` | `left_limit_sensor` |
| `AppHw_ReadRightLimit(axis)` | 按轴读取右限位。 | `axis` | `right_limit_sensor` |
| `AppHw_SystemReset()` | 调用 `NVIC_SystemReset()` 执行软件复位。 | `Reg[54]` 间接触发 | MCU 复位 |
| `AppHw_DataStoreTrigger()` | 数据存储触发预留接口，当前为空实现。 | `Reg[48]` 间接触发 | 预留 |

### 10.14 关键全局变量和寄存器数据流

| 名称 | 类型/位置 | 设计作用 |
| --- | --- | --- |
| `Reg[100]` | `volatile uint16_t`，通信模块定义 | 系统核心共享寄存器表，上位机、控制任务和反馈任务均通过它交换命令与状态。 |
| `g_app_axes[3]` | `AppAxisControl_t` | 保存三轴限位、原点、使能、速度限幅、目标、方向、编码器当前值等运行状态。 |
| `g_app_pid[3]` | `AppPid_t` | 保存位置环和流速 PID 的目标、反馈、滤波、偏差和输出。 |
| `s_encoder_last_count[3]` | `static uint16_t` | 保存每轴上一次 16 位定时器计数，用于计算增量。 |
| `s_encoder_abs_count[3]` | `static int32_t` | 每轴软件扩展后的 32 位绝对编码器计数。 |
| `s_encoder_inited[3]` | `static uint8_t` | 标记每轴编码器同步是否已初始化。 |
| `s_r_angle_increase` | `static int32_t` | 自动运行中 R 轴角度增量，可能由流速 PID 输出。 |
| `s_x_distance_increase`、`s_z_distance_increase` | `static int32_t` | 自动运行时 X/Z 几何补偿量。 |
| `g_rs485_modbus_status` | `volatile enum` | 最近一次 Modbus 通信状态。 |
| `g_rs485_modbus_ok_count/error_count` | `volatile uint32_t` | 通信成功/失败计数，便于调试。 |

### 10.15 顶层到底层调用关系

```mermaid
flowchart TD
  MAIN["main()"] --> INIT1["RS485_ModbusTest_Init()"]
  MAIN --> INIT2["AppControl_Init()"]
  MAIN --> LOOP["while(1)"]

  LOOP --> ACT["AppControl_Task()"]
  ACT --> ENCREF["app_refresh_encoder_inputs()"]
  ENCREF --> SYNC["app_sync_encoder_axis()"]
  SYNC --> UPDENC["AppControl_UpdateEncoder()"]
  ACT --> LIMIT["app_read_limit_inputs()"]
  LIMIT --> READHW["AppHw_ReadHome/Left/RightLimit()"]
  ACT --> CMD["app_handle_commands()"]
  CMD --> RESET["AppHw_SystemReset()"]
  CMD --> STORE["AppHw_DataStoreTrigger()"]
  ACT --> SERVO["app_servo_control()"]
  SERVO --> SETSERVO["AppHw_SetServo()"]
  ACT --> HOME["app_home_control()"]
  HOME --> FINHOME["app_finish_home_axis()"]
  FINHOME --> RESETENC["app_reset_encoder_axis()"]
  ACT --> POSDAC["app_position_or_dac_control()"]
  POSDAC --> POSX["set_x_position()"]
  POSDAC --> POSR["set_r_position()"]
  POSDAC --> POSZ["set_z_position()"]
  POSX --> PID["axis_position_pid()"]
  POSR --> PID
  POSZ --> PID
  POSDAC --> SETDAC["AppHw_SetDac()"]
  ACT --> AUTO["app_auto_control()"]
  AUTO --> FLOWPID["set_angle_pi()"]
  AUTO --> AUTOX["set_x_distance()"]
  AUTO --> AUTOR["set_r_angle_count()"]
  AUTO --> AUTOZ["set_z_distance()"]
  AUTOX --> PID
  AUTOR --> PID
  AUTOZ --> PID
  AUTO --> SETDAC

  LOOP --> MB["RS485_ModbusSlave_Task()"]
  MB --> RX["RS485_ReceiveModbusRequest()"]
  MB --> CRC["Modbus_Crc16()"]
  MB --> H03["RS485_HandleReadHoldingRegs()"]
  MB --> H04["RS485_HandleReadInputRegs()"]
  MB --> H06["RS485_HandleWriteSingleReg()"]
  MB --> H10["RS485_HandleWriteMultipleRegs()"]
  H03 --> TX["RS485_SendFrame()"]
  H04 --> H03
  H06 --> TX
  H10 --> TX
```

### 10.16 设计要点总结

1. 软件以 `Reg[100]` 为核心数据总线，通信模块只负责读写寄存器，控制模块负责解释寄存器含义并执行控制。
2. 伺服输出经过两级保护：`app_servo_control()` 在限位触发时关闭伺服并清使能寄存器，`app_safe_axis_dac()` 在未使能或限位触发时强制 DAC 回 2048。
3. 回零逻辑优先级高于位置/速度和自动运行逻辑，回零未完成时 `AppControl_Task()` 会提前返回，避免其他控制分支同时改写 DAC。
4. 编码器采用“硬件 16 位计数 + 软件 32 位扩展”的方案，主循环和定时器回调都会刷新反馈，提高位置反馈的实时性。
5. 自动运行逻辑中 R 轴是主动轴；X/Z 轴目标由 R 轴角度和几何参数 `D=142.76`、`phi=0.2831` 计算补偿量，再进入各自位置环。
