# CLAUDE.md

本文件为 Claude Code（claude.ai/code）在此仓库中工作时提供指导。

## 项目概述

昆明理工大学昆蓬南冥战队 RoboMaster 大疆 A 板固件。MCU：STM32F427IIH6（Cortex-M4, 180MHz, 2MB Flash, 192KB SRAM + 64KB CCMRAM）。裸机 C 语言，无 RTOS。

## 构建与工具

```bash
# 主要 IDE：STM32CubeIDE — 打开 DJI-A-Board.ioc，生成代码，在 IDE 中构建
# CMake 命令行构建（需要 STM32CubeCLT 或 arm-none-eabi-gcc 工具链）：
cmake -S . -B cmake-build-debug
cmake --build cmake-build-debug

# CMake 使用 GLOB_RECURSE 收集源文件：新增或删除 .c 后需重新执行 cmake -S . -B ...

# ST-Link 烧录（STM32CubeProgrammer CLI）：
"/c/ST/STM32CubeCLT_1.22.0/STM32CubeProgrammer/bin/STM32_Programmer_CLI.exe" -c port=SWD -w cmake-build-debug/DJI-A-Board.elf -v -rst

# 运行时通过 SWD 读写 RAM（HOTPLUG 不触发复位），可用于观察全局结构体/修改测试目标：
"/c/ST/STM32CubeCLT_1.22.0/STM32CubeProgrammer/bin/STM32_Programmer_CLI.exe" -c port=SWD mode=HOTPLUG -u <addr> <size> <out.bin>

# 静态分析（cppcheck 已安装在项目本地 .claude/tools/cppcheck/）：
.claude/tools/cppcheck/PFiles/Cppcheck/cppcheck.exe --enable=all --suppress=missingIncludeSystem -I Core/Inc -I Drivers/STM32F4xx_HAL_Driver/Inc Core/ User_*/
```

单文件快速检查可用 `arm-none-eabi-gcc -c <file.c>` 并加上 CMakeLists 中的 `-I`/`-D` 参数，建议附带 `-Wall -Wextra -Wshadow`；结构体布局可用 `arm-none-eabi-gdb -batch <elf> -ex "ptype /o <TYPE>"` 查看。

**CubeMX 代码生成规则**：`.ioc` 文件是外设配置的唯一真相源。CubeMX 生成代码后，`main.c`、`stm32f4xx_it.c`、`stm32f4xx_hal_msp.c`、`CMakeLists.txt` 会被覆盖。用户代码只能放在 `/* USER CODE BEGIN ... */` 和 `/* USER CODE END ... */` 标记之间——**绝对不要在这些标记之外编辑** CubeMX 管理的文件。

**GCC 工具链**：`arm-none-eabi-gcc`，C11 标准，软件浮点。关键参数：`-mcpu=cortex-m4 -mthumb -Ofast`（Release）/ `-Og -g`（Debug）。CMSIS-DSP 可用（`ARM_MATH_CM4`）。

## 架构

### 初始化三步模式

1. **零填充**在 `bsp.c` 中——全局驱动结构体用 `= {0}` 声明（如 `UART_DRIVES ros_uart = {0}`）
2. **硬件初始化**在 `main.c` → `MX_*_Init()`（CubeMX 自动生成）
3. **应用初始化**在 `main.c` 的 USER CODE 区域——调用各种 `*_Init()` 函数（如 `PWM_Init()`、`PID_Init()`）

### 模块声明模式

新模块在 `bsp.h` 中声明，在 `bsp.c` 中定义（零填充）。两个文件共同充当中央注册表。添加新外设的流程：
1. `bsp.h` — `extern MY_DRIVES my_device;`
2. `bsp.c` — `MY_DRIVES my_device = {0};`
3. `main.c` USER CODE — `MyDevice_Init(&my_device, ...);`

**端到端示例**——添加一个 ADC 驱动模块：
1. 创建 `User_Drives/User_Peripheral/user_adc.h`：定义 `ADC_DRIVES` 结构体、回调类型、API 函数声明
2. 创建 `User_Drives/User_Peripheral/user_adc.c`：实现 `ADC_Init()`、`ADC_Start()`、`ADC_RegisterCallback()`
3. 在 `bsp.h` 中添加 `#include "../../User_Drives/User_Peripheral/user_adc.h"` 和 `extern ADC_DRIVES battery_adc;`
4. 在 `bsp.c` 中添加 `ADC_DRIVES battery_adc = {0};`
5. 在 `main.c` 的 `/* USER CODE BEGIN 2 */` 中调用 `ADC_Init(&battery_adc, &hadc1);`
6. 在 `stm32f4xx_it.c` 的中断处理函数中调用驱动的 HAL 回调（如 `HAL_ADC_ConvCpltCallback()`）
注意：`bsp.h` 中的 `#include` 使用相对于项目根目录的路径（如 `../../User_Drives/...`），因为 CubeMX 在 `Core/Inc/` 下生成代码。

### 事件循环

主循环调用 `LOOP_EVENT_Handle()`，遍历 `loop_event[]` 函数指针数组（最多 32 个）。各模块将周期性回调注册到此数组中。

### SysTick 任务调度器

`user_systick.c` 管理最多 32 个定时任务。支持单次和重复模式，可配置周期。通过 `SysTick_InitTask()` / `SysTick_StartTask()` 配置。

- 电机驱动（DJI/瓴控）会在 `*_Motor_Init()` 中按 CAN 总线自动注册 SysTick 任务（`DJI_MOTOR_EXECUTE_PERIOD` / `LK_MOTOR_EXECUTE_PERIOD`，默认 2ms，初始延迟 100ms），任务结构体用静态数组存放；不要在 `SysTick_Handler` 中手动调用电机 `*_Motor_Execute`。
- SysTick 在 `HAL_Init()` 阶段就已启动，早于 `main()` 里的驱动初始化；不要在 SysTick 回调中访问尚未初始化的驱动对象（例如 `CAN_Send` 的发送队列未初始化会导致 HardFault）。

### 驱动架构

每种外设类型都有一个自定义驱动结构体，封装 STM32 HAL 句柄：
- `UART_DRIVES` — 双缓冲 DMA 接收、环形缓冲区、发送队列、回调数组
- `CAN_DRIVES` — CAN 滤波管理、回调数组
- `PWM_DRIVES` — 频率/占空比抽象
- `PID_Controller` — 位置式 PID，带抗积分饱和和输出限幅
- 其他控制器：增量式 PID、串级、并联、ADRC、LADRC

所有驱动遵循统一模式：结构体 → `_Init()` → `_Set*()`/`_Get*()` → 回调注册。

- `MOTOR_DRIVES_INTERFACE_FUNC`（`User_Drives/User_Motor/user_motor.h`）的函数指针签名必须严格匹配（如 `void (*)(void*, float)`），不要给接口参数加 `const`；在接口宏中新增字段后，需要在每个电机驱动的 `Init()` 中绑定对应实现。
- 瓴控（LK-TECH）MG 系列驱动要点（`user_lk_motor.c/h`）：
  - CAN 标准帧 8 字节，指令 ID 为 `0x140 + ID`，反馈 ID 在 V2.35 为 `0x140 + ID`、V2.36 为 `0x180 + ID`，驱动两者都兼容。
  - MG4010E V3 双编码器：状态 2 的 `encoder` 是**输出轴**编码器（18 位取高 16 位，65536 计数 = 输出轴 360°）；状态 2 的 `speed` 以及位置/速度控制指令使用**电机轴**单位。驱动对上层统一用输出轴角度（度）和转速（rpm），内部通过 `gear_ratio` 换算（MG4010E-i10 为 10）。
  - 单圈位置控制周期是输出轴 0~360°；发送首帧运动指令前必须先发 `0x9C` 读状态 2 并等待 `encoder_synced`，否则电机按错误的首帧方向运行，且同目标下后续方向字节不会让它反向。
  - 过压等保护触发后电机进入关闭状态（`motor_state = 0x10`），只回复不执行，需要 `0x9B` 清除错误后再 `0x88` 运行。

### 算法层

`User_Algorithm/` 包含纯计算模块（PID、FIR、牛顿法、坐标变换、互补滤波、`user_math` 限幅/取整、`User_Motion/user_trapezoid` 梯形速度规划），不依赖硬件。

- 限幅和四舍五入统一使用 `user_math.h` 的 `Math_Clamp`/`Math_ClampInt`/`Math_Round`；角度归一化使用 `user_coord.h` 的 `Math_WrapAngleDeg`/`Math_WrapAngleRad`，不要重复实现。
- 协议/串口帧的多字节编解码统一使用 `User_Architect/user_codec.h`（支持大小端和任意位宽，并提供 8/16/32 位便捷函数）。编码函数按位或写入，目标缓冲区必须先清零；字节内按 MSB→LSB 处理，连续按 1 位解码时顺序是 bit7 → bit0。

### CCMRAM

64KB 紧耦合内存用于延迟敏感的数据（JScope 发送缓冲区）。用 `CCMRAM` 宏定义（`__attribute__((section(".ccmram")))`）。**CCMRAM 不能被 DMA 访问**——只能放置纯 CPU 访问的数据。

### SEGGER RTT 调试输出

`SEGGER_RTT/` 通过 SWD/JTAG 实现非侵入式调试输出，无需占用 UART 引脚。用 `SEGGER_RTT_printf()` 替代 `printf` 进行日志输出。JScope（`user_JScope_Transmit.c/h`）基于 RTT 实现实时变量波形传输到宿主机 JScope 软件——发送缓冲区特意放在 CCMRAM 中以减少延迟。调试时用 J-Link 或 ST-Link 连接 SWD 接口即可同时烧录和查看日志。

## 外设映射

| 外设 | 引脚 | 用途 | 配置 |
|------|------|------|------|
| CAN1 | PB12(RX) PD0(TX) | 底盘驱动电机 | 1 Mbps |
| CAN2 | PB13(RX) PD1(TX) | 云台电机 | 1 Mbps |
| USART1 | PB6(TX) PB7(RX) | DBUS 遥控器 | 100k 波特率，偶校验 |
| USART3 | PC10(TX) PC11(RX) | 通用串口 | 115200 |
| USART6 | PG14(TX) PG9(RX) | 调试/ROS 串口 | 921600 |
| TIM2 CH1 | PA0 | 右电机 PWM | 50 Hz，16 位 |
| TIM2 CH2 | PA1 | 左电机 PWM | 50 Hz，16 位 |
| TIM12 CH1 | PH6 | 蜂鸣器 PWM | 变频 |
| LED_RED | PE11 | 状态指示 | 低电平有效 |
| LED_GREEN | PF14 | 状态指示 | 低电平有效 |
| HWT906 | 独占一个 USART | 姿态传感器（IMU） | 串口，需独占 |
| STP23 | 独占一个 USART | 单点激光测距 | 串口，需独占 |

时钟：HSE 12 MHz → PLL（M=6, N=180, P=2）→ SYSCLK 180 MHz，APB1 45 MHz，APB2 90 MHz，Over-Drive 已启用，Flash 5 等待周期。

## 代码约定

- 用户代码使用中文注释，注释保持简洁，重点写清单位、量程和协议约束即可
- 命名：变量/结构体成员 `snake_case`，类型名带模块前缀（如 `PID_Controller`、`UART_DRIVES`、`LK_MOTOR_DRIVES`）
- 自定义驱动类型以 `_DRIVES` 结尾（如 `UART_DRIVES`、`PWM_DRIVES`、`LED_DRIVES`）
- 函数前缀与模块名一致：`PID_*`、`UART_*`、`CAN_*`、`PWM_*`、`Queue_*`
- 头文件只放类型和函数声明，实现放到对应 `.c` 文件，不在头文件中定义 `static inline` 函数
- `main.c` 中的 CubeMX 用户区域：`/* USER CODE BEGIN 0 */` 到 `/* USER CODE BEGIN 4 */`，以及 `/* USER CODE BEGIN WHILE */`
- 优先使用零填充初始化（`= {0}`），而非逐成员显式初始化

## 关键约束

- 禁止动态内存分配（裸机，无堆）
- ISR 必须短小——使用回调进行延迟处理
- UART 的 DMA 缓冲区使用双缓冲（乒乓缓冲）
- ISR 与主循环之间共享的变量必须用 `volatile` 修饰
- STM32F4 是 Cortex-M4（非 M7）：无数据缓存、无 TCM、强序内存模型——Cortex-M7 的缓存一致性和内存屏障问题在此不适用
- CAN 滤波器配置：CAN1 和 CAN2 共享 28 个滤波器组，在 `stm32f4xx_hal_msp.c` 的 `HAL_CAN_MspInit()` 中配置。给两个 CAN 各分配 14 个滤波器组（`CAN_FILTERCONFIGMODE` + `HAL_CAN_ConfigFilter()`）。CAN2 的时钟必须先于 CAN1 的滤波器初始化，否则 CAN2 收发失败
