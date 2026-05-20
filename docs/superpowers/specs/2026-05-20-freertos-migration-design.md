# FreeRTOS 迁移设计方案

**日期**: 2026-05-20  
**状态**: 草稿  
**目标**: 将 `keysking_project` 裸机项目迁移至 FreeRTOS，保存在当前工作区

---

## 1. 项目概述

原项目 `keysking_project` 是一个已跑通的裸机 STM32F103C8T6（Cortex-M3，72MHz，64KB Flash，20KB SRAM）应用，采用超级循环架构，集成 9 个外设的 BSP 驱动，通过 BT24 蓝牙模块与 Flutter 手机 App 通信控制。

本次迁移目标：在保持所有功能和 BSP 驱动不变的前提下，将底层架构改为抢占式 FreeRTOS 系统。

### 资源约束

| 约束项 | 值 | 影响 |
|--------|-----|------|
| Flash | 64KB | FreeRTOS 内核约 6-8KB，总量可容纳 |
| SRAM | 20KB | 紧张——任务栈约 5KB + 堆约 8KB + 应用数据约 4KB ≈ 17KB |
| MCU | STM32F103C8T6 | Cortex-M3，无 MPU，无 FPU，**无 TIM6/TIM7** |
| 定时器 | TIM1/2/3/4 全部占用 | 无可用于 HAL Timebase 的空闲定时器 |
| 工具链 | CMake + ARM GCC | CubeMX 生成，Ninja 构建 |

### 关键约束说明

STM32F103C8T6 为**中等容量**芯片，仅有 4 个定时器，原项目全部占用：

| 定时器 | 原用途 |
|--------|--------|
| TIM1 | 编码器接口（PA8 CH1, PA9 CH2） |
| TIM2 | 电机 PWM（PA0 CH1, PA1 CH2） |
| TIM3 | WS2812 PWM+DMA（PB4 CH1） |
| TIM4 | 舵机 PWM（PB8 CH3） |

> 无空闲定时器可用作 HAL Timebase，因此 **HAL 与 FreeRTOS 共享 SysTick**（详见第 3 章）。

---

## 2. 架构设计

### 2.1 任务划分

3 个应用任务 + 1 个空闲任务：

```
优先级 (FreeRTOS)
  4 (高)     ┌─────────────────────┐
             │     CmdTask          │
             │ · BT24 AT 命令解析   │
             │ · 命令分发           │
             │ · UART3 TX 回复      │
             │ 栈: 1KB, 事件驱动    │
             └──────────┬──────────┘
                        │ 消息队列 (cmdQueue)
  3 (正常)   ┌──────────▼──────────┐
             │  SensorMotorTask     │
             │ · 编码器读取/电机控制│
             │ · HC-SR04 超声波     │
             │ · NTC 温度           │
             │ · AHT20 温湿度       │
             │ · WS2812 LED 效果    │
             │ · 按键事件处理       │
             │ · 循迹传感器         │
             │ 栈: 2KB, 周期 100ms  │
             └──────────┬──────────┘
                        │ 消息队列 (buttonQueue), 任务通知
  2 (低)     ┌──────────▼──────────┐
             │   DisplayTask        │
             │ · OLED CH1116 渲染   │
             │ · STATUS/SENSOR/BT24 │
             │ · 3 页面切换         │
             │ 栈: 2KB, 周期 200ms  │
             └─────────────────────┘
  0          Idle Task (FreeRTOS 内置, 栈: 512B)
```

### 2.2 ISR → 任务通信

| 中断源 | 通信机制 | 目标任务 | 说明 |
|--------|----------|----------|------|
| EXTI PA10 (HC-SR04 echo) | ISR 内完成：DWT 时间戳捕获，结果存 volatile 变量 | SensorMotorTask 轮询结果 | 时序关键，**必须留在 ISR** |
| EXTI PB12/13/15 (按键) | `osMessageQueue` → `buttonQueue`（uint16_t，8 槽） | SensorMotorTask | 软件消抖仍在 ISR 内完成 |
| USART2 IDLE (调试串口) | `osMessageQueue` 或直接阻塞写 `HAL_UART_Transmit` | SensorMotorTask（或保留不用） | 低优先级，暂时保留 |
| USART3 IDLE (BT24) | `osMessageQueue` → `cmdQueue`（uint8_t[64]，4 槽） | CmdTask | BT24 AT 命令接收 |
| DMA Ch2 TX 完成 (USART3_TX) | `osSemaphore` 释放 → `uart3TxSem` | CmdTask | 通知发送缓冲区可复用 |

### 2.3 共享资源与保护

| 资源 | 保护机制 | 使用者 |
|------|----------|--------|
| I2C1 总线 | `osMutex`（`i2c1Mutex`） | DisplayTask（OLED）, SensorMotorTask（AHT20） |
| UART3 TX DMA | `osSemaphore`（`uart3TxSem`） | CmdTask |
| TIM2 CCR（电机 PWM） | 单写者（仅 SensorMotorTask） | 无需保护 |
| TIM4 CCR3（舵机 PWM） | 单写者（仅 SensorMotorTask） | 无需保护 |
| WS2812 DMA 缓冲区 | 单写者（仅 SensorMotorTask） | 无需保护 |
| 全局状态：page, ws_mode, fan_speed | 仅在 SensorMotorTask 内读写 | 无需保护 |
| ADC1 结果 | 单读者（SensorMotorTask） | 无需保护 |

---

## 3. CubeMX 配置步骤

### 3.1 操作步骤（手动配置）

**第 1 步：启用 FREERTOS**

- `Pinout & Configuration` → `Middleware and Software Packs` → 勾选 **FREERTOS**
- Interface 选择 **CMSIS_V2**

**第 2 步：配置时钟基准源**

- `System Core` → **SYS** → `Timebase Source` 保持 **SysTick**（默认值）
- 原因：STM32F103C8T6 无 TIM6/TIM7，且 4 个定时器已全部使用。HAL 和 FreeRTOS 共享同一个 1ms SysTick 滴答。
- 生成的 `SysTick_Handler` 将同时调用 `HAL_IncTick()` 和 `osSystickHandler()`，这是此类芯片的标准做法

**第 3 步：FreeRTOS 内核参数**

`FREERTOS` → `Configuration` → `Config parameters`：

| 参数 | 值 | 说明 |
|------|-----|------|
| USE_PREEMPTION | Enabled | 抢占式调度 |
| TICK_RATE_HZ | 1000 | 1ms 滴答 |
| MAX_PRIORITIES | 7 | 3 个任务 + 余量 |
| MINIMAL_STACK_SIZE | 128 words | 512 字节最小栈 |
| TOTAL_HEAP_SIZE | 8192 | 8KB 堆（任务栈 + 队列 + TCB ≈ 6KB） |
| CHECK_FOR_STACK_OVERFLOW | Method 2 | 栈溢出检测 |
| USE_MUTEXES | Enabled | I2C 互斥锁需要 |
| USE_TASK_NOTIFICATIONS | Enabled | 可选优化 |
| USE_MALLOC_FAILED_HOOK | Enabled | OOM 调试 |
| MAX_TASK_NAME_LEN | 16 | |

其余参数保持默认。

**第 4 步：创建任务、队列、互斥锁、信号量**

**任务：**

| 名称 | 优先级 | 栈 (words) | 入口函数 |
|------|--------|------------|----------|
| sensorMotorTask | osPriorityNormal | 512 | StartSensorMotorTask |
| cmdTask | osPriorityAboveNormal | 256 | StartCmdTask |
| displayTask | osPriorityBelowNormal | 512 | StartDisplayTask |

**队列：**

| 名称 | 元素类型 | 元素大小 | 数量 |
|------|----------|----------|------|
| cmdQueue | uint8_t | 64 | 4 |
| buttonQueue | uint16_t | 2 | 8 |

**互斥锁：**

| 名称 |
|------|
| i2c1Mutex |

**信号量：**

| 名称 | 类型 |
|------|------|
| uart3TxSem | Binary |

**第 5 步：NVIC 中断优先级调整**

| 中断 | 优先级 | 说明 |
|------|--------|------|
| SysTick | 15（最低） | FreeRTOS 强制要求 |
| DMA1 Ch2/3/6 | 5 | ISR 内调用 `osMessageQueuePut` |
| USART2/3 | 5 | ISR 内调用 `osMessageQueuePut` |
| EXTI15_10 | 5 | ISR 内调用 `osMessageQueuePut` |
| PendSV / SVC | 自动配置 | **不要修改** |

规则：所有需要调用 FreeRTOS API 的 ISR，优先级必须 ≥ `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`（=5）。

### 3.2 生成代码

配置完成后点击 **GENERATE CODE**，CubeMX 将生成：

- `Core/Src/freertos.c` — 任务创建、队列/互斥锁/信号量初始化
- `Middlewares/Third_Party/FreeRTOS/` — FreeRTOS 内核源码
- 更新 `main.c` — 调用 `MX_FREERTOS_Init()` + `osKernelStart()`
- 更新 `stm32f1xx_it.c` — `SysTick_Handler` 同时调用 `HAL_IncTick()` + `osSystickHandler()`，并添加 `SVC_Handler`、`PendSV_Handler`

---

## 4. 代码迁移计划

### 4.1 文件重组

```
迁移前                                    迁移后
──────                                    ──────
App/Src/app_main.c (2816 行)        →   App/Src/task_sensor_motor.c
                                        App/Src/task_cmd.c
                                        App/Src/task_display.c
                                        App/Src/app_common.c (共享工具函数)
App/Inc/app_main.h                  →   App/Inc/task_sensor_motor.h
                                        App/Inc/task_cmd.h
                                        App/Inc/task_display.h
                                        App/Inc/app_common.h
BSP/* (全部文件)                    →   BSP/* (不变 —— 所有 BSP 驱动保留)
Core/Src/main.c                     →   由 CubeMX 生成替换
Core/Src/stm32f1xx_it.c             →   改造 ISR 回调：直接调用 → 队列/信号量
```

### 4.2 main.c 变更

CubeMX 生成新的 `main.c`。需在用户代码区添加：

- `/* USER CODE BEGIN 2 */` 区域：将原 `App_OnGpioExtiCallback` 和 `App_OnUartRxEventCallback` 回调改为队列/信号量写入
- 删除 `while(1) { App_Loop(); }` —— CubeMX 已将其替换为 `osKernelStart()`

### 4.3 stm32f1xx_it.c 变更

`SysTick_Handler`：**信任 CubeMX 生成代码，不要手动修改** —— 生成的代码会同时调用 `HAL_IncTick()` 和 `osSystickHandler()`，HAL 和 FreeRTOS 共享同一个 SysTick。

`SVC_Handler`、`PendSV_Handler`：**信任 CubeMX 生成代码** —— 由 FreeRTOS 管理，不要修改。

`EXTI15_10_IRQHandler`：在 `HAL_GPIO_EXTI_IRQHandler` 之后，于 `/* USER CODE BEGIN */` 区域添加代码：按键消抖后将事件通过 `osMessageQueuePut` 发送到 `buttonQueue`。

`EXTI15_10_IRQHandler`：在 `HAL_GPIO_EXTI_IRQHandler` 之后，于 `/* USER CODE BEGIN */` 区域添加代码：按键消抖后将事件通过 `osMessageQueuePut` 发送到 `buttonQueue`。

`USART3_IRQHandler` / `USART2_IRQHandler`：在 `HAL_UART_IRQHandler` 之后，于 `/* USER CODE BEGIN */` 区域添加代码：通过 `osMessageQueuePut` 将 DMA 接收缓冲数据入队。

`DMA1_Channel2_IRQHandler`（USART3_TX 完成）：在 `HAL_DMA_IRQHandler` 之后，于 `/* USER CODE BEGIN */` 区域添加代码：通过 `osSemaphoreRelease` 释放 `uart3TxSem`。

### 4.4 任务入口函数（伪代码）

**StartSensorMotorTask：**
```c
void StartSensorMotorTask(void *argument) {
    App_Init();  // BSP 初始化、UART 启动、ADC 校准等
    for (;;) {
        uint16_t pin;
        // 轮询按键队列（非阻塞）
        while (osMessageQueueGet(buttonQueueHandle, &pin, NULL, 0) == osOK) {
            handle_button(pin);
        }
        // 读取编码器，调整电机速度
        encoder_update();
        motor_control();
        // 触发 HC-SR04，计算距离
        ultrasonic_process();
        // 读取 NTC 温度
        ntc_read();
        // 获取 I2C 互斥锁，读取 AHT20
        osMutexAcquire(i2c1MutexHandle, osWaitForever);
        aht20_read();
        osMutexRelease(i2c1MutexHandle);
        // 更新 WS2812 效果
        ws2812_update();
        osDelay(100);
    }
}
```

**StartCmdTask：**
```c
void StartCmdTask(void *argument) {
    uint8_t buf[64];
    for (;;) {
        // 阻塞等待命令到达
        osMessageQueueGet(cmdQueueHandle, buf, NULL, osWaitForever);
        // 解析并执行命令
        parse_command((char *)buf);
    }
}
```

**StartDisplayTask：**
```c
void StartDisplayTask(void *argument) {
    for (;;) {
        osMutexAcquire(i2c1MutexHandle, osWaitForever);
        oled_render_page(current_page);
        osMutexRelease(i2c1MutexHandle);
        osDelay(200);
    }
}
```

### 4.5 CMakeLists.txt 更新

新增任务源文件：
```cmake
list(APPEND SOURCES
    App/Src/task_sensor_motor.c
    App/Src/task_cmd.c
    App/Src/task_display.c
    App/Src/app_common.c
)
# 所有 BSP 源文件保持不变
```

---

## 5. 风险评估

| 风险 | 概率 | 缓解措施 |
|------|------|----------|
| SRAM 溢出（20KB 限制） | 中 | 保守设置栈大小；用 `uxTaskGetStackHighWaterMark` 监控；TOTAL_HEAP_SIZE=8192（后续可调小） |
| HC-SR04 时序漂移 | 低 | DWT 时间戳捕获留在 ISR；仅距离计算移到任务 |
| WS2812 DMA 时序抖动 | 低 | DMA 负责时序；任务仅在空闲期更新缓冲区 |
| I2C 总线竞争 | 中 | 互斥锁保护；确保不产生死锁（持锁时间短） |
| SysTick 共享开销 | 低 | `HAL_IncTick()` 仅为变量自增，极端快速；标准做法，已被广泛验证 |
| Flash 溢出 | 低 | FreeRTOS 增加约 6-8KB；原项目编译后应能容纳 |

---

## 6. 验证计划

1. `cmake --build build` 编译通过（0 错误，0 警告）
2. 硬件运行：3 个任务正常执行（断点或调试日志验证）
3. BT24 蓝牙通信正常（命令解析正确）
4. OLED 显示 3 个页面正常
5. 电机随编码器旋钮正确调速
6. 舵机响应角度命令
7. WS2812 灯效正常播放
8. NTC 和 AHT20 温度读数准确
9. HC-SR04 超声波测距准确
10. 按键触发正确操作

### 调试工具
- `uxTaskGetStackHighWaterMark()` 监控各任务栈余量
- `xPortGetFreeHeapSize()` 监控 FreeRTOS 堆剩余
- USART2 调试串口 printf 日志（互斥锁保护）

---

## 7. 参考

- 原项目路径：`D:\freertos\keysking_project`
- 目标工作区：`D:\freertos\keysking_project_freertos`
- MCU：STM32F103C8T6
- FreeRTOS：CMSIS_V2 API，Heap_4 内存管理
- HAL：STM32Cube FW_F1 v1.8.7
