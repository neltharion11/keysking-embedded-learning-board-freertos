# keysking-embedded-learning-board-freertos

基于 keysking 开发板（STM32F103C8T6）的 FreeRTOS 版本，从[原版裸机项目](https://github.com/neltharion11/keysking-embedded-learning-board)迁移而来。

## 与原版的区别

| | 裸机版 | FreeRTOS 版 |
|---|--------|-------------|
| 架构 | 超级循环 `while(1)` | 抢占式多任务（4 任务） |
| 代码组织 | `app_main.c` 单文件 2816 行 | `app_common.c` + 3 个 task 文件 |
| ISR 通信 | 直接回调 | 队列/信号量 |
| 共享资源 | 无需保护 | I2C 互斥锁 |

## 任务架构

```
CmdTask (P=4)       --- 蓝牙 AT 命令解析（事件驱动）
SensorMotorTask (P=3) --- 传感器采样、电机控制、WS2812 灯效（10ms 周期）
DisplayTask (P=2)   --- OLED 渲染（200ms 周期）
IdleTask (P=0)      --- FreeRTOS 内建
```

## 构建

```powershell
# 配置 (Debug: -Og, Release: -Os)
cmake --preset Debug -S .
cmake --build build/Debug

# 烧录
STM32_Programmer_CLI -c port=SWD -w build/Debug/keysking_project_freertos.hex --verify -rst
```

或使用 `tools/dev.ps1` 一键构建烧录。

## 资源占用

| | Debug (-Og) | Release (-Os) |
|---|-------------|---------------|
| RAM | 17808 B (86.95%) | 17808 B (86.95%) |
| Flash | 49652 B (75.76%) | 44188 B (67.43%) |

## 集成外设

- CH1116 OLED 显示 (I2C)
- AHT20 温湿度传感器 (I2C)
- DX-BT24 蓝牙模块 (UART3)
- DRV8833 电机驱动 (TIM2 PWM)
- HC-SR04 超声波测距 (GPIO + EXTI)
- NTC 热敏电阻 (ADC)
- WS2812 灯带 (TIM3 PWM + DMA)
- 编码器 (TIM1)
- RGB LED / 按键 / 循迹传感器

## 许可

MIT License
