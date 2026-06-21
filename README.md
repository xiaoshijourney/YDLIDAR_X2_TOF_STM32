# YDLIDAR X2 - STM32F103C8T6

基于 STM32F103C8T6 的 YDLIDAR X2 激光雷达驱动，支持 OLED 显示和 USB 通信。

## 简介

本项目将 YDLIDAR X2 激光雷达与 STM32F103C8T6（蓝丸板）结合，实现以下功能：

- **雷达驱动** — 驱动并读取 YDLIDAR X2 数据
- **OLED 显示** — 实时显示雷达数据
- **USB 通信** — 通过 USB CDC 传输数据
- **TOF 传感器** — 支持激光测距模块
- **命令系统** — 灵活的指令解析与处理

## 硬件配置

| 模块 | 型号 |
|------|------|
| 主控 | STM32F103C8T6 |
| 雷达 | YDLIDAR X2 |
| 显示 | OLED（I2C/SPI）|
| 测距 | TOF 传感器 |

## 工程结构

```
├── Core/              # STM32 HAL 核心（main.c、系统初始化、中断）
├── Drivers/           # HAL 驱动和 CMSIS
├── Middlewares/       # USB 中间件
├── USB_DEVICE/        # USB CDC 设备实现
├── xiaoshi_func/      # 应用层模块
│   ├── LIDAR.c/h      # YDLIDAR X2 驱动
│   ├── OLED.c/h       # OLED 显示驱动
│   ├── OLED_Data.c/h  # OLED 字库/图形数据
│   ├── TOF.c/h        # TOF 传感器驱动
│   ├── command.c/h    # 指令解析与处理
│   ├── myfunc.c/h     # 工具函数
│   └── usb_func.c/h   # USB 通信层
├── MDK-ARM/           # Keil MDK 工程文件
└── CORE_C8T6.ioc      # STM32CubeMX 工程配置
```

## 编译方法

1. 用 Keil MDK-ARM 打开 `MDK-ARM/*.uvprojx`
2. 编译工程
3. 烧录到 STM32F103C8T6 开发板

或通过 STM32CubeMX 打开 `CORE_C8T6.ioc` 重新生成代码。

## 许可证

[MIT License](LICENSE) © 2026 xiaoshijourney
