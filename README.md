# YDLIDAR X2 + TOF — STM32F103C8T6 环境感知模块

基于 STM32F103C8T6（蓝丸板）的多传感器融合环境感知模块。整合 YDLIDAR X2 激光雷达（360° 扫描）和两个 TOF 测距传感器（左右），将数据打包后通过 SPI 实时输出给上位机或运动控制主控。

---

## 目录

- [硬件配置](#硬件配置)
- [引脚接线](#引脚接线)
- [上电后的行为](#上电后的行为)
- [代码模块详解](#代码模块详解)
  - [main.c — 程序入口与主循环](#mainc--程序入口与主循环)
  - [LIDAR.c — 激光雷达驱动与数据解析](#lidarc--激光雷达驱动与数据解析)
  - [TOF.c — TOF 测距传感器驱动](#tofc--tof-测距传感器驱动)
  - [command.c — 环形队列与 SPI 数据打包](#commandc--环形队列与-spi-数据打包)
  - [OLED.c — OLED 显示驱动](#oledc--oled-显示驱动)
  - [usb_func.c — USB 虚拟串口调试](#usb_funcc--usb-虚拟串口调试)
- [SPI 输出协议](#spi-输出协议)
- [数据流向图](#数据流向图)
- [超时保护机制](#超时保护机制)
- [编译方法](#编译方法)
- [工程结构](#工程结构)
- [许可证](#许可证)

---

## 硬件配置

| 模块 | 型号/规格 | 说明 |
|------|-----------|------|
| 主控 | STM32F103C8T6 | Cortex-M3, 72MHz, 64KB Flash, 20KB RAM |
| 激光雷达 | YDLIDAR X2 | 360° 扫描, 角分辨率 1°, 测距范围 0.12~8m |
| TOF 传感器 ×2 | 激光测距模块 | 左右各一个, UART 接口, 毫米级精度 |
| 显示屏 | 0.96" OLED (128×64) | SPI/I2C 接口, 用于雷达图显示 |
| 调试接口 | USB CDC | 虚拟串口, 可输出调试信息 |

## 引脚接线

| 功能 | 引脚 | 说明 |
|------|------|------|
| **YDLIDAR X2** | | |
| USART1_TX | PA9 | 雷达数据发送（未使用） |
| USART1_RX | PA10 | 雷达数据接收, DMA 循环模式 |
| **TOF 左传感器** | | |
| USART2_TX | PA2 | TOF 左发送 |
| USART2_RX | PA3 | TOF 左接收, DMA 普通模式 |
| **TOF 右传感器** | | |
| USART3_TX | PB10 | TOF 右发送 |
| USART3_RX | PB11 | TOF 右接收, DMA 普通模式 |
| **SPI2 数据输出** | | |
| SPI2_NSS | PB12 | 片选（硬件自动管理） |
| SPI2_SCK | PB13 | 时钟 |
| SPI2_MISO | PB14 | 主入从出 |
| SPI2_MOSI | PB15 | 主出从入 |
| **USB 调试** | | |
| USB_DM | PA11 | USB D- |
| USB_DP | PA12 | USB D+ |
| **LED 指示** | | |
| LED_LIDAR | PA1 | 雷达数据接收时翻转 |
| LED_TOF | PB2 | TOF 数据接收时翻转 |
| **调试接口** | | |
| SWDIO | PA13 | SWD 数据 |
| SWCLK | PA14 | SWD 时钟 |
| **时钟** | | |
| HSE | PD0/PD1 | 外部 8MHz 晶振 |

---

## 上电后的行为

以下是开发板上电后的完整运行流程：

### 第 1 阶段：硬件初始化（毫秒级）

```
上电复位
  │
  ├─ HAL_Init()                    ← HAL 库初始化, 配置 SysTick
  ├─ Reload_USB()                  ← 拉低 PA11/PA12, 模拟 USB 断开再重连
  ├─ SystemClock_Config()          ← 配置系统时钟: HSE 8MHz × PLL9 = 72MHz
  │                                   APB1 = 36MHz, APB2 = 72MHz
  │                                   USB 时钟 = 48MHz
  │
  ├─ MX_GPIO_Init()               ← 初始化 LED 引脚 (PA1, PB2)
  ├─ MX_DMA_Init()                ← 初始化 DMA 控制器
  ├─ MX_SPI2_Init()               ← SPI2: Master, 16bit, 18Mbps, 硬件 NSS
  ├─ MX_USART1_UART_Init()        ← USART1: 115200 波特率 (雷达)
  ├─ MX_USART2_UART_Init()        ← USART2: 115200 波特率 (TOF 左)
  ├─ MX_USART3_UART_Init()        ← USART3: 115200 波特率 (TOF 右)
  ├─ MX_USB_DEVICE_Init()         ← USB CDC 虚拟串口初始化
  └─ MX_TIM3_Init()               ← TIM3: 72MHz / 7200 / 1000 = 100ms 周期
```

### 第 2 阶段：应用初始化

```
  ├─ SPI_Data_Init()               ← 在 SPI_DATA[0] 写入帧头 0xAFFA
  │                                   在 SPI_DATA[189] 写入帧尾 0xBEEB
  ├─ Update_LIDAR()                ← 启动 USART1 DMA 循环接收 (2400 字节)
  │                                   雷达数据到达时自动存入 DATA[] 缓冲区
  ├─ Update_TOF()                  ← 启动 USART2 DMA 接收 (10 字节, TOF 左)
  │                                   启动 USART3 DMA 接收 (10 字节, TOF 右)
  └─ HAL_TIM_Base_Start_IT()       ← 启动 TIM3 定时器中断 (每 100ms 触发一次)
```

### 第 3 阶段：正常运行（持续进行）

上电初始化完成后，系统进入两条并行工作路径：

#### 路径 A：主循环（持续轮询）

```
while(1) {
    Decode_Lidar_Data()    ← 检查雷达数据标志, 解析 360° 距离, 检测墙面方向
    Decode_TOF_Data()      ← 从环形队列中提取 TOF 数据, 解析左右距离
}
```

**雷达数据解析过程：**
1. DMA 循环接收满 2400 字节后触发中断 → 设置 `Lidar_Rx_Finish_Flag = true`
2. 主循环检测到标志 → 暂停 DMA → 解析所有数据包（帧头 `0xAA 0x55`）
3. 提取每个数据包的角度和距离信息 → 填入 `LIDAR_DISTANCE[360]` 数组
4. 执行墙面检测算法 → 计算 `Lidar_Dir`（墙面法线角度）
5. 恢复 DMA 接收

**TOF 数据解析过程：**
1. DMA 收到 10 字节后触发中断 → 写入环形队列 → 重新启动 DMA
2. 主循环从环形队列中扫描帧头 `0xAC 0xCA` 和帧尾 `0xDC 0xCD`
3. 校验通过后提取距离值 → 更新 `TOF_Distance_L` / `TOF_Distance_R`

#### 路径 B：定时中断（每 100ms）

```
TIM3 中断触发 (每 100ms)
  │
  ├─ 超时计数器 +1               ← LIDAR_RESV_TIMEOUT++, TOF_L/R_RESV_TIMEOUT++
  ├─ SPI_Encode_Data()           ← 将最新数据打包到 SPI_DATA[] 数组
  ├─ Check_TimeOut()             ← 检查各传感器是否超时, 超时则重新初始化
  └─ HAL_SPI_Transmit()          ← 通过 SPI2 发送 190 个 uint16_t (380 字节)
```

### 运行时可视化

上电正常运行后，你会看到：

| 现象 | 含义 |
|------|------|
| **PA1 LED 闪烁** | 雷达正在接收数据（每次 DMA 完成翻转一次） |
| **PB2 LED 闪烁** | TOF 传感器正在接收数据 |
| **SPI 持续输出** | 每 100ms 发送一帧 380 字节数据（帧头 `0xAFFA` ... 帧尾 `0xBEEB`） |
| **USB 虚拟串口** | 电脑可识别为 COM 口（调试输出默认关闭，取消注释代码可开启） |

### 超时保护

如果某个传感器停止通信，系统会自动处理：

| 传感器 | 超时阈值 | 超时后动作 |
|--------|---------|-----------|
| YDLIDAR X2 | 2 秒（20 × 100ms） | 清零雷达数据 → 重新初始化 USART1 → 重启 DMA |
| TOF 左 | 500ms（5 × 100ms） | 置距离为 0xFFFF → 重新初始化 USART2 → 重启 DMA |
| TOF 右 | 500ms（5 × 100ms） | 置距离为 0xFFFF → 重新初始化 USART3 → 重启 DMA |

---

## 代码模块详解

### main.c — 程序入口与主循环

**文件位置：** `Core/Src/main.c`

主程序负责初始化所有外设并运行主循环。其中包含两个关键中断回调：

**UART 接收完成回调** (`HAL_UART_RxCpltCallback`)：
- USART1（雷达）：设置数据接收完成标志
- USART2（TOF 左）：将数据写入环形队列，重启 DMA
- USART3（TOF 右）：同上

**TIM3 定时中断回调** (`HAL_TIM_PeriodElapsedCallback`)：
- 每 100ms 执行一次
- 编码 SPI 数据、检测超时、发送 SPI 帧

### LIDAR.c — 激光雷达驱动与数据解析

**文件位置：** `xiaoshi_func/LIDAR.c`

这是整个项目最复杂的模块，完成从原始字节到 360° 距离数据的解析。

#### 数据接收

```c
void Update_LIDAR(void)
```
- 启动 USART1 的 DMA 循环接收，缓冲区大小 2400 字节
- DMA 循环模式下，硬件自动将串口数据写入缓冲区，写满后从头覆盖

#### 数据解析

```c
void Decode_Lidar_Data(void)
```
- 检测帧头 `0xAA 0x55`，跳过 `0x01` 类型包
- 从数据包中提取：起始角度、结束角度、采样点数量
- 对每个采样点计算实际角度（线性插值 + 三角校正）
- 将距离值写入 `LIDAR_DISTANCE[360]` 数组（单位：mm）
- 角度校正公式：`atan(21.8 × (155.3 - d) / (155.3 × d))`

#### 墙面检测

```c
void findLargestWall(uint16_t* lidar_data, Wall* main_wall)
```
- 扫描 120°~240° 范围内的距离数据
- 寻找最长的连续墙面（距离变化 ≤ 50mm 的连续点 ≥ 30 个）
- 使用最小二乘法拟合墙面直线
- 计算墙面法线角度 → 存入 `Lidar_Dir`

#### 障碍物检测

```c
int Detect_Distance(uint32_t begin_angle, uint32_t end_angle, uint32_t min_distance)
```
- 在指定角度范围内寻找最近障碍物
- 返回最近障碍物的角度，无障碍物返回 -1

#### OLED 雷达图

```c
void DrawRadarPoints(void)
```
- 将 360° 距离数据映射到 128×64 OLED 屏幕上
- 屏幕中心 (64, 32) 为雷达位置，向外辐射显示障碍物点

### TOF.c — TOF 测距传感器驱动

**文件位置：** `xiaoshi_func/TOF.c`

#### 数据接收

```c
void Update_TOF(void)
```
- 启动 USART2 和 USART3 的 DMA 接收，每次 10 字节
- DMA 普通模式下，收到 10 字节后触发中断，需要手动重启

#### 数据解析

```c
void Decode_TOF_Data(void)
```
- 从环形队列中提取完整的 10 字节指令帧
- 帧格式：`0xAC 0xCA + 数据(4字节) + 校验 + 0xDC 0xCD`
- 距离值 = 4 字节大端整数 ÷ 100（单位：mm）

### command.c — 环形队列与 SPI 数据打包

**文件位置：** `xiaoshi_func/command.c`

#### 环形队列

为每个 TOF 传感器各维护一个 20 字节的环形缓冲区：

```c
typedef struct {
    uint8_t buffer[20];   // 数据缓冲区
    uint8_t readIndex;    // 读指针
    uint8_t writeIndex;   // 写指针
} TOFCmd_t;
```

提供以下操作：
- `Command_Write()` — 写入数据（中断中调用）
- `Command_GetCommand()` — 读取一帧完整指令（主循环中调用）
- `Command_GetLength()` — 查询未读数据长度
- `Command_GetRemain()` — 查询剩余空间

#### SPI 数据编码

```c
void SPI_Encode_Data(void)
```
- 将雷达 90°~270° 的 180 个距离点复制到 `SPI_DATA[1~180]`
- 将墙面方向角写入 `SPI_DATA[181]`
- 将 TOF 左/右距离写入 `SPI_DATA[182]` 和 `SPI_DATA[183]`

### OLED.c — OLED 显示驱动

**文件位置：** `xiaoshi_func/OLED.c`

移植自江协科技的 OLED 驱动库，提供：
- 基础绘图：画点、画线、画矩形、画圆、画三角
- 文字显示：字符、字符串、数字、中文
- 区域刷新：局部更新显存

### usb_func.c — USB 虚拟串口调试

**文件位置：** `xiaoshi_func/usb_func.c`

- `USBVcom_printf()` — 通过 USB CDC 发送格式化字符串（类似 printf）
- `Reload_USB()` — 上电时拉低 PA11/PA12 模拟 USB 断开，确保主机重新枚举设备

---

## SPI 输出协议

本模块作为从机，通过 SPI2 向主控输出数据。每 100ms 发送一帧，每帧 190 个 `uint16_t`（共 380 字节）。

### 帧格式

```
偏移量    字段            数据类型    说明
─────────────────────────────────────────────────────────
[0]      帧头            uint16     0xAFFA
[1~180]  雷达距离数据     uint16[]   90°~270° 共 180 个点, 单位 mm
                                    0xFFFF = 无效/未检测到
[181]    YAW 方向角       uint16     墙面法线角度 (度)
                                    0xFFFF = 未检测到墙面
[182]    TOF 左距离       uint16     左侧 TOF 测距值, 单位 mm
                                    0xFFFF = 传感器超时
[183]    TOF 右距离       uint16     右侧 TOF 测距值, 单位 mm
                                    0xFFFF = 传感器超时
[184~188] 保留            uint16[]   预留, 当前为 0
[189]    帧尾            uint16     0xBEEB
```

### SPI 物理参数

| 参数 | 值 |
|------|-----|
| 模式 | Master |
| 数据宽度 | 16 bit |
| 时钟频率 | 18 Mbps (APB1 36MHz ÷ 2) |
| 时钟极性 | CPOL = 0 (空闲低电平) |
| 时钟相位 | CPHA = 0 (第一个边沿采样) |
| 片选 | 硬件 NSS (PB12) |

---

## 数据流向图

```
                                    ┌─────────────┐
                                    │  YDLIDAR X2  │
                                    │  (激光雷达)   │
                                    └──────┬───────┘
                                           │ USART1 115200
                                           │ DMA 循环接收 (2400B)
                                           ▼
                                   ┌───────────────┐
                                   │  DATA[2400]    │
                                   │  原始字节缓冲   │
                                   └───────┬───────┘
                                           │ UART 中断 → 标志位
                                           ▼
┌──────────────┐                 ┌───────────────────┐
│  TOF 左传感器  │                 │  Decode_Lidar_Data │
│              │                 │  帧头匹配 + 角度计算 │
└──────┬───────┘                 └─────────┬─────────┘
       │ USART2 115200                     │
       │ DMA 普通接收 (10B)                 ▼
       ▼                         ┌───────────────────┐
┌──────────────┐                 │ LIDAR_DISTANCE[360]│
│ TOFCmd_L     │                 │ 360° 距离数据 (mm) │
│ 环形队列 20B  │                 └─────────┬─────────┘
└──────┬───────┘                           │
       │                                   ▼
       │                          ┌───────────────────┐
       │                          │  findLargestWall   │
       │                          │  墙面检测 + 最小二乘│
       │                          └─────────┬─────────┘
       │                                    │
       ▼                                    ▼
┌──────────────┐                 ┌───────────────────┐
│ TOFCmd_R     │                 │   Lidar_Dir (YAW)  │
│ 环形队列 20B  │                 │   墙面法线角度      │
└──────┬───────┘                 └─────────┬─────────┘
       │                                   │
       │ USART3 115200                     │
       ▼                                   │
┌──────────────┐                           │
│  TOF 右传感器  │                           │
└──────────────┘                           │
       │                                   │
       ▼                                   ▼
┌──────────────────────────────────────────────────┐
│              TIM3 中断 (每 100ms)                  │
│                                                   │
│  SPI_Encode_Data():                               │
│    SPI_DATA[0]   = 0xAFFA (帧头)                   │
│    SPI_DATA[1~180] = LIDAR_DISTANCE[90~270]        │
│    SPI_DATA[181] = Lidar_Dir                       │
│    SPI_DATA[182] = TOF_Distance_L                  │
│    SPI_DATA[183] = TOF_Distance_R                  │
│    SPI_DATA[189] = 0xBEEB (帧尾)                   │
│                                                   │
│  HAL_SPI_Transmit(SPI_DATA, 190)  →  发送给主控     │
└──────────────────────────────────────────────────┘
```

---

## 超时保护机制

系统对每个传感器独立计时，防止通信中断导致数据停滞：

```
TIM3 中断 (100ms)
  │
  ├─ LIDAR_RESV_TIMEOUT++
  │   └─ 如果 > 20 (即 2 秒无新数据):
  │       ├─ 清零 SPI_DATA 中的雷达数据 (设为 0xFFFF)
  │       ├─ YAW 设为 0xFFFF
  │       ├─ 重新初始化 USART1 (MX_USART1_UART_Init)
  │       └─ 重启 DMA 接收
  │
  ├─ TOF_L_RESV_TIMEOUT++
  │   └─ 如果 > 5 (即 500ms 无新数据):
  │       ├─ SPI_DATA[182] 设为 0xFFFF
  │       ├─ 重新初始化 USART2
  │       └─ 重启 DMA 接收
  │
  └─ TOF_R_RESV_TIMEOUT++
      └─ 如果 > 5 (即 500ms 无新数据):
          ├─ SPI_DATA[183] 设为 0xFFFF
          ├─ 重新初始化 USART3
          └─ 重启 DMA 接收
```

每次传感器成功接收数据时，对应计数器会被清零（在 UART 中断回调中）。

---

## 编译方法

### 使用 Keil MDK

1. 用 Keil MDK-ARM V5.32 或更高版本打开 `MDK-ARM/*.uvprojx`
2. 点击 Build 编译工程
3. 通过 ST-Link 或 J-Link 烧录到 STM32F103C8T6

### 使用 STM32CubeMX

1. 用 STM32CubeMX 6.14.1 打开 `CORE_C8T6.ioc`
2. 可修改外设配置后重新生成代码
3. 生成后用 Keil 或其他工具链编译

---

## 工程结构

```
├── Core/                          # STM32 HAL 核心代码 (CubeMX 生成)
│   ├── Inc/                       # 头文件
│   │   ├── main.h                 # 主程序头文件, 引脚定义
│   │   ├── dma.h                  # DMA 配置
│   │   ├── spi.h                  # SPI2 配置
│   │   ├── tim.h                  # TIM3 配置
│   │   ├── usart.h                # USART1/2/3 配置
│   │   └── gpio.h                 # GPIO 配置
│   └── Src/                       # 源文件
│       ├── main.c                 # 程序入口, 中断回调, 主循环
│       ├── dma.c                  # DMA 初始化
│       ├── spi.c                  # SPI2 初始化 (16bit, 18Mbps)
│       ├── tim.c                  # TIM3 初始化 (100ms 周期)
│       ├── usart.c                # USART1/2/3 初始化 (115200)
│       ├── gpio.c                 # GPIO 初始化
│       ├── stm32f1xx_it.c         # 中断向量表
│       ├── stm32f1xx_hal_msp.c    # HAL MSP 初始化
│       └── system_stm32f1xx.c     # 系统初始化
│
├── xiaoshi_func/                  # ★ 应用层代码 (自己编写的部分)
│   ├── LIDAR.c / LIDAR.h         # YDLIDAR X2 驱动: 数据解析, 墙面检测, 雷达图
│   ├── TOF.c / TOF.h             # TOF 传感器驱动: 左右测距数据解析
│   ├── command.c / command.h      # 环形队列, SPI 数据编码, 超时检测
│   ├── OLED.c / OLED.h           # OLED 显示驱动 (128×64)
│   ├── OLED_Data.c / OLED_Data.h # OLED 字库和图形数据
│   ├── myfunc.c / myfunc.h       # 工具函数 (当前为空)
│   └── usb_func.c / usb_func.h   # USB CDC 虚拟串口 printf
│
├── Drivers/                       # ST 官方驱动库 (CubeMX 生成)
│   ├── CMSIS/                     # ARM CMSIS 核心头文件
│   └── STM32F1xx_HAL_Driver/      # STM32 HAL 库
│
├── Middlewares/                    # USB 中间件
│   └── ST/STM32_USB_Device_Library/
│
├── USB_DEVICE/                    # USB CDC 设备实现
│   ├── App/                       # USB CDC 应用层
│   └── Target/                    # USB 底层驱动
│
├── MDK-ARM/                       # Keil 工程文件
│   └── *.uvprojx                  # Keil 项目文件
│
├── CORE_C8T6.ioc                  # STM32CubeMX 工程配置文件
├── .mxproject                     # CubeMX 项目元数据
├── .gitignore                     # Git 忽略规则
├── LICENSE                        # MIT 许可证
└── README.md                      # 本文档
```

标有 ★ 的 `xiaoshi_func/` 目录是作者编写的应用逻辑，其余均为 STM32CubeMX 自动生成或 ST 官方库。

---

## 许可证

[MIT License](LICENSE) © 2026 xiaoshijourney
