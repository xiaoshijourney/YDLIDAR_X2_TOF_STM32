# YDLIDAR X2 + TOF 驱动 — STM32 多传感器环境感知系统

> **YDLIDAR X2 激光雷达 + 双 TOF 测距** 三路传感器融合，STM32F103C8T6 驱动，SPI 实时输出

---

## 核心功能亮点

### 🧱 墙面角度检测（YAW 输出）

实时检测正前方墙面，输出墙面法线偏转角：

```c
// 扫描 120°~240° 范围，寻找最长连续墙面
// 相邻点距离变化 ≤ 50mm 的连续有效点 ≥ 30 个即认定为墙面
findLargestWall(LIDAR_DISTANCE, &main_wall);

// 最小二乘法拟合墙面直线 → 计算墙面法线角度
// 输出: Lidar_Dir（墙面法线与正前方的夹角，单位：度）
// 0xFFFF = 未检测到墙面
```

**算法流程：**
1. 遍历 120°~240° 范围内的距离数据，寻找最长连续平面段
2. 将候选墙面点转换为笛卡尔坐标
3. 最小二乘法拟合直线 → 计算直线斜率
4. 取法线方向 → 转换为角度 → 输出 `Lidar_Dir`

**应用场景：** 沿墙行走、姿态校准、方向纠偏

---

### 📡 OLED 实时雷达图（360° 扫描可视化）

将 YDLIDAR X2 的 360° 扫描数据实时渲染到 128×64 OLED 屏幕上：

```c
DrawRadarPoints();
// 屏幕中心 (64, 32) = 雷达位置
// 360 个方向的障碍物点向外辐射显示
// 有效距离映射到 0~25 像素半径
// 无效点自动跳过，中心绘制雷达标记
```

**效果：** 随雷达旋转实时刷新，直观显示周围环境轮廓

---

### 📏 双 TOF 精确测距

左右各一个 TOF 传感器，毫米级精度，独立超时保护：

| 传感器 | 测距精度 | 超时阈值 |
|--------|---------|---------|
| TOF 左 | 毫米级 | 500ms |
| TOF 右 | 毫米级 | 500ms |

---

## 系统总览

| 模块 | 型号/规格 | 说明 |
|------|-----------|------|
| 主控 | STM32F103C8T6 | Cortex-M3, 72MHz, 64KB Flash, 20KB RAM |
| 激光雷达 | **YDLIDAR X2** | 360° 扫描, 角分辨率 1°, 测距 0.12~8m |
| TOF 传感器 ×2 | 激光测距模块 | 左右各一个, UART 接口, 毫米级精度 |
| 显示屏 | 0.96" OLED (128×64) | SPI/I2C, 雷达图实时渲染 |
| 调试接口 | USB CDC | 虚拟串口, 格式化输出 |
| 数据输出 | SPI 从机 | 每 100ms 输出 380 字节帧 |

---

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

### 第 1 阶段：硬件初始化（毫秒级）

```
上电复位
  │
  ├─ HAL_Init()                    ← HAL 库初始化, 配置 SysTick
  ├─ Reload_USB()                  ← 拉低 PA11/PA12, 模拟 USB 断开再重连
  ├─ SystemClock_Config()          ← 配置系统时钟: HSE 8MHz × PLL9 = 72MHz
  │                                   APB1 = 36MHz, APB2 = 72MHz, USB = 48MHz
  │
  ├─ MX_GPIO_Init()               ← 初始化 LED 引脚 (PA1, PB2)
  ├─ MX_DMA_Init()                ← 初始化 DMA 控制器
  ├─ MX_SPI2_Init()               ← SPI2: Master, 16bit, 18Mbps, 硬件 NSS
  ├─ MX_USART1_UART_Init()        ← USART1: 115200 (雷达)
  ├─ MX_USART2_UART_Init()        ← USART2: 115200 (TOF 左)
  ├─ MX_USART3_UART_Init()        ← USART3: 115200 (TOF 右)
  ├─ MX_USB_DEVICE_Init()         ← USB CDC 虚拟串口初始化
  └─ MX_TIM3_Init()               ← TIM3: 72MHz / 7200 / 1000 = 100ms 周期
```

### 第 2 阶段：应用初始化

```
  ├─ SPI_Data_Init()               ← 帧头 0xAFFA, 帧尾 0xBEEB
  ├─ Update_LIDAR()                ← 启动 USART1 DMA 循环接收 (2400 字节)
  ├─ Update_TOF()                  ← 启动 USART2/3 DMA 接收 (各 10 字节)
  └─ HAL_TIM_Base_Start_IT()       ← 启动 TIM3 定时器中断 (每 100ms)
```

### 第 3 阶段：正常运行

#### 路径 A：主循环（持续轮询）

```
while(1) {
    Decode_Lidar_Data()    ← 解析 360° 距离 → 检测墙面角度 → 更新 Lidar_Dir
    Decode_TOF_Data()      ← 从环形队列提取 TOF 数据 → 更新左右距离
}
```

#### 路径 B：定时中断（每 100ms）

```
TIM3 中断触发
  ├─ 超时计数器 +1
  ├─ SPI_Encode_Data()     ← 雷达180点 + YAW角 + TOF左右 → SPI_DATA[]
  ├─ Check_TimeOut()       ← 超时 → 清零数据 → 重新初始化外设
  └─ HAL_SPI_Transmit()    ← SPI2 发送 190 个 uint16_t (380 字节)
```

### 运行时可视化

| 现象 | 含义 |
|------|------|
| **PA1 LED 闪烁** | YDLIDAR X2 正在接收数据（每次 DMA 完成翻转） |
| **PB2 LED 闪烁** | TOF 传感器正在接收数据 |
| **SPI 持续输出** | 每 100ms 一帧，帧头 `0xAFFA`，帧尾 `0xBEEB` |
| **OLED 雷达图** | 360° 障碍物点实时渲染（需取消注释 `DrawRadarPoints()`） |
| **USB 虚拟串口** | COM 口调试输出（需取消注释 `USBVcom_printf()`） |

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
│    SPI_DATA[181] = Lidar_Dir (墙面角度)             │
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
  │   └─ > 20 (2秒): 清零雷达数据 → 重新初始化 USART1 → 重启 DMA
  │
  ├─ TOF_L_RESV_TIMEOUT++
  │   └─ > 5 (500ms): 置 0xFFFF → 重新初始化 USART2 → 重启 DMA
  │
  └─ TOF_R_RESV_TIMEOUT++
      └─ > 5 (500ms): 置 0xFFFF → 重新初始化 USART3 → 重启 DMA
```

每次传感器成功接收数据时，对应计数器清零。

---

## 代码模块详解

### LIDAR.c — YDLIDAR X2 激光雷达驱动

**文件位置：** `xiaoshi_func/LIDAR.c`

整个项目最核心的模块，完成从原始字节到 360° 距离数据的解析，以及墙面角度检测和雷达图渲染。

| 函数 | 功能 |
|------|------|
| `Update_LIDAR()` | 启动 USART1 DMA 循环接收 (2400B) |
| `Decode_Lidar_Data()` | 解析原始字节 → 填充 `LIDAR_DISTANCE[360]` |
| `findLargestWall()` | 最小二乘法墙面检测 → 输出法线角度 |
| `Detect_Distance()` | 指定角度范围障碍物检测 |
| `DrawRadarPoints()` | 360° 距离数据 → OLED 雷达图渲染 |

**数据解析关键参数：**
- 帧头匹配：`0xAA 0x55`，排除 `0x01` 类型包
- 角度计算：线性插值 + 三角校正 `atan(21.8 × (155.3 - d) / (155.3 × d))`
- 距离单位：原始值 ÷ 4 = mm

### TOF.c — TOF 测距传感器驱动

**文件位置：** `xiaoshi_func/TOF.c`

| 函数 | 功能 |
|------|------|
| `Update_TOF()` | 启动 USART2/3 DMA 接收 (各 10B) |
| `Decode_TOF_Data()` | 环形队列提取帧 → 解析距离值 |

帧格式：`0xAC 0xCA + 数据(4B) + 校验 + 0xDC 0xCD`，距离 = 大端整数 ÷ 100 (mm)

### command.c — 环形队列与 SPI 数据打包

**文件位置：** `xiaoshi_func/command.c`

| 函数 | 功能 |
|------|------|
| `Command_Write()` | 写入环形队列（中断中调用） |
| `Command_GetCommand()` | 提取完整指令帧（主循环中调用） |
| `SPI_Encode_Data()` | 雷达180点 + YAW + TOF → SPI_DATA[] |
| `Check_TimeOut()` | 超时检测 → 清零 + 重新初始化 |

### OLED.c — OLED 显示驱动

**文件位置：** `xiaoshi_func/OLED.c`

移植自江协科技的 OLED 驱动库，提供画点/线/矩形/圆/三角、字符/字符串/数字/中文显示、区域刷新等功能。

### usb_func.c — USB 虚拟串口调试

**文件位置：** `xiaoshi_func/usb_func.c`

- `USBVcom_printf()` — USB CDC 格式化输出（类似 printf）
- `Reload_USB()` — 上电时模拟 USB 断开重连，确保主机枚举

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
│   │   ├── dma.h / spi.h / tim.h / usart.h / gpio.h
│   └── Src/                       # 源文件
│       ├── main.c                 # 程序入口, 中断回调, 主循环
│       ├── dma.c / spi.c / tim.c / usart.c / gpio.c
│       ├── stm32f1xx_it.c         # 中断向量表
│       └── stm32f1xx_hal_msp.c    # HAL MSP 初始化
│
├── xiaoshi_func/                  # ★ 应用层代码 (自己编写)
│   ├── LIDAR.c / LIDAR.h         # YDLIDAR X2 驱动: 解析, 墙面检测, 雷达图
│   ├── TOF.c / TOF.h             # TOF 传感器驱动: 左右测距解析
│   ├── command.c / command.h      # 环形队列, SPI 编码, 超时检测
│   ├── OLED.c / OLED.h           # OLED 显示驱动 (128×64)
│   ├── OLED_Data.c / OLED_Data.h # OLED 字库和图形数据
│   ├── myfunc.c / myfunc.h       # 工具函数 (预留)
│   └── usb_func.c / usb_func.h   # USB CDC 虚拟串口 printf
│
├── Drivers/                       # ST 官方驱动库 (CubeMX 生成)
├── Middlewares/                    # USB 中间件
├── USB_DEVICE/                    # USB CDC 设备实现
├── MDK-ARM/                       # Keil 工程文件
├── CORE_C8T6.ioc                  # STM32CubeMX 工程配置
├── LICENSE                        # MIT 许可证
└── README.md                      # 本文档
```

标有 ★ 的 `xiaoshi_func/` 目录是作者编写的应用逻辑，其余均为 STM32CubeMX 自动生成或 ST 官方库。

---

## 许可证

[MIT License](LICENSE) © 2026 xiaoshijourney
