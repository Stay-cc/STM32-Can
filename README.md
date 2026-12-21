# 基于 STM32 的 IMU 数据采集与 CAN 总线通信节点

> 模拟智能驾驶车辆中的传感器节点：MPU6500 姿态数据高频采集，经 CAN 总线实时上报，FreeRTOS 多任务调度。
> 大四软件工程 · 嵌入式方向项目实战

---

## 项目简介

本项目基于 **STM32F103C8T6**，通过 **I2C** 采集 **MPU6500** 的姿态数据（3 轴加速度 + 3 轴角速度），打包成 **CAN 标准帧**（500 kbps）实时上报至车载网络，并使用 **FreeRTOS** 构建多任务架构，模拟真实车载传感器节点的工作方式。

## 技术栈

| 类别 | 技术 |
|---|---|
| 主控 | STM32F103C8T6（Cortex-M3 @ 72MHz） |
| IMU | MPU6500（I2C，地址 0x68） |
| 通信 | CAN 2.0B，500 kbps，标准帧 |
| 收发器 | SN65HVD230 |
| RTOS | FreeRTOS（CMSIS-RTOS V2） |
| 工具链 | STM32CubeMX + Keil MDK + HAL 库 |

## 系统架构

```
MPU6500 ──I2C2──▶ TaskIMU(采集) ──消息队列──▶ TaskCAN(发送) ──CAN──▶ 车载网络
                                             (50Hz)          (500kbps)

                        TaskLED(心跳) : PC13 周期闪烁，证明系统存活
```

三个任务通过 **消息队列**（`osMessageQueue`）解耦，避免全局变量竞态。

## 目录结构

```
CanProject/
├── Core/
│   ├── Inc/                  # 头文件
│   └── Src/
│       ├── main.c            # 主逻辑 + 三个任务 + CAN/IMU 驱动
│       └── freertos.c        # FreeRTOS 配置（CubeMX 生成）
├── Drivers/                  # HAL 库驱动（CubeMX 生成）
├── Middlewares/              # FreeRTOS 内核（CubeMX 生成）
├── MDK-ARM/                  # Keil 工程文件
└── CanProject.ioc            # CubeMX 工程配置
```

## 硬件连接

| 模块 | 引脚 | STM32 引脚 |
|---|---|---|
| MPU6500 | SCL | PB10（I2C2_SCL） |
| MPU6500 | SDA | PB11（I2C2_SDA） |
| MPU6500 | VCC / GND | 3.3V / GND |
| SN65HVD230 | TXD | PA12（CAN1_TX） |
| SN65HVD230 | RXD | PA11（CAN1_RX） |
| USB-TTL | RXD | PA9（USART1_TX） |
| USB-TTL | TXD | PA10（USART1_RX） |
| LED | PC13 | 板载（低电平点亮） |

## CAN 数据帧协议

**帧 ID：`0x100`**（标准帧，IMU 姿态数据）

| 字节 | 0-1 | 2-3 | 4-5 | 6-7 |
|---|---|---|---|---|
| 内容 | AX | AY | AZ | GX |

- 数据为 `int16`，大端序（高字节在前）；
- 波特率 500 kbps：APB1(36MHz) / (Prescaler 9 × (1+BS1 6+BS2 1)) = 500k。

## 编译与烧录

1. 用 **STM32CubeMX** 打开 `CanProject.ioc`，确认时钟（HSE→PLL×9→72MHz）与外设（USART1、I2C2、CAN、FreeRTOS）；
2. 用 **Keil MDK** 打开 `MDK-ARM/CanProject.uvprojx`；
3. 勾选 `Use MicroLIB`（Target 选项），Timebase 用 TIM1；
4. 编译（F7）→ 烧录（F8，ST-Link，勾 `Reset and Run`）。

## 运行效果

烧录后串口助手（115200）输出：

```
===== IMU + CAN Node =====
MPU WHO_AM_I = 0x70 (OK, I2C 通信正常)
===== CAN Loopback Test =====
>>> Loopback OK! CAN 配置和收发都正常 <<<
AX=... AY=... AZ=... | GX=... GY=... GZ=...   （持续刷新）
```

## 开发进度

- [x] 点灯 + 串口打印
- [x] MPU6500 采集（I2C2）
- [x] CAN 回环测试（500 kbps）
- [x] FreeRTOS 三任务 + 消息队列
- [ ] 切正常模式 + USB-CAN 上物理总线验证（待购 USB-CAN）
- [ ] 6 轴全发 / 姿态解算（可选优化）

## 参考资料

详见 `docs/` 目录下的分阶段文档与项目总结。

---

*Author: 大四软件工程 · 嵌入式方向 | 2026-12*
