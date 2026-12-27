# CC2530（接收板侧）LD06 接收与 P0.4/P0.5 透传固件配置说明

> **芯片型号说明**：任务提示词中目录与名称写为 `CC2350`，本工程实际硬件芯片为 **TI CC2530F256**（头文件 `ioCC2530.h`，当前实物为**接收板 / 协调器**）。目录名保留 `firmware/cc2350/` 以严格符合交付路径规范。

---

## 1. 硬件接线核对（必须共地，3.3V TTL）

| 信号方向 | 源端引脚 | 目标端引脚 | CC2530 外设配置 | 说明 |
|---|---|---|---|---|
| LD06 → CC2530 | **LD06 DATA (TX)** | **CC2530 P11 (`P1_1`)** | Timer 1 Alt 2 Ch 1 捕获输入 | 230400 8N1，3.3V TTL，内部上拉 |
| ESP32 → CC2530 | **ESP32-Nano D11 (TX)** | **CC2530 P0.5** | USART1 Alt 1 RX | 230400 8N1，硬件 UART |
| CC2530 → ESP32 | **CC2530 P0.4** | **ESP32-Nano D12 (RX)** | USART1 Alt 1 TX | 230400 8N1，硬件 UART |
| 公共参考地 | **GND** | **GND** | 共地 | 严禁 5V 直接接入 CC2530 / ESP32 |

> **LD06 供电说明**：LD06 模块本体 VCC 需要 **5V** 供电（电机驱动），但其 **DATA 信号为 3.3V TTL**；切勿将 LD06 的 5V 电源脚接到 CC2530 的 3.3V IO 口。

---

## 2. 集中配置常量（`ld06_config.h`）

| 常量 | 值 | 说明 |
|---|---|---|
| `LD06_UART_BAUDRATE` | `230400UL` | LD06 与 USART1 统一波特率 |
| `LD06_UART1_BAUD_M` / `E` | `216` / `12` | 32 MHz 时钟下 USART1 实际波特率 `230468.75 bps`（误差 `+0.03%`） |
| `LD06_CLKCONCMD_VALUE` | `0x08u` | 系统时钟 `32 MHz` XOSC，Timer 1 基准时钟 `TICKSPD = 16 MHz` |
| `LD06_BIT_TICKS` / `LD06_STOP_SAMPLE_TICKS` | `69` / `660` | `16 MHz / 230400 = 69.444` ticks/bit，停止位正中采样 `9.5 bit = 660` ticks |
| `LD06_RX_P1_MASK` | `0x02u` | `P1_1`（P11）引脚掩码 |
| `LD06_USART1_P0_MASK` | `0x30u` | `P0_4` (TX) + `P0_5` (RX) |
| `LD06_RX_RING_SIZE` | `256u` | P1.1 捕获无锁 SPSC 环形缓冲区大小 |

---

## 3. 工作机制与设计决策

1. **为什么 P0.4/P0.5 使用硬件 USART1，而 P1.1 使用 Timer 1 Alt 2 Ch 1 捕获？**
   - CC2530 仅有两个硬件 USART：`USART0`（Alt 1: `P0.2/P0.3`，Alt 2: `P1.4/P1.5`）和 `USART1`（Alt 1: `P0.5 RX / P0.4 TX`，Alt 2: `P1.7/P1.6`）。
   - `P1.1`（P11）没有硬件 USART RX 复用，但在 `PERCFG.T1CFG = 1`（Timer 1 Alt 2）下恰好对应 **Timer 1 Channel 1 (`T1CC1`)** 硬件输入捕获通道。
   - 本驱动在空闲态仅使能下降沿捕获（零 CPU 占用），起始边沿由硬件精确锁存 `T1CC1`，随后切换双边沿捕获并设置 Ch 0 在 `9.5 bit`（停止位正中）比较中断，**按起始边沿绝对差值 `(elapsed + 35) / 69` 计算位偏移**，避免累计舍入误差。
2. **纯字节流透传**：
   - CC2530 侧不解析 LD06 47 字节帧，也不向 `P0.4` 混入调试文本，确保 PC 端 `LD06Parser` 接收纯净二进制流。
3. **双向通道电气安全**：
   - `P0.5`（USART1 RX）已开启 `URX1_VECTOR` 接收中断并缓存来自 ESP32-Nano `D11` 的下行字节（通过 `on_uplink_byte` 回调扩展）；但因 LD06 `DATA` 引脚为推挽 TX 输出，严禁将 `P1.1` 直接切为推挽输出以免电平短路。
4. **纯字节透传与协调器 ZStack 共存注意事项（重要！）**：
   - 本目录 `main.c` 为**独立纯透传验证固件**（无 ZigBee RF 中断抢占，Timer 1 可独占高优先级捕获 230400 bps）。
   - 若需合并到现有 `firmware/cc2530/GenericApp.c`（ZStack 协调器）：
     - `GenericApp.c` 已经使用了 `USART1 Alt 1 (P0.4/P0.5)`（原本 115200 bps）与 `Timer 1 Alt 2 Ch 3 (P0.7)`（蜂鸣器 2 kHz PWM），二者在引脚复用上与 `P1.1`（Ch 1）**不冲突**；
     - 但 ZStack RF 射频中断在 230400 bps（位宽 4.34 µs）下可能偶发抢占 Timer 1 ISR，引入误码。
     - **联调验收建议**：直接运行本透传固件（或关闭 RF 期间）连接 ESP32-Nano 与 PC 端可视化工具运行 5 分钟，观察 PC HUD 中的 **CRC 失败率** 与 **重同步次数**，实测 230400 bps 下的真实误码率；若同时开启 ZigBee 组网且误码率升高，建议保留独立 CC2530 桥接板或将 LD06 接入具备硬件 UART 的扩展口。

---

## 4. 编译与 230400 bps 误码率验证步骤

1. **IAR 编译验证**：使用本机 IAR 8051 (`IarBuild.exe`) 编译 `main.c`、`ld06_rx_p11.c`、`ld06_bridge_usart1.c`（均已在本机实测 0 错误 0 警告，见交接文档记录）。
2. **下载到接收板**：使用 SmartRF Flash Programmer / CC Debugger 将生成的 `.hex` 烧录至 CC2530 接收板（确认接收板与 LD06、ESP32-Nano 共地）。
3. **链路误码率实测**：
   - 将 ESP32-Nano 连接 PC，运行：
     ```bash
     python ld06/visualizer/app.py --port COMx --baud 230400
     ```
     或使用解析器脚本连续采集 5 分钟并统计：
     - `valid_frames`（有效包数）
     - `crc_failures`（CRC 失败数，要求接近 0）
     - `resync_count`（重同步次数）
   - 可用逻辑分析仪或示波器复核 `P1.1` 输入波形（3.3V TTL，位宽 4.34 µs）与 `P0.4` 输出波形。
