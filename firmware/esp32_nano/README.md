# ESP32-S3-Nano（D11/D12 硬件串口映射与网关透传固件）

## 1. 硬件接口与显式串口映射

本固件面向目标板 **`arduino:esp32:nano_nora`**（Arduino Nano ESP32 / ESP32-S3-Nano），严格禁止使用 `SoftwareSerial`。

| 信号 | ESP32-Nano 引脚 | 底层硬件外设 / GPIO | 对端连接（CC2530 接收板） | 参数 |
|---|---|---|---|---|
| UART TX | **D11** | `Serial1` (`UART_NUM_1`) / GPIO38 | **CC2530 P0.5**（USART1 Alt 1 RX） | 230400 8N1，3.3V TTL |
| UART RX | **D12** | `Serial1` (`UART_NUM_1`) / GPIO47 | **CC2530 P0.4**（USART1 Alt 1 TX） | 230400 8N1，3.3V TTL |
| 公共参考地 | **GND** | GND | **GND**（与 LD06 / CC2530 共地） | 严禁 5V 逻辑接入 |
| PC 网关上行 | **USB-C / BLE** | USB-CDC (`Serial`) + BLE NUS | PC 前端 / `ld06/visualizer/app.py` | 双向透传 |

---

## 2. 工作模式切换（集中定义于 `config.h`）

| `ESP32_UPLINK_MODE` | 值 | 适用场景 |
|---|---|---|
| `UPLINK_BLE_AND_USB`（默认） | `1` | **推荐网关模式**：同时提供 BLE NUS 大 MTU（247B，无 `delay(5)` 限速）通知与 USB-CDC 原始二进制透传，兼顾前端 BLE 网关与 PC `--port` 点云可视化。 |
| `UPLINK_USB_ONLY` | `2` | 纯 USB 串口高速透传（不启用 BLE 协议栈，零额外内存占用）。 |
| `UPLINK_BLE_WITH_DIAG` | `3` | BLE 专供二进制 LD06 透传，USB 串口独立每 2 秒输出帧计数、吞吐率、高水位与堆内存日志。 |
| `UPLINK_DIAG_ONLY` | `4` | 纯链路诊断模式（用于测试 CC2530 → ESP32-Nano 230400 bps 误码率与 5 分钟稳定性）。 |

---

## 3. 编译与烧录（本机 `arduino-cli` 已实测通过）

在项目根目录 PowerShell 执行：

```powershell
$stage = 'D:\IoT\.iot-esp32-build'
$env:ARDUINO_DIRECTORIES_DATA = "$stage\portable-data"
$env:ARDUINO_DIRECTORIES_DOWNLOADS = "$stage\downloads"
$env:ARDUINO_DIRECTORIES_USER = "$stage\user"

New-Item -ItemType Directory -Force -Path "$stage\sketch\esp32_nano" | Out-Null
Copy-Item .\firmware\esp32_nano\config.h, .\firmware\esp32_nano\esp32_nano.ino "$stage\sketch\esp32_nano"

.\.build\tools\arduino-cli.exe compile --fqbn arduino:esp32:nano_nora `
  --build-path "$stage\ld06_release" `
  --output-dir "$stage\images\ld06_release" `
  "$stage\sketch\esp32_nano"

# 将 COM17 替换为实际枚举端口后烧录
.\.build\tools\arduino-cli.exe upload --fqbn arduino:esp32:nano_nora `
  --port COM17 `
  --input-dir "$stage\images\ld06_release" `
  "$stage\sketch\esp32_nano"
```

---

## 4. 与现有 BLE 网关的关系说明

- 现有 `firmware/esp32_gateway/esp32_gateway.ino` 使用 `115200` 波特率 + 20 字节分片 + `delay(5)`（理论上限 ~4 KB/s），用于低速 ZigBee JSON 遥测；
- LD06 雷达在 `230400` 波特率下平均吞吐 ~14.1 KB/s（突发 23 KB/s），因此本固件：
  1. 将 `Serial1` 波特率提升至 `230400`，RX 缓冲扩大至 `8192` 字节；
  2. 协商 BLE MTU 至 `247`（单包 244 字节）并移除热路径 `delay(5)`；
  3. 保持完全相同的 Nordic UART Service UUID（`6e400001-...`）和设备名 `IoT-Nano-Gateway`，并保留 BLE RX → `Serial1 (D11)` 下行写回能力，方便前端统一对接。
