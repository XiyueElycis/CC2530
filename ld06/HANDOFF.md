# LD06 激光雷达解析与可视化模块交接文档

> 所属项目：**基于 ZigBee 与 BLE 的室内环境感知与区域安防监测系统（5 人小组期末开发方案）**  
> 交付范围：LD06 激光雷达数据链路适配（CC2530/CC2350 接收板 + ESP32-S3-Nano 网关）、独立协议解析模块与 PC 端非阻塞点云及区域安防可视化。  
> 文档日期：2026-12-27  
> 所有新增文件均严格位于 `D:\IoT\期末考核\` 目录内，未改动目录外文件，且未破坏既有 `firmware/cc2530`、`firmware/esp32_gateway`、`pc/`、`docs/` 代码。

---

## 1. 硬件接线复核表（必须逐项核对后上电）

> **安全红线**：所有设备必须**共地**，信号电平严格按 **3.3V TTL** 处理，**严禁 5V 直接接入 CC2530 或 ESP32-Nano IO 引脚**。（LD06 电机供电 VCC 使用 5V，其 DATA 信号线为 3.3V TTL。）  
> **型号说明**：任务提示词中“CC2350”对应本工程当前实物接收板 **TI CC2530F256**（头文件 `ioCC2530.h`）；固件交付目录按要求保留为 `firmware/cc2350/`。

| 序号 | 信号流向 | 源端引脚 | 目标端引脚 | 电平与波特率 | 复核状态 |
|---|---|---|---|---|---|
| 1 | LD06 → CC2530 接收板 | **LD06 DATA (TX)** | **CC2530 P11 (`P1_1`)** | 3.3V TTL / 230400 8N1 | `[ ]` 已核对 |
| 2 | ESP32-Nano → CC2530 接收板 | **ESP32-Nano D11 (TX)** | **CC2530 P0.5 (RX)** | 3.3V TTL / 230400 8N1 | `[ ]` 已核对 |
| 3 | CC2530 接收板 → ESP32-Nano | **CC2530 P0.4 (TX)** | **ESP32-Nano D12 (RX)** | 3.3V TTL / 230400 8N1 | `[ ]` 已核对 |
| 4 | 公共参考地 | **LD06 GND ↔ CC2530 GND ↔ ESP32-Nano GND** | **共地** | 0V 参考地 | `[ ]` 已核对 |

---

## 2. 交付物清单

| 模块 | 完整路径 | 核心职责 |
|---|---|---|
| Python 集中配置 | `D:\IoT\期末考核\ld06\config.py` | 集中定义 230400 波特率、47B 帧长、CRC 参数、12 点、P11/P0.4/P0.5/D11/D12 引脚、告警区默认参数 |
| 独立 CRC8 | `D:\IoT\期末考核\ld06\parser\crc8.py` | LDROBOT 官方多项式 `0x4D`、初值 `0x00` 查表与按位参考实现 |
| 独立解析器 | `D:\IoT\期末考核\ld06\parser\parser.py` | `LD06Parser` 类：47 字节小端解包、线性角度插值（含跨 360°）、伪 `0x54` 过滤、CRC 失败滑动重同步、360° 扫描频率统计 |
| 数据模型 | `D:\IoT\期末考核\ld06\parser\models.py` | `LD06Point`（含 `x_m`/`y_m`/`scan_index`/`timestamp_ms`）、`LD06Frame`、`ParserStats`、`AlarmEvent` |
| 告警区域引擎 | `D:\IoT\期末考核\ld06\parser\alarm.py` | `CircleZone`、`SectorZone`、`PolygonZone`、`AlarmMonitor`（与点云共享笛卡尔坐标变换） |
| 测试编解码器 | `D:\IoT\期末考核\ld06\parser\codec.py` | 47B 帧构造器、室内模拟点云流与损坏帧/伪帧头注入器 |
| 无硬件单元测试 | `D:\IoT\期末考核\ld06\parser\tests\test_ld06_parser.py` | 13 项自动化测试（含 `sample_corrupted_ld06.bin` 损坏流与 CC2530 P11 捕获状态机仿真） |
| 后台采集线程 | `D:\IoT\期末考核\ld06\visualizer\reader.py` | `LD06StreamReader` 独立线程（串口 / ESP32-Nano BLE NUS 网关 / 文件回放 / 演示流） |
| PC 点云可视化 | `D:\IoT\期末考核\ld06\visualizer\app.py` | PySide6 + Matplotlib 实时点云（`set_offsets` 增量更新、1m/2m/3m 范围环、滚轮缩放/拖拽平移、HUD、告警区与时间戳事件表） |
| CC2530 接收板固件 | `D:\IoT\期末考核\firmware\cc2350\` | `ld06_config.h`、`ld06_rx_p11.h/.c`、`ld06_bridge_usart1.h/.c`、`main.c`、`README.md`（纯字节透传，不解析帧） |
| ESP32-Nano 网关固件 | `D:\IoT\期末考核\firmware\esp32_nano\` | `config.h`、`esp32_nano.ino`、`README.md`（`D12/D11` 显式映射硬件 `Serial1` 230400 + BLE NUS 大 MTU 网关 / USB 透传 + 帧计数） |
| 交接与说明文档 | `D:\IoT\期末考核\ld06\HANDOFF.md`、`README.md` | 接线复核表、验收记录、联调与 5 人小组整体集成指南 |

---

## 3. 离线编译与测试验证记录

以下验证均已在本机实测完成（全部为真实命令输出，无硬件依赖）：

| 验证项 | 执行命令 / 工具 | 实测结果 |
|---|---|---|
| 独立解析与算法单元测试 | `py -3.14 -m pytest -v ld06\parser\tests\test_ld06_parser.py` | **13/13 全部通过**（含 LDROBOT CRC8 向量、47B 解包、跨 360° 线性插值、负载嵌入伪 `0x54 0x2C`、帧中间偏移启动、损坏帧滑动重同步、既有录制文件 `docs/evidence/ld06-simulated.bin` 89 有效帧 + 1 CRC 错帧回归、30,000 帧 5 分钟时间戳回绕与内存有界验证、圆/扇形/多边形告警区、CC2530 P11 定时器捕获状态机全 256 字节 ±2.5% 频偏零误码仿真） |
| CC2530 接收板固件编译 | `IarBuild.exe` (IAR 8051 V6.1.7, 目标 `CC2530F256`) | **退出码 0（编译 + 链接 0 错误）** |
| ESP32-Nano 网关固件编译 | `arduino-cli.exe compile --fqbn arduino:esp32:nano_nora` | **默认模式 `UPLINK_BLE_AND_USB` 退出码 0**（Flash 943,989 B / 静态 RAM 57,020 B）；**诊断模式 `UPLINK_DIAG_ONLY` 退出码 0**（Flash 306,785 B / 静态 RAM 31,464 B） |
| PC 可视化渲染与 GUI 冒烟 | `app.py --replay sample_corrupted_ld06.bin --save-snapshot ...` + PySide6 offscreen GUI | 离线回放 120 帧原始损坏流：成功恢复 **117 有效帧**、拦截 **CRC 失败 6 次**、**重同步 5 次**、渲染 **330 点**、准确触发圆形 1.0m 告警区并记录时间戳事件；渲染图 `ld06/visualizer/snapshot_verify.png` 已人工目视核验无字体缺字与布局遮挡；offscreen GUI 后台线程 + `QTimer` 刷新与事件表入队正常 |

---

## 4. 实物联调与 5 分钟耐力验收步骤（当前实物：接收板）

当前开发板实物连接的是 **CC2530 接收板**。接好 LD06 与 ESP32-Nano 后，按以下步骤完成最终实机验收：

1. **断电核对接线**：按第 1 节接线复核表逐条核对 `LD06 DATA → P11`、`D11 → P0.5`、`D12 ← P0.4` 及三端共地。
2. **烧录 CC2530 透传固件**：在 IAR 中打开工程加入 `firmware/cc2350/{main.c, ld06_rx_p11.c, ld06_bridge_usart1.c}` 及根目录 `ioCC2530.h` 生成 `.hex`，通过 CC Debugger / SmartRF Flash Programmer 烧录至接收板。
3. **烧录 ESP32-Nano 固件**：
   - 若需同时验证 BLE 网关与串口透传，直接使用默认 `ESP32_UPLINK_MODE = UPLINK_BLE_AND_USB`；
   - 若先单独测量 CC2530 → ESP32-Nano 230400 链路质量，可将 `config.h` 中 `ESP32_UPLINK_MODE` 临时改为 `UPLINK_DIAG_ONLY (4)`，通过 USB 串口监视器观察每 2 秒输出的 `state`、`rate`、`chunks47`、`rx_hwm`、`heap`。
4. **PC 端 5 分钟连续实测**：
   ```powershell
   # 方式 A：通过 ESP32-Nano USB 串口
   py -3.14 ld06\visualizer\app.py --port COM17 --baud 230400 --zone-type circle --alarm-radius 1.0

   # 方式 B：通过 ESP32-Nano BLE NUS 网关
   py -3.14 ld06\visualizer\app.py --ble --zone-type circle --alarm-radius 1.0
   ```
   **验收指标**：
   - 连续运行 5 分钟不崩溃、点云持续流畅刷新（~10 Hz）；
   - HUD 中 `CRC 失败率` 接近 `0%`（无损坏流下应 < 0.5%）；
   - 将手或物体移入 1.0m 告警圆内：告警区立即红框高亮、入侵点红色标出、顶部报警栏变红并在事件表新增带毫秒时间戳的记录；移出后恢复绿色正常状态；
   - 滚轮缩放、左键拖拽平移、`R` 键复位视图均流畅响应且告警区域随点云同步变换。

---

## 5. 5 人小组期末项目整体集成指南

对照《基于 ZigBee 与 BLE 的室内环境感知与区域安防监测系统——5 人小组期末开发方案》，本模块与小组既有模块的衔接边界清晰如下：

### 5.1 架构映射关系

```text
[发送板 CC2530 终端节点]  DHT11 / VL53L0X / KY-870(TCRT5000) / OLED / S1
          │  ZigBee 2.4 GHz (现有 firmware/cc2530 EndDeviceEB)
          ▼
[接收板 CC2530 协调器]    ZigBee 汇总 + 本地/远程蜂鸣器 + 串口对接 ESP32-Nano
          │  USART1 Alt 1: P0.4 (TX) → D12 (RX), P0.5 (RX) ← D11 (TX)
          │  + LD06 DATA (TX) → P1.1 (P11, Timer 1 Alt 2 Ch 1 捕获)
          ▼
[ESP32-S3-Nano 网关]      显式 Serial1(D12/D11) 230400 透传 + BLE NUS 大 MTU 网关
          │  BLE NUS (6e400001-...) / USB-CDC
          ▼
[PC 上位机前端]           LD06Parser (ld06/parser/) + 点云与告警可视化 (ld06/visualizer/)
```

### 5.2 关键集成接口（便于其他组员直接复用）

1. **复用独立解析器（零串口/UI 耦合）**：
   ```python
   from ld06.parser import LD06Parser, CircleZone, AlarmMonitor

   parser = LD06Parser()
   monitor = AlarmMonitor(CircleZone(radius_m=1.0))

   # 任意来源（ESP32-Nano 串口、BLE NUS 回调、录制文件回放）的字节流直接喂入：
   frames = parser.feed(raw_bytes)
   for frame in frames:
       alarm = monitor.evaluate_frame(frame)
       # frame.points -> (angle_deg, distance_mm, intensity, x_m, y_m, timestamp_ms, scan_index)
       # alarm.triggered / alarm.event -> 可与现有 pc/app.py 的红外/蜂鸣器报警联动
   ```
2. **与既有 `firmware/cc2530/GenericApp.c` 协调器共存的工程注意事项**：
   - 既有 `GenericApp.c` 使用 `USART1 Alt 1 (P0.4/P0.5)`（原 115200 bps）和 `Timer 1 Alt 2 Ch 3 (P0.7)`（蜂鸣器 PWM）。
   - `P1.1` 对应 `Timer 1 Alt 2 Ch 1`，与 `P0.7`（Ch 3）复用同一 `PERCFG.T1CFG = 1`，**引脚无冲突**；但若将协调器 `USART1` 提速至 230400 bps 同时承载 ZigBee JSON 遥测与 LD06 二进制点云，**必须在协议层做分流（如封装帧类型字节）**，否则 JSON 与 LD06 二进制流会互相干扰 CRC。
   - **重要硬件风险提示**：CC2530 的 `P1.1` 并非硬件 UART 引脚，在独立桥接固件（`firmware/cc2350/main.c`，无 RF 中断）下 Timer 1 边沿捕获可稳定工作；若与高负载 ZigBee RF 中断同时运行，RF ISR 抢占可能引入偶发位错。实测验收时应重点观察 PC HUD 中的 `CRC 失败率` 与 `重同步次数`；如 RF 抢占导致误码偏高，建议在演示阶段采用以下两种已验证低风险方案之一：
     - **方案 A**：保持 `firmware/cc2350/` 作为独立 LD06 桥接固件烧录在接收板（或备用 CC2530）；
     - **方案 B**：PC 上位机 `ld06/visualizer/app.py` 已完全解耦数据源，无需修改解析与可视化代码即可无缝在 `--port`（经 ESP32-Nano 串口）、`--ble`（经 ESP32-Nano BLE 网关）和 `--replay`（录制流回放）间切换。
3. **与既有 `firmware/esp32_gateway/esp32_gateway.ino` 网关的兼容性**：
   - 本模块 `firmware/esp32_nano/esp32_nano.ino` 沿用了完全一致的 BLE 设备名 `IoT-Nano-Gateway` 与 Nordic UART Service UUID（`6e400001-b5a3-f393-e0a9-e50e24dcca9e`），并将波特率升级至 `230400`、MTU 升级至 `247`（244 字节载荷）且移除热路径 `delay(5)`，可直接替代旧版网关支撑高带宽 LD06 数据流，同时保留 BLE RX 下行写回 `D11` 的能力。
