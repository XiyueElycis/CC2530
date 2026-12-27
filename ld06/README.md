# LD06 激光雷达解析与可视化模块（CC2530/CC2350 + ESP32-Nano 接口版）

本目录包含独立于硬件与 UI 的 LD06 激光雷达解析模块、PC 端非阻塞实时点云与区域安防可视化工具、以及配套交接文档。

## 目录结构

```text
D:\IoT\期末考核\
├── firmware\
│   ├── cc2350\                     # CC2530 接收板侧 LD06 P11 接收 + P0.4/P0.5 USART1 230400 透传固件
│   │   ├── ld06_config.h           # 集中常量（引脚、时钟、230400 波特率、捕获定标、缓冲）
│   │   ├── ld06_rx_p11.h/.c        # Timer 1 Alt 2 Ch 1 硬件双边沿捕获 RX + Ch 0 停止位比较
│   │   ├── ld06_bridge_usart1.h/.c # USART1 Alt 1 (P0.4 TX / P0.5 RX) 230400 透传与双向回调
│   │   ├── main.c                  # 独立纯字节流转发主程序（不解析帧）
│   │   └── README.md               # 硬件配置、寄存器说明与 230400 误码率测试方法
│   └── esp32_nano\                 # ESP32-S3-Nano D11/D12 Serial1 硬件映射与 BLE/USB 网关固件
│       ├── config.h                # 集中常量（D11/D12、Serial1、230400、BLE NUS、模式宏）
│       ├── esp32_nano.ino          # 硬件 Serial1 透传 + BLE NUS 大 MTU 网关 + 帧计数链路状态
│       └── README.md               # 编译、烧录与 4 种工作模式切换说明
└── ld06\
    ├── config.py                   # Python 侧统一常量配置（与固件参数严格一致）
    ├── README.md                   # 快速使用说明（本文件）
    ├── HANDOFF.md                  # 完整模块交接文档、接线复核表与 5 人小组整体集成指南
    ├── parser\                     # 独立解析层（零 UI / 零串口依赖）
    │   ├── crc8.py                 # LDROBOT 官方 CRC8（poly=0x4D, init=0x00）
    │   ├── models.py               # LD06Point / LD06Frame / ParserStats / AlarmEvent
    │   ├── parser.py               # LD06Parser（47B 帧解析、滑动重同步、360° 扫描频率）
    │   ├── alarm.py                # CircleZone / SectorZone / PolygonZone / AlarmMonitor
    │   ├── codec.py                # 帧构造器、模拟流与损坏帧注入工具
    │   └── tests\
    │       ├── test_ld06_parser.py         # 13 项无硬件单元测试（pytest / unittest）
    │       └── sample_corrupted_ld06.bin   # 含损坏帧与伪帧头的离线测试录制文件
    └── visualizer\                 # PC 端非阻塞点云与区域安防可视化
        ├── reader.py               # 独立后台读取线程（串口 / BLE NUS 网关 / 回放 / 演示）
        ├── app.py                  # PySide6 + Matplotlib 实时点云与告警叠加界面
        └── snapshot_verify.png     # 离线回放验证渲染截图
```

## 快速运行

```powershell
# 1. 运行无硬件单元测试（全量覆盖 CRC8、47B 帧、跨零插值、伪帧头/损坏帧重同步、告警区、5 分钟耐力）
py -3.14 -m pytest -v ld06\parser\tests\test_ld06_parser.py

# 2. 从 ESP32-Nano 串口读取 LD06 字节流（230400 bps）
py -3.14 ld06\visualizer\app.py --port COM17 --baud 230400

# 3. 通过 ESP32-Nano BLE NUS 网关接收 LD06 字节流
py -3.14 ld06\visualizer\app.py --ble

# 4. 离线回放含损坏帧的原始字节文件，验证 CRC 拦截与自动重同步
py -3.14 ld06\visualizer\app.py --replay ld06\parser\tests\sample_corrupted_ld06.bin

# 5. 内置实时演示（无需硬件，支持圆形/扇形/多边形告警区实时切换）
py -3.14 ld06\visualizer\app.py --demo --inject-errors --zone-type circle --alarm-radius 1.0
```

详细接线复核、实测验证结果及 5 人小组期末项目集成交接方案请参见 [`HANDOFF.md`](HANDOFF.md)。
