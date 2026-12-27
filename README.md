# 基于 ZigBee 与 BLE 的室内环境感知与区域安防监测系统（CC2530 + ESP32-Nano + LD06）

## 工程目录结构

```text
.
├── firmware/
│   ├── cc2530/              # CC2530 ZigBee 终端节点 / 协调器 ZStack 固件与编译脚本
│   ├── cc2350/              # CC2530 接收板侧 LD06 (P11) 230400 接收 + USART1 (P0.4/P0.5) 透传固件
│   └── esp32_nano/          # ESP32-S3-Nano D11/D12 硬件 Serial1 230400 透传与 BLE NUS 网关固件
├── ld06/
│   ├── config.py            # LD06 波特率、47B 帧、CRC8、引脚映射与告警区集中配置常量
│   ├── parser/              # 独立 LD06 协议解析层、CRC8、告警区域引擎与 13 项无硬件单元测试
│   ├── visualizer/          # PC 非阻塞点云可视化（串口 / BLE 网关 / 文件回放 / 演示流）
│   └── HANDOFF.md           # 接线复核表、验证记录与 5 人小组集成交接文档
├── pc/                      # 既有 PC 上位机（ZigBee BLE NUS 遥测、命令控制与界面）
├── docs/                    # 系统架构图、接口协议 v1 与历史联调记录
└── main.c / USART.c / ...   # CC2530 底板外设基础实验工程
```

## 快速验证

```powershell
# 运行 LD06 独立解析层无硬件单元测试（13 项全通过）
py -3.14 -m pytest -v ld06\parser\tests\test_ld06_parser.py

# 启动 PC 点云可视化（支持 --port COMx / --ble / --replay / --demo）
py -3.14 ld06\visualizer\app.py --demo --inject-errors --zone-type circle --alarm-radius 1.0
```

## 协作开发规范

- `main` 分支保存当前稳定基线；
- 后续功能迭代与硬件联调修复均通过新建特性分支（如 `feat/...`、`fix/...`）提交 PR 后合并。
