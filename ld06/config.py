"""LD06 激光雷达链路、帧格式与可视化告警集中配置常量。

硬件接线约束（严格按此接线，所有设备必须共地，3.3V TTL 电平，禁止 5V 直连）：
- LD06 DATA (TX)  --->  CC2530 (CC2350) P11 (P1_1)
- ESP32-Nano D11 (TX) --->  CC2530 (CC2350) P0.5 (USART1 Alt 1 RX)
- ESP32-Nano D12 (RX) <---  CC2530 (CC2350) P0.4 (USART1 Alt 1 TX)
- GND <---|---> GND <---|---> GND（共地，3.3V TTL）

说明：项目实际接收板芯片型号为 TI CC2530F256（头文件 ioCC2530.h），
提示词中“CC2350”对应本工程中的 CC2530 接收板。
"""

# ==================== 硬件接口与串口常量 ====================
LD06_BAUDRATE: int = 230400
ESP32_UART_BAUD: int = LD06_BAUDRATE
LOGIC_LEVEL_V: float = 3.3

# 引脚映射（仅作集中定义与文档/自检一致性核对）
LD06_TX_TO_CC2530_PIN: str = "P11"        # CC2530 P1_1
CC2530_RX_FROM_ESP32_PIN: str = "P0.5"    # CC2530 USART1 Alt 1 RX
CC2530_TX_TO_ESP32_PIN: str = "P0.4"      # CC2530 USART1 Alt 1 TX
ESP32_UART_TX_PIN: str = "D11"            # Arduino Nano ESP32 D11 (GPIO38) -> P0.5
ESP32_UART_RX_PIN: str = "D12"            # Arduino Nano ESP32 D12 (GPIO47) <- P0.4

# ==================== LD06 47 字节帧协议常量 ====================
FRAME_HEADER: int = 0x54
FRAME_LENGTH: int = 47
POINTS_PER_FRAME: int = 12

# VerLen：低 5 位为每帧测量点数（固定 12），高 3 位为包类型（LD06 常见 1 => 0x2C）
VERLEN_POINT_COUNT_MASK: int = 0x1F
VERLEN_PACKAGE_TYPE_SHIFT: int = 5

# 字段偏移量（字节）
OFFSET_HEADER: int = 0
OFFSET_VERLEN: int = 1
OFFSET_RADAR_SPEED: int = 2
OFFSET_START_ANGLE: int = 4
OFFSET_MEASUREMENTS: int = 6
OFFSET_END_ANGLE: int = 42
OFFSET_TIMESTAMP: int = 44
OFFSET_CRC8: int = 46

# 角度与时间戳定标
ANGLE_SCALE_DEG: float = 0.01
ANGLE_MAX_RAW: int = 36000
TIMESTAMP_WRAP_MS: int = 30000

# ==================== CRC8 校验常量（LDROBOT 官方参数） ====================
CRC8_POLY: int = 0x4D
CRC8_INIT: int = 0x00
CRC8_DATA_LEN: int = FRAME_LENGTH - 1  # 前 46 字节参与校验，第 47 字节为 CRC8

# ==================== 可视化与告警区域默认常量 ====================
DEFAULT_RANGE_RINGS_M: tuple[float, ...] = (1.0, 2.0, 3.0)
DEFAULT_MAX_RANGE_M: float = 3.5
MIN_VALID_DISTANCE_MM: int = 10
MAX_VALID_DISTANCE_MM: int = 12000
MIN_VALID_INTENSITY: int = 1

# 默认圆形安全告警区（半径 1.0 m，位于原点）
DEFAULT_ALARM_RADIUS_M: float = 1.0
DEFAULT_ALARM_ZONE_TYPE: str = "circle"  # "circle" | "sector" | "polygon"
DEFAULT_ALARM_SECTOR_ANGLES_DEG: tuple[float, float] = (-45.0, 45.0)
DEFAULT_ALARM_POLYGON_VERTICES_M: tuple[tuple[float, float], ...] = (
    (-0.8, 0.0),
    (0.8, 0.0),
    (0.8, 1.5),
    (-0.8, 1.5),
)
ALARM_COOLDOWN_MS: int = 0  # 默认每个触发帧均记录或可由 AlarmMonitor 设为去抖间隔

# 缓冲区与性能保护
MAX_PARSER_BUFFER_BYTES: int = 8192
MAX_VISUALIZER_POINTS: int = 1440
MAX_EVENT_HISTORY: int = 500
