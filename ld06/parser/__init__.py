"""LD06 独立解析模块公共导出接口。"""

from .alarm import (
    AlarmEvaluation,
    AlarmMonitor,
    AlarmZone,
    CircleZone,
    PolygonZone,
    SectorZone,
)
from .codec import build_ld06_frame, generate_synthetic_frame, inject_stream_errors
from .crc8 import CRC8_TABLE, crc8_ldrobot, crc8_ldrobot_bitwise, verify_frame_crc
from .models import (
    AlarmEvent,
    LD06Frame,
    LD06Point,
    ParserStats,
    polar_to_cartesian_m,
)
from .parser import LD06Parser, parse_single_frame

__all__ = [
    "AlarmEvaluation",
    "AlarmEvent",
    "AlarmMonitor",
    "AlarmZone",
    "CRC8_TABLE",
    "CircleZone",
    "LD06Frame",
    "LD06Parser",
    "LD06Point",
    "ParserStats",
    "PolygonZone",
    "SectorZone",
    "build_ld06_frame",
    "crc8_ldrobot",
    "crc8_ldrobot_bitwise",
    "generate_synthetic_frame",
    "inject_stream_errors",
    "parse_single_frame",
    "polar_to_cartesian_m",
    "verify_frame_crc",
]
