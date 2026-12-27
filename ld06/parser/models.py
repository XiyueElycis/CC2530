"""LD06 结构化数据模型：测量点、数据帧、统计指标与告警事件。"""

from __future__ import annotations

from dataclasses import dataclass, field
import math


@dataclass(frozen=True, slots=True)
class LD06Point:
    """单个激光雷达测量点（解耦后的标准化输出）。"""

    angle_deg: float
    distance_mm: int
    intensity: int
    timestamp_ms: int
    scan_index: int
    frame_index: int
    point_index: int
    x_m: float
    y_m: float
    is_valid: bool


@dataclass(frozen=True, slots=True)
class LD06Frame:
    """单帧 47 字节 LD06 解析结果（固定 12 个测量点）。"""

    header: int
    ver_len: int
    package_type: int
    point_count: int
    radar_speed_deg_s: int
    start_angle_deg: float
    end_angle_deg: float
    timestamp_ms: int
    scan_index: int
    frame_index: int
    wrapped_360: bool
    points: tuple[LD06Point, ...]
    raw_bytes: bytes = field(repr=False)


@dataclass(slots=True)
class ParserStats:
    """解析器运行统计，用于联调评估 CC2530 -> ESP32-Nano 链路质量。"""

    total_bytes: int = 0
    valid_frames: int = 0
    valid_points: int = 0
    crc_failures: int = 0
    verlen_rejects: int = 0
    angle_rejects: int = 0
    discarded_bytes: int = 0
    resync_count: int = 0
    scan_count: int = 0
    current_scan_hz: float = 0.0
    last_speed_deg_s: int = 0
    last_timestamp_ms: int = 0

    @property
    def crc_failure_rate(self) -> float:
        """CRC 失败率 = crc_failures / (valid_frames + crc_failures)。"""
        total_candidates = self.valid_frames + self.crc_failures
        if total_candidates <= 0:
            return 0.0
        return self.crc_failures / total_candidates

    def as_dict(self) -> dict[str, int | float]:
        return {
            "total_bytes": self.total_bytes,
            "valid_frames": self.valid_frames,
            "valid_points": self.valid_points,
            "crc_failures": self.crc_failures,
            "verlen_rejects": self.verlen_rejects,
            "angle_rejects": self.angle_rejects,
            "discarded_bytes": self.discarded_bytes,
            "resync_count": self.resync_count,
            "scan_count": self.scan_count,
            "current_scan_hz": round(self.current_scan_hz, 3),
            "crc_failure_rate": round(self.crc_failure_rate, 6),
            "last_speed_deg_s": self.last_speed_deg_s,
            "last_timestamp_ms": self.last_timestamp_ms,
        }


@dataclass(frozen=True, slots=True)
class AlarmEvent:
    """点云侵入告警区的事件记录。"""

    timestamp_iso: str
    timestamp_ms: int
    host_monotonic_s: float
    scan_index: int
    frame_index: int
    zone_name: str
    zone_type: str
    intruding_count: int
    min_distance_m: float
    trigger_angle_deg: float
    trigger_x_m: float
    trigger_y_m: float
    active_points: tuple[LD06Point, ...] = field(repr=False)

    def summary(self) -> str:
        return (
            f"[{self.timestamp_iso}] 告警区域={self.zone_name}({self.zone_type}) "
            f"入侵点数={self.intruding_count} 最近距离={self.min_distance_m:.3f}m "
            f"触发角={self.trigger_angle_deg:.2f}° 坐标=({self.trigger_x_m:.2f}, {self.trigger_y_m:.2f})m "
            f"scan=#{self.scan_index}"
        )


def polar_to_cartesian_m(angle_deg: float, distance_mm: int) -> tuple[float, float]:
    """将极坐标 (角度 deg, 距离 mm) 转换为笛卡尔坐标 (x_m, y_m)。

    严格满足：
        x = distance * cos(angle)
        y = distance * sin(angle)
    """
    distance_m = distance_mm / 1000.0
    rad = math.radians(angle_deg)
    return distance_m * math.cos(rad), distance_m * math.sin(rad)
