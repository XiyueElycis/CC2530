"""告警区域判定与事件记录模块（与点云层共享同一笛卡尔坐标系）。

支持三种可配置告警区：
1. CircleZone  : 圆形安全半径 (cx, cy, radius_m)
2. SectorZone  : 扇形区域 (cx, cy, radius_m, start_angle_deg, end_angle_deg)
3. PolygonZone : 任意凸/凹多边形顶点列表 [(x0, y0), ...]
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from collections import deque
from dataclasses import dataclass
from datetime import datetime
import math
from typing import Iterable

from ..config import (
    ALARM_COOLDOWN_MS,
    DEFAULT_ALARM_POLYGON_VERTICES_M,
    DEFAULT_ALARM_RADIUS_M,
    DEFAULT_ALARM_SECTOR_ANGLES_DEG,
    MAX_EVENT_HISTORY,
)
from .models import AlarmEvent, LD06Frame, LD06Point


def _point_in_polygon(x: float, y: float, vertices: tuple[tuple[float, float], ...]) -> bool:
    """射线法判定点 (x, y) 是否位于多边形内部或边界上。"""
    n = len(vertices)
    if n < 3:
        return False
    inside = False
    j = n - 1
    for i in range(n):
        xi, yi = vertices[i]
        xj, yj = vertices[j]
        # 边界/顶点容差检查
        if math.hypot(x - xi, y - yi) <= 1e-6:
            return True
        if ((yi > y) != (yj > y)) and (x < (xj - xi) * (y - yi) / ((yj - yi) or 1e-12) + xi):
            inside = not inside
        j = i
    return inside


class AlarmZone(ABC):
    """告警区域抽象基类（使用米为单位，与点云坐标 (x_m, y_m) 完全一致）。"""

    def __init__(self, name: str, zone_type: str) -> None:
        self.name = name

    @property
    @abstractmethod
    def zone_type(self) -> str:
        """区域类型标识：'circle' | 'sector' | 'polygon'。"""

    @abstractmethod
    def contains(self, x_m: float, y_m: float) -> bool:
        """判断点 (x_m, y_m) 是否落入告警区域。"""

    @abstractmethod
    def describe(self) -> str:
        """返回人类可读的参数描述。"""


class CircleZone(AlarmZone):
    """圆形安全半径告警区。"""

    def __init__(
        self,
        name: str = "核心安全区",
        center_x_m: float = 0.0,
        center_y_m: float = 0.0,
        radius_m: float = DEFAULT_ALARM_RADIUS_M,
    ) -> None:
        super().__init__(name=name, zone_type="circle")
        if radius_m <= 0:
            raise ValueError("圆形告警区半径必须大于 0")
        self.center_x_m = float(center_x_m)
        self.center_y_m = float(center_y_m)
        self.radius_m = float(radius_m)

    @property
    def zone_type(self) -> str:
        return "circle"

    def contains(self, x_m: float, y_m: float) -> bool:
        dx = x_m - self.center_x_m
        dy = y_m - self.center_y_m
        return (dx * dx + dy * dy) <= (self.radius_m * self.radius_m)

    def describe(self) -> str:
        return f"圆形(center=({self.center_x_m:.2f}, {self.center_y_m:.2f})m, r={self.radius_m:.2f}m)"


class SectorZone(AlarmZone):
    """扇形告警区（支持跨 0° 顺时针或逆时针角区间）。"""

    def __init__(
        self,
        name: str = "扇形警戒区",
        center_x_m: float = 0.0,
        center_y_m: float = 0.0,
        radius_m: float = 1.8,
        start_angle_deg: float = DEFAULT_ALARM_SECTOR_ANGLES_DEG[0],
        end_angle_deg: float = DEFAULT_ALARM_SECTOR_ANGLES_DEG[1],
    ) -> None:
        super().__init__(name=name, zone_type="sector")
        if radius_m <= 0:
            raise ValueError("扇形告警区半径必须大于 0")
        self.center_x_m = float(center_x_m)
        self.center_y_m = float(center_y_m)
        self.radius_m = float(radius_m)
        self.start_angle_deg = float(start_angle_deg) % 360.0
        # 保留角度跨度方向：若 end < start 则按 360° 回绕计算跨度
        span = (end_angle_deg - start_angle_deg) % 360.0
        self.span_deg = 360.0 if span == 0.0 and end_angle_deg != start_angle_deg else span

    @property
    def zone_type(self) -> str:
        return "sector"

    def contains(self, x_m: float, y_m: float) -> bool:
        dx = x_m - self.center_x_m
        dy = y_m - self.center_y_m
        dist = math.hypot(dx, dy)
        if dist > self.radius_m:
            return False
        if dist <= 1e-9:
            return True
        angle_deg = math.degrees(math.atan2(dy, dx)) % 360.0
        delta = (angle_deg - self.start_angle_deg) % 360.0
        return delta <= self.span_deg

    def describe(self) -> str:
        return (
            f"扇形(center=({self.center_x_m:.2f}, {self.center_y_m:.2f})m, "
            f"r={self.radius_m:.2f}m, {self.start_angle_deg:.0f}°+{self.span_deg:.0f}°)"
        )


class PolygonZone(AlarmZone):
    """多边形告警区（顶点单位：米）。"""

    def __init__(
        self,
        name: str = "多边形防区",
        vertices_m: Iterable[tuple[float, float]] = DEFAULT_ALARM_POLYGON_VERTICES_M,
    ) -> None:
        super().__init__(name=name, zone_type="polygon")
        verts = tuple((float(x), float(y)) for x, y in vertices_m)
        if len(verts) < 3:
            raise ValueError("多边形告警区至少需要 3 个顶点")
        self.vertices_m = verts

    @property
    def zone_type(self) -> str:
        return "polygon"

    def contains(self, x_m: float, y_m: float) -> bool:
        return _point_in_polygon(x_m, y_m, self.vertices_m)

    def describe(self) -> str:
        return f"多边形({len(self.vertices_m)} 顶点)"


@dataclass(slots=True)
class AlarmEvaluation:
    """单帧告警判定结果（供可视化层直接高亮使用）。"""

    triggered: bool
    intruding_points: tuple[LD06Point, ...]
    event: AlarmEvent | None


class AlarmMonitor:
    """跟踪告警区状态、筛选入侵点并生成带时间戳的告警事件记录。"""

    def __init__(
        self,
        zone: AlarmZone | None = None,
        *,
        cooldown_ms: int = ALARM_COOLDOWN_MS,
        max_history: int = MAX_EVENT_HISTORY,
    ) -> None:
        self.zone: AlarmZone = zone if zone is not None else CircleZone()
        self.cooldown_ms: int = max(0, int(cooldown_ms))
        self.is_alarm_active: bool = False
        self.last_intruding_points: tuple[LD06Point, ...] = ()
        self.events: deque[AlarmEvent] = deque(maxlen=max(10, max_history))
        self.total_triggers: int = 0

    def set_zone(self, zone: AlarmZone) -> None:
        self.zone = zone
        self.is_alarm_active = False
        self.last_intruding_points = ()

    def clear_history(self) -> None:
        self.events.clear()
        self.total_triggers = 0
        self.is_alarm_active = False
        self.last_intruding_points = ()

    def evaluate_frame(self, frame: LD06Frame) -> AlarmEvaluation:
        """用当前告警区检测一帧中的所有有效点。"""
        intruding: list[LD06Point] = []
        for pt in frame.points:
            if pt.is_valid and self.zone.contains(pt.x_m, pt.y_m):
                intruding.append(pt)

        triggered = len(intruding) > 0
        self.is_alarm_active = triggered
        self.last_intruding_points = tuple(intruding)

        if not triggered:
            return AlarmEvaluation(triggered=False, intruding_points=(), event=None)

        now_dt = datetime.now()
        host_mono = now_dt.timestamp()

        # 若配置了去抖时间且上次触发仍在冷却期内，保持告警高亮但不重复刷爆事件表
        if self.cooldown_ms > 0 and self.events:
            prev_event = self.events[-1]
            if (host_mono - prev_event.host_monotonic_s) * 1000.0 < self.cooldown_ms:
                return AlarmEvaluation(triggered=True, intruding_points=self.last_intruding_points, event=None)

        nearest = min(intruding, key=lambda p: p.distance_mm)
        event = AlarmEvent(
            timestamp_iso=now_dt.strftime("%Y-%m-%d %H:%M:%S.%f")[:-3],
            timestamp_ms=frame.timestamp_ms,
            host_monotonic_s=host_mono,
            scan_index=frame.scan_index,
            frame_index=frame.frame_index,
            zone_name=self.zone.name,
            zone_type=self.zone.zone_type,
            intruding_count=len(intruding),
            min_distance_m=nearest.distance_mm / 1000.0,
            trigger_angle_deg=nearest.angle_deg,
            trigger_x_m=nearest.x_m,
            trigger_y_m=nearest.y_m,
            active_points=self.last_intruding_points,
        )
        self.events.append(event)
        self.total_triggers += 1
        return AlarmEvaluation(triggered=True, intruding_points=self.last_intruding_points, event=event)

    def get_recent_events(self, limit: int = 100) -> list[AlarmEvent]:
        """返回最近 N 条告警事件（按时间倒序，最新在前）。"""
        if limit <= 0:
            return []
        items = list(self.events)
        return list(reversed(items[-limit:]))
