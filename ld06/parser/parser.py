"""独立 LD06 字节流解析器（与串口和 UI 完全解耦）。

关键解析规则：
1. 固定 47 字节小端帧结构：
   - 偏移 0 (1B): Header = 0x54
   - 偏移 1 (1B): VerLen，低 5 位为点数 12，高 3 位为包类型
   - 偏移 2 (2B): Radar Speed (uint16, deg/s)
   - 偏移 4 (2B): Start Angle (uint16, 0.01°)
   - 偏移 6 (36B): 12 组 × (distance_mm uint16 LE + intensity uint8)
   - 偏移 42 (2B): End Angle (uint16, 0.01°)
   - 偏移 44 (2B): Timestamp (uint16, ms, 30000 回绕)
   - 偏移 46 (1B): CRC8 (poly=0x4D, init=0x00)
2. 帧同步策略：搜索 0x54 + 合法 VerLen（低 5 位 == 12），凑足 47 字节先校验 CRC8，
   通过才视为有效帧；失败则丢弃 1 字节并继续向后滑动重新同步。
3. 逐点线性插值：
   angle_i = (start_angle + diff * i / 11) % 36000，i = 0..11，
   其中若 end_angle < start_angle（跨越 360°->0°），diff = (end_angle - start_angle) + 36000，
   否则 diff = end_angle - start_angle。
"""

from __future__ import annotations

from collections import deque
import struct
from typing import Iterable, Iterator

from ..config import (
    ANGLE_MAX_RAW,
    ANGLE_SCALE_DEG,
    FRAME_HEADER,
    FRAME_LENGTH,
    MAX_PARSER_BUFFER_BYTES,
    MAX_VALID_DISTANCE_MM,
    MIN_VALID_DISTANCE_MM,
    MIN_VALID_INTENSITY,
    OFFSET_END_ANGLE,
    OFFSET_HEADER,
    OFFSET_MEASUREMENTS,
    OFFSET_RADAR_SPEED,
    OFFSET_START_ANGLE,
    OFFSET_TIMESTAMP,
    OFFSET_VERLEN,
    POINTS_PER_FRAME,
    TIMESTAMP_WRAP_MS,
    VERLEN_PACKAGE_TYPE_SHIFT,
    VERLEN_POINT_COUNT_MASK,
)
from .crc8 import crc8_ldrobot
from .models import LD06Frame, LD06Point, ParserStats, polar_to_cartesian_m

_HEADER_STRUCT = struct.Struct("<BBHH")
_MEASUREMENTS_STRUCT = struct.Struct("<" + "HB" * POINTS_PER_FRAME)
_TAIL_STRUCT = struct.Struct("<HH")


def parse_single_frame(
    frame_bytes: bytes | bytearray | memoryview,
    *,
    scan_index: int = 0,
    frame_index: int = 0,
) -> LD06Frame:
    """校验并解析单帧 47 字节 LD06 原始数据。"""
    if len(frame_bytes) != FRAME_LENGTH:
        raise ValueError(f"LD06 帧长度必须为 {FRAME_LENGTH} 字节，实际为 {len(frame_bytes)}")

    header = frame_bytes[OFFSET_HEADER]
    if header != FRAME_HEADER:
        raise ValueError(f"LD06 帧头错误: 0x{header:02X} != 0x{FRAME_HEADER:02X}")

    ver_len = frame_bytes[OFFSET_VERLEN]
    point_count = ver_len & VERLEN_POINT_COUNT_MASK
    package_type = (ver_len >> VERLEN_PACKAGE_TYPE_SHIFT) & 0x07
    if point_count != POINTS_PER_FRAME:
        raise ValueError(f"LD06 VerLen 点数错误: {point_count} != {POINTS_PER_FRAME}")

    expected_crc = crc8_ldrobot(frame_bytes[: FRAME_LENGTH - 1])
    actual_crc = frame_bytes[FRAME_LENGTH - 1]
    if expected_crc != actual_crc:
        raise ValueError(f"LD06 CRC8 校验失败: expected=0x{expected_crc:02X}, actual=0x{actual_crc:02X}")

    _, _, radar_speed, start_raw = _HEADER_STRUCT.unpack_from(frame_bytes, OFFSET_HEADER)
    end_raw, timestamp_ms = _TAIL_STRUCT.unpack_from(frame_bytes, OFFSET_END_ANGLE)

    if start_raw > ANGLE_MAX_RAW or end_raw > ANGLE_MAX_RAW:
        raise ValueError(f"LD06 角度越界: start={start_raw}, end={end_raw}")

    wrapped_360 = end_raw < start_raw
    angle_diff_raw = (end_raw - start_raw + ANGLE_MAX_RAW) if wrapped_360 else (end_raw - start_raw)
    denom = POINTS_PER_FRAME - 1  # 11

    measurements = _MEASUREMENTS_STRUCT.unpack_from(frame_bytes, OFFSET_MEASUREMENTS)
    points: list[LD06Point] = []
    for idx in range(POINTS_PER_FRAME):
        angle_raw = (start_raw + (angle_diff_raw * idx) / denom) % ANGLE_MAX_RAW
        angle_deg = angle_raw * ANGLE_SCALE_DEG
        distance_mm = measurements[idx * 2]
        intensity = measurements[idx * 2 + 1]
        is_valid = (
            MIN_VALID_DISTANCE_MM <= distance_mm <= MAX_VALID_DISTANCE_MM
            and intensity >= MIN_VALID_INTENSITY
        )
        x_m, y_m = polar_to_cartesian_m(angle_deg, distance_mm) if is_valid else (0.0, 0.0)
        points.append(
            LD06Point(
                angle_deg=angle_deg,
                distance_mm=distance_mm,
                intensity=intensity,
                timestamp_ms=timestamp_ms,
                scan_index=scan_index,
                frame_index=frame_index,
                point_index=idx,
                x_m=x_m,
                y_m=y_m,
                is_valid=is_valid,
            )
        )

    return LD06Frame(
        header=header,
        ver_len=ver_len,
        package_type=package_type,
        point_count=point_count,
        radar_speed_deg_s=radar_speed,
        start_angle_deg=start_raw * ANGLE_SCALE_DEG,
        end_angle_deg=end_raw * ANGLE_SCALE_DEG,
        timestamp_ms=timestamp_ms,
        scan_index=scan_index,
        frame_index=frame_index,
        wrapped_360=wrapped_360,
        points=tuple(points),
        raw_bytes=bytes(frame_bytes),
    )


class LD06Parser:
    """流式 LD06 字节解析器，支持任意分片输入、伪帧头过滤与自动重同步。"""

    def __init__(
        self,
        *,
        max_buffer_bytes: int = MAX_PARSER_BUFFER_BYTES,
        scan_rate_window: int = 8,
    ) -> None:
        self._buffer = bytearray()
        self._max_buffer_bytes = max(FRAME_LENGTH * 4, max_buffer_bytes)
        self._ever_locked: bool = False
        self._resyncing: bool = False
        self._last_start_angle_deg: float | None = None
        self._last_end_angle_deg: float | None = None
        self._last_scan_ts_ms: int | None = None
        self._scan_intervals_ms: deque[int] = deque(maxlen=max(2, scan_rate_window))
        self.stats = ParserStats()

    def reset(self) -> None:
        """清空内部缓冲区与统计计数。"""
        self._buffer.clear()
        self._ever_locked = False
        self._resyncing = False
        self._last_start_angle_deg = None
        self._last_end_angle_deg = None
        self._last_scan_ts_ms = None
        self._scan_intervals_ms.clear()
        self.stats = ParserStats()

    def _unwrap_timestamp_delta_ms(self, prev_ms: int, curr_ms: int) -> int:
        delta = curr_ms - prev_ms
        if delta < 0:
            delta += TIMESTAMP_WRAP_MS
        return delta

    def _update_scan_tracking(self, start_angle_deg: float, end_angle_deg: float, wrapped_360: bool, timestamp_ms: int) -> bool:
        """判定是否跨过 360° 进入新一轮扫描，并更新实时扫描频率。"""
        new_scan = False
        if self._last_start_angle_deg is None:
            new_scan = True
        elif wrapped_360 and start_angle_deg > 300.0:
            new_scan = True
        elif start_angle_deg < self._last_start_angle_deg:
            new_scan = True

        self._last_start_angle_deg = start_angle_deg
        self._last_end_angle_deg = end_angle_deg

        if new_scan:
            self.stats.scan_count += 1
            if self._last_scan_ts_ms is not None:
                dt_ms = self._unwrap_timestamp_delta_ms(self._last_scan_ts_ms, timestamp_ms)
                if 10 <= dt_ms <= 2000:
                    self._scan_intervals_ms.append(dt_ms)
                    avg_ms = sum(self._scan_intervals_ms) / len(self._scan_intervals_ms)
                    self.stats.current_scan_hz = 1000.0 / avg_ms
            self._last_scan_ts_ms = timestamp_ms

        return new_scan

    def feed(self, data: bytes | bytearray | memoryview | Iterable[int]) -> list[LD06Frame]:
        """输入任意长度的新到达字节块，返回其中解析出的全部有效帧。"""
        if not isinstance(data, (bytes, bytearray, memoryview)):
            chunk = bytes(data)
        else:
            chunk = bytes(data)

        if not chunk:
            return []

        self.stats.total_bytes += len(chunk)
        self._buffer.extend(chunk)

        frames: list[LD06Frame] = []
        buf = self._buffer

        while len(buf) >= 2:
            header_pos = buf.find(FRAME_HEADER)
            if header_pos < 0:
                # 整个缓冲区内没有 0x54，全部丢弃
                self.stats.discarded_bytes += len(buf)
                buf.clear()
                if self._ever_locked:
                    self._resyncing = True
                break

            if header_pos > 0:
                del buf[:header_pos]
                self.stats.discarded_bytes += header_pos
                if self._ever_locked:
                    self._resyncing = True

            # 此时 buf[0] == 0x54，检查 VerLen 合法性（低 5 位必须为 12）
            ver_len = buf[1]
            if (ver_len & VERLEN_POINT_COUNT_MASK) != POINTS_PER_FRAME:
                self.stats.verlen_rejects += 1
                del buf[:1]
                self.stats.discarded_bytes += 1
                if self._ever_locked:
                    self._resyncing = True
                continue

            # 长度不足 47 字节，保留当前候选头等待后续字节
            if len(buf) < FRAME_LENGTH:
                break

            # 先做 CRC8 校验，再解析负载
            expected_crc = crc8_ldrobot(buf[: FRAME_LENGTH - 1])
            actual_crc = buf[FRAME_LENGTH - 1]
            if expected_crc != actual_crc:
                self.stats.crc_failures += 1
                # 丢弃当前候选帧首字节（0x54），向后滑动 1 字节继续同步
                del buf[:1]
                self.stats.discarded_bytes += 1
                self._resyncing = True
                continue

            start_raw = buf[OFFSET_START_ANGLE] | (buf[OFFSET_START_ANGLE + 1] << 8)
            end_raw = buf[OFFSET_END_ANGLE] | (buf[OFFSET_END_ANGLE + 1] << 8)
            if start_raw > ANGLE_MAX_RAW or end_raw > ANGLE_MAX_RAW:
                self.stats.angle_rejects += 1
                del buf[:1]
                self.stats.discarded_bytes += 1
                self._resyncing = True
                continue

            raw_frame = bytes(buf[:FRAME_LENGTH])
            del buf[:FRAME_LENGTH]

            if (not self._ever_locked) or self._resyncing:
                self.stats.resync_count += 1
                self._ever_locked = True
                self._resyncing = False

            next_frame_index = self.stats.valid_frames + 1
            radar_speed = raw_frame[OFFSET_RADAR_SPEED] | (raw_frame[OFFSET_RADAR_SPEED + 1] << 8)
            timestamp_ms = raw_frame[OFFSET_TIMESTAMP] | (raw_frame[OFFSET_TIMESTAMP + 1] << 8)
            wrapped_360 = end_raw < start_raw

            is_new_scan = self._update_scan_tracking(
                start_angle_deg=start_raw * ANGLE_SCALE_DEG,
                end_angle_deg=end_raw * ANGLE_SCALE_DEG,
                wrapped_360=wrapped_360,
                timestamp_ms=timestamp_ms,
            )
            scan_index = self.stats.scan_count if is_new_scan else max(1, self.stats.scan_count)

            frame = parse_single_frame(
                raw_frame,
                scan_index=scan_index,
                frame_index=next_frame_index,
            )

            self.stats.valid_frames += 1
            self.stats.valid_points += len(frame.points)
            self.stats.last_speed_deg_s = frame.radar_speed_deg_s
            self.stats.last_timestamp_ms = frame.timestamp_ms
            frames.append(frame)

        # 若只剩 1 个尾部字节且不是 0x54，提前丢弃避免误留噪声
        if len(buf) == 1 and buf[0] != FRAME_HEADER:
            buf.clear()
            self.stats.discarded_bytes += 1
            if self._ever_locked:
                self._resyncing = True

        # 解析完所有完整帧后，若残留不可解析的纯噪声超出上限，则截断防止内存增长
        if len(buf) > self._max_buffer_bytes:
            drop = len(buf) - self._max_buffer_bytes
            del buf[:drop]
            self.stats.discarded_bytes += drop
            self._resyncing = True

        return frames

    def iter_feed(self, chunks: Iterable[bytes | bytearray | memoryview]) -> Iterator[LD06Frame]:
        """流式迭代输入多个字节块并逐帧产出。"""
        for chunk in chunks:
            yield from self.feed(chunk)

    def get_stats(self) -> ParserStats:
        """返回当前统计对象副本。"""
        return ParserStats(
            total_bytes=self.stats.total_bytes,
            valid_frames=self.stats.valid_frames,
            valid_points=self.stats.valid_points,
            crc_failures=self.stats.crc_failures,
            verlen_rejects=self.stats.verlen_rejects,
            angle_rejects=self.stats.angle_rejects,
            discarded_bytes=self.stats.discarded_bytes,
            resync_count=self.stats.resync_count,
            scan_count=self.stats.scan_count,
            current_scan_hz=self.stats.current_scan_hz,
            last_speed_deg_s=self.stats.last_speed_deg_s,
            last_timestamp_ms=self.stats.last_timestamp_ms,
        )
