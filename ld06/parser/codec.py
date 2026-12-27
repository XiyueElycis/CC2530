"""LD06 帧编码器、离线测试流生成器与损坏帧注入工具。

用于无硬件环境下的单元测试、串口回放联调与告警可视化验证。
"""

from __future__ import annotations

import math
import random
import struct
from typing import Iterable

from ..config import (
    ANGLE_MAX_RAW,
    FRAME_HEADER,
    POINTS_PER_FRAME,
    TIMESTAMP_WRAP_MS,
    VERLEN_PACKAGE_TYPE_SHIFT,
)
from .crc8 import crc8_ldrobot


def build_ld06_frame(
    *,
    radar_speed_deg_s: int,
    start_angle_deg: float,
    end_angle_deg: float,
    measurements: Iterable[tuple[int, int]],
    timestamp_ms: int,
    package_type: int = 1,
) -> bytes:
    """按严格 47 字节小端格式构造一帧合法 LD06 数据包（含 CRC8）。"""
    meas_list = list(measurements)
    if len(meas_list) != POINTS_PER_FRAME:
        raise ValueError(f"每帧必须包含 {POINTS_PER_FRAME} 组 (distance_mm, intensity)")

    start_raw = int(round(start_angle_deg * 100)) % ANGLE_MAX_RAW
    end_raw = int(round(end_angle_deg * 100)) % ANGLE_MAX_RAW
    ver_len = ((package_type & 0x07) << VERLEN_PACKAGE_TYPE_SHIFT) | (POINTS_PER_FRAME & 0x1F)

    payload = bytearray(struct.pack("<BBHH", FRAME_HEADER, ver_len, radar_speed_deg_s & 0xFFFF, start_raw))
    for distance_mm, intensity in meas_list:
        payload.extend(struct.pack("<HB", max(0, min(65535, int(distance_mm))), max(0, min(255, int(intensity)))))
    payload.extend(struct.pack("<HH", end_raw, int(timestamp_ms) % TIMESTAMP_WRAP_MS))
    payload.append(crc8_ldrobot(payload))
    assert len(payload) == 47
    return bytes(payload)


def generate_synthetic_frame(
    frame_seq: int,
    *,
    frames_per_scan: int = 30,
    scan_hz: float = 10.0,
    intruder_angle_deg: float | None = 45.0,
    intruder_distance_mm: int = 650,
    intruder_intensity: int = 235,
    room_x_mm: int = 2600,
    room_y_mm: int = 2000,
) -> bytes:
    """生成一帧逼真的室内扫描点云（含矩形墙面、静态立柱与可选移动入侵目标）。"""
    span_raw = ANGLE_MAX_RAW / frames_per_scan  # 例如 30 帧/圈 -> 每帧 12°
    start_raw = int(round((frame_seq % frames_per_scan) * span_raw)) % ANGLE_MAX_RAW
    end_raw = int(round(start_raw + span_raw - 20)) % ANGLE_MAX_RAW
    angle_diff = (end_raw - start_raw + ANGLE_MAX_RAW) % ANGLE_MAX_RAW

    radar_speed = int(round(scan_hz * 360.0))
    step_ms = 1000.0 / (scan_hz * frames_per_scan)
    timestamp_ms = int(round(frame_seq * step_ms)) % TIMESTAMP_WRAP_MS

    measurements: list[tuple[int, int]] = []
    for i in range(POINTS_PER_FRAME):
        angle_deg = ((start_raw + angle_diff * i / (POINTS_PER_FRAME - 1)) % ANGLE_MAX_RAW) / 100.0
        rad = math.radians(angle_deg)
        cos_a = math.cos(rad)
        sin_a = math.sin(rad)

        # 与室内四面墙求交
        candidates: list[float] = []
        if abs(cos_a) > 1e-3:
            t_x = room_x_mm / abs(cos_a)
            candidates.append(t_x)
        if abs(sin_a) > 1e-3:
            t_y = room_y_mm / abs(sin_a)
            candidates.append(t_y)
        dist_mm = int(round(min(candidates) if candidates else 2500))

        # 在约 120° 方向加一个静态立柱，增强点云辨识度
        if 116.0 <= angle_deg <= 124.0:
            dist_mm = 1550 + (i * 12)

        intensity = min(255, max(80, int(190 - dist_mm * 0.025 + 18 * math.sin(rad * 3))))

        # 若设置了入侵目标，在目标角度 ±7° 范围内注入近距高反射点
        if intruder_angle_deg is not None:
            delta_deg = abs(((angle_deg - intruder_angle_deg + 180.0) % 360.0) - 180.0)
            if delta_deg <= 7.0:
                profile = math.cos(math.radians(delta_deg * 12.0))
                dist_mm = int(round(intruder_distance_mm + 160 * (1.0 - max(0.0, profile))))
                intensity = intruder_intensity

        measurements.append((dist_mm, intensity))

    return build_ld06_frame(
        radar_speed_deg_s=radar_speed,
        start_angle_deg=start_raw / 100.0,
        end_angle_deg=end_raw / 100.0,
        measurements=measurements,
        timestamp_ms=timestamp_ms,
    )


def inject_stream_errors(
    raw_stream: bytes,
    *,
    prefix_noise: bytes = b"\x00\x54\x2c\x11\x22",
    corrupt_frame_indices: tuple[int, ...] = (15, 42),
    inject_false_header: bool = True,
    seed: int = 2026,
) -> bytes:
    """向合法 LD06 原始字节流注入起始偏移噪声、帧内比特翻转与伪帧头 0x54 0x2C。

    用于验证解析器丢弃坏帧并自动重同步的健壮性。
    """
    rng = random.Random(seed)
    out = bytearray(prefix_noise)
    frame_count = len(raw_stream) // 47
    corrupt_set = set(corrupt_frame_indices)

    for idx in range(frame_count):
        frame = bytearray(raw_stream[idx * 47 : (idx + 1) * 47])
        if idx in corrupt_set:
            # 破坏负载字节但不改帧头，确保必须靠 CRC8 拦截
            pos = rng.randint(6, 41)
            frame[pos] ^= 0xFF
        out.extend(frame)

        if inject_false_header and idx == 25:
            # 在两帧之间插入伪帧头 0x54 0x2C + 随机 10 字节
            out.extend(b"\x54\x2c\x01\x02\x03\x04\x54\x2c\xaa\xbb")

    return bytes(out)
