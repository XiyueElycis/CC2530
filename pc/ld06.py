"""LD06 串口流解析、原始回放与模拟帧。"""
from dataclasses import dataclass
import math
import struct

BAUD = 230400
SIZE = 47
HEADER = b"\x54\x2c"
POINTS = 12


def crc8(data):
    crc = 0
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = ((crc << 1) ^ (0x4D if crc & 0x80 else 0)) & 0xFF
    return crc


@dataclass(frozen=True)
class Point:
    angle_deg: float
    distance_mm: int
    intensity: int


@dataclass(frozen=True)
class Frame:
    speed_deg_s: int
    timestamp_ms: int
    points: tuple[Point, ...]


def parse(frame):
    if len(frame) != SIZE or not frame.startswith(HEADER):
        raise ValueError("LD06 帧头或长度错误")
    if crc8(frame[:-1]) != frame[-1]:
        raise ValueError("LD06 CRC 错误")
    speed, start = struct.unpack_from("<HH", frame, 2)
    end, timestamp = struct.unpack_from("<HH", frame, 42)
    if start > 36000 or end > 36000:
        raise ValueError("LD06 角度越界")
    step = ((end - start) % 36000) / (POINTS - 1)
    points = tuple(
        Point(((start + index * step) % 36000) / 100, distance, strength)
        for index, (distance, strength) in enumerate(struct.iter_unpack("<HB", frame[6:42]))
    )
    return Frame(speed, timestamp, points)


class Stream:
    def __init__(self):
        self.pending = bytearray()
        self.frames = 0
        self.invalid = 0
        self.discarded = 0

    def feed(self, data):
        self.pending.extend(data)
        cursor = 0
        while True:
            start = self.pending.find(HEADER, cursor)
            if start < 0:
                keep = int(bool(self.pending[cursor:]) and self.pending[-1] == HEADER[0])
                end = len(self.pending) - keep
                self.discarded += end - cursor
                cursor = end
                break
            self.discarded += start - cursor
            cursor = start
            if len(self.pending) - start < SIZE:
                break
            try:
                frame = parse(self.pending[start:start + SIZE])
            except ValueError:
                self.invalid += 1
                self.discarded += 1
                cursor += 1
                continue
            cursor += SIZE
            self.frames += 1
            yield frame
        del self.pending[:cursor]


def synthetic_packet(index):
    start = (index * 1200) % 36000
    end = (start + 1100) % 36000
    packet = bytearray(HEADER + struct.pack("<HH", 3600, start))
    for step in range(POINTS):
        angle = math.radians(start / 100 + step)
        distance = round(min(3200 / max(abs(math.cos(angle)), 0.01),
                             2200 / max(abs(math.sin(angle)), 0.01)))
        if 34 < (start / 100 + step) % 360 < 51:
            distance = 1150 + step * 8
        packet.extend(struct.pack("<HB", distance, 170))
    packet.extend(struct.pack("<HH", end, (index * 4) % 30000))
    packet.append(crc8(packet))
    return bytes(packet)
