"""LD06 CRC8 校验实现（严格遵循 LDROBOT 官方参考算法）。

多项式：0x4D (x^8 + x^6 + x^3 + x^2 + 1)
初值：0x00
输入/输出反转：无
异或输出：0x00
校验范围：帧前 46 字节，结果与第 47 字节（索引 46）比对。
"""

from __future__ import annotations

from ..config import CRC8_DATA_LEN, CRC8_INIT, CRC8_POLY


def _build_crc8_table(poly: int = CRC8_POLY) -> tuple[int, ...]:
    """由多项式预计算 256 项查表，加速高频解析。"""
    table: list[int] = []
    for byte in range(256):
        crc = byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ poly) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
        table.append(crc)
    return tuple(table)


CRC8_TABLE: tuple[int, ...] = _build_crc8_table(CRC8_POLY)


def crc8_ldrobot_bitwise(data: bytes | bytearray | memoryview, init: int = CRC8_INIT) -> int:
    """按位计算 LDROBOT CRC8（作为查表实现的黄金参考）。"""
    crc = init & 0xFF
    for value in data:
        crc ^= value
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ CRC8_POLY) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def crc8_ldrobot(data: bytes | bytearray | memoryview, init: int = CRC8_INIT) -> int:
    """查表法计算 LDROBOT CRC8（与按位法完全等价，适合 230400 波特率实时流）。"""
    crc = init & 0xFF
    table = CRC8_TABLE
    for value in data:
        crc = table[crc ^ value]
    return crc


def verify_frame_crc(frame: bytes | bytearray | memoryview) -> bool:
    """校验完整 47 字节 LD06 帧的 CRC8。"""
    if len(frame) < CRC8_DATA_LEN + 1:
        return False
    return crc8_ldrobot(frame[:CRC8_DATA_LEN]) == frame[CRC8_DATA_LEN]
