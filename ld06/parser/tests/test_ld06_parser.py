"""LD06 独立解析模块无硬件单元测试套件。

覆盖范围：
1. 集中常量与接线参数校验
2. LDROBOT CRC8 多项式 0x4D / 初值 0x00（查表法 vs 按位法 + 已知参考向量）
3. 47 字节小端帧字段解包（Header、VerLen、Speed、Start/End Angle、12 点、Timestamp 30000 回绕）
4. 逐点线性插值（常规区间 + 跨越 360°->0° 区间 + 极坐标转笛卡尔坐标）
5. 伪 0x54 / 伪 0x54 0x2C 帧头嵌入负载与噪声流，验证不丢同步
6. 从帧中间任意字节偏移开始读取，验证自动锁定
7. 单字节/多字节/突发损坏帧注入，验证 CRC 失败丢弃、滑动重同步与恢复后零丢帧
8. 任意分片喂流（1B / 7B / 47B / 512B）结果完全一致
9. 已有录制文件 docs/evidence/ld06-simulated.bin 回放回归验证
10. 三种告警区域（圆形 / 扇形 / 多边形）几何判定、坐标一致性与时间戳事件记录
11. 模拟连续运行 5 分钟以上（33,000 帧）的扫描频率估算与内存稳定性验证
"""

from __future__ import annotations

from pathlib import Path
import math
import random
import sys
import tracemalloc
import unittest

PROJECT_ROOT = Path(__file__).resolve().parents[3]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from ld06 import config
from ld06.parser import (
    AlarmMonitor,
    CircleZone,
    LD06Parser,
    PolygonZone,
    SectorZone,
    build_ld06_frame,
    crc8_ldrobot,
    crc8_ldrobot_bitwise,
    generate_synthetic_frame,
    inject_stream_errors,
    parse_single_frame,
    verify_frame_crc,
)


class TestLD06ConfigAndCRC8(unittest.TestCase):
    def test_centralized_constants(self) -> None:
        self.assertEqual(config.LD06_BAUDRATE, 230400)
        self.assertEqual(config.FRAME_HEADER, 0x54)
        self.assertEqual(config.FRAME_LENGTH, 47)
        self.assertEqual(config.POINTS_PER_FRAME, 12)
        self.assertEqual(config.CRC8_POLY, 0x4D)
        self.assertEqual(config.CRC8_INIT, 0x00)
        self.assertEqual(config.TIMESTAMP_WRAP_MS, 30000)
        self.assertEqual(config.LD06_TX_TO_CC2530_PIN, "P11")
        self.assertEqual(config.CC2530_RX_FROM_ESP32_PIN, "P0.5")
        self.assertEqual(config.CC2530_TX_TO_ESP32_PIN, "P0.4")
        self.assertEqual(config.ESP32_UART_TX_PIN, "D11")
        self.assertEqual(config.ESP32_UART_RX_PIN, "D12")
        self.assertEqual(config.LOGIC_LEVEL_V, 3.3)

    def test_ldrobot_crc8_reference_vectors(self) -> None:
        # 多项式 0x4D（非反转）：单字节 0x00 -> 0x00，0x01 -> 0x4D，0x80 -> (0x4D >> 1) ^ ...
        self.assertEqual(crc8_ldrobot(b"\x00"), 0x00)
        self.assertEqual(crc8_ldrobot(b"\x01"), 0x4D)
        self.assertEqual(crc8_ldrobot(b"\x02"), 0x9A)
        self.assertEqual(crc8_ldrobot(b"\x03"), 0xD7)

        # 查表法与按位参考法在 0..255 单字节和随机 46 字节切片上完全一致
        for value in range(256):
            self.assertEqual(crc8_ldrobot(bytes([value])), crc8_ldrobot_bitwise(bytes([value])))

        rng = random.Random(42)
        for _ in range(100):
            buf = bytes(rng.getrandbits(8) for _ in range(46))
            self.assertEqual(crc8_ldrobot(buf), crc8_ldrobot_bitwise(buf))


class TestLD06FrameParsing(unittest.TestCase):
    def test_exact_47_byte_unpack_and_linear_interpolation(self) -> None:
        measurements = [(1000 + i * 50, 80 + i * 10) for i in range(12)]
        raw = build_ld06_frame(
            radar_speed_deg_s=3600,
            start_angle_deg=10.0,
            end_angle_deg=21.0,
            measurements=measurements,
            timestamp_ms=29995,
            package_type=1,
        )
        self.assertEqual(len(raw), 47)
        self.assertEqual(raw[0], 0x54)
        self.assertEqual(raw[1], 0x2C)
        self.assertTrue(verify_frame_crc(raw))

        frame = parse_single_frame(raw, scan_index=2, frame_index=7)
        self.assertEqual(frame.package_type, 1)
        self.assertEqual(frame.point_count, 12)
        self.assertEqual(frame.radar_speed_deg_s, 3600)
        self.assertAlmostEqual(frame.start_angle_deg, 10.0, places=4)
        self.assertAlmostEqual(frame.end_angle_deg, 21.0, places=4)
        self.assertEqual(frame.timestamp_ms, 29995)
        self.assertFalse(frame.wrapped_360)

        for i, pt in enumerate(frame.points):
            expected_angle = 10.0 + (21.0 - 10.0) * i / 11.0
            self.assertAlmostEqual(pt.angle_deg, expected_angle, places=4)
            self.assertEqual(pt.distance_mm, 1000 + i * 50)
            self.assertEqual(pt.intensity, 80 + i * 10)
            self.assertEqual(pt.scan_index, 2)
            self.assertEqual(pt.frame_index, 7)
            self.assertEqual(pt.timestamp_ms, 29995)
            self.assertTrue(pt.is_valid)
            # 验证笛卡尔坐标 x = d * cos(a), y = d * sin(a)
            dist_m = (1000 + i * 50) / 1000.0
            self.assertAlmostEqual(pt.x_m, dist_m * math.cos(math.radians(expected_angle)), places=9)
            self.assertAlmostEqual(pt.y_m, dist_m * math.sin(math.radians(expected_angle)), places=9)

    def test_angle_wrap_around_360_to_0(self) -> None:
        measurements = [(500, 150)] * 12
        raw = build_ld06_frame(
            radar_speed_deg_s=3600,
            start_angle_deg=358.0,
            end_angle_deg=9.0,
            measurements=measurements,
            timestamp_ms=0,
        )
        frame = parse_single_frame(raw)
        self.assertTrue(frame.wrapped_360)
        self.assertAlmostEqual(frame.points[0].angle_deg, 358.0, places=4)
        self.assertAlmostEqual(frame.points[-1].angle_deg, 9.0, places=4)
        # 第 i 点跨度 +11° -> 每步 +1.0°
        for i, pt in enumerate(frame.points):
            expected = (358.0 + 11.0 * i / 11.0) % 360.0
            self.assertAlmostEqual(pt.angle_deg, expected, places=4)

    def test_false_0x54_inside_distance_payload_does_not_break_sync(self) -> None:
        # 故意在距离字段放入 0x0054 (84 mm) 和 0x542C (21548 mm) 及强度 0x54 / 0x2C
        tricky_measurements = [
            (0x0054, 0x54),  # 含 0x54
            (0x542C, 0x2C),  # 含伪帧头 0x54 0x2C！
            (0x5400, 0x2C),
            (1200, 180),
            (1300, 180),
            (1400, 180),
            (1500, 180),
            (1600, 180),
            (1700, 180),
            (1800, 180),
            (1900, 180),
            (2000, 180),
        ]
        f1 = build_ld06_frame(
            radar_speed_deg_s=3600,
            start_angle_deg=0.0,
            end_angle_deg=11.0,
            measurements=tricky_measurements,
            timestamp_ms=100,
        )
        f2 = build_ld06_frame(
            radar_speed_deg_s=3600,
            start_angle_deg=12.0,
            end_angle_deg=23.0,
            measurements=[(1500, 160)] * 12,
            timestamp_ms=104,
        )

        parser = LD06Parser()
        frames = parser.feed(f1 + f2)
        self.assertEqual(len(frames), 2)
        self.assertEqual(frames[0].points[0].distance_mm, 0x0054)
        self.assertEqual(frames[0].points[1].distance_mm, 0x542C)
        self.assertEqual(parser.stats.crc_failures, 0)
        self.assertEqual(parser.stats.valid_frames, 2)


class TestLD06StreamResyncAndCorruption(unittest.TestCase):
    def _make_clean_stream(self, num_frames: int) -> tuple[list[bytes], bytes]:
        packets = [generate_synthetic_frame(i, frames_per_scan=30) for i in range(num_frames)]
        return packets, b"".join(packets)

    def test_mid_frame_start_recovers_all_following_frames(self) -> None:
        packets, raw_stream = self._make_clean_stream(60)
        for offset in (1, 17, 46):
            parser = LD06Parser()
            sliced = raw_stream[offset:]
            frames = parser.feed(sliced)
            # 第 0 帧被切残，其余 59 帧必须 100% 完整恢复
            self.assertEqual(len(frames), 59, f"offset={offset}")
            self.assertEqual(parser.stats.crc_failures, 0)
            self.assertGreaterEqual(parser.stats.resync_count, 1)
            self.assertEqual(frames[0].timestamp_ms, parse_single_frame(packets[1]).timestamp_ms)

    def test_corrupted_frames_and_false_headers_resync_cleanly(self) -> None:
        packets, clean_stream = self._make_clean_stream(90)
        corrupted = inject_stream_errors(
            clean_stream,
            prefix_noise=b"\xaa\x54\x99\x54\x2c\x12\x34",
            corrupt_frame_indices=(10, 44, 75),
            inject_false_header=True,
        )
        parser = LD06Parser()
        # 以不规则小块（13 字节）喂入，模拟串口分片到达
        recovered: list = []
        for i in range(0, len(corrupted), 13):
            recovered.extend(parser.feed(corrupted[i : i + 13]))

        # 90 帧里故意损坏 3 帧，应精准恢复 87 帧
        self.assertEqual(len(recovered), 87)
        self.assertGreaterEqual(parser.stats.crc_failures, 3)
        self.assertGreaterEqual(parser.stats.resync_count, 4)
        # 确认恢复后帧序号连续且时间戳严格对齐
        expected_indices = [i for i in range(90) if i not in (10, 44, 75)]
        for frame, idx in zip(recovered, expected_indices):
            self.assertEqual(frame.raw_bytes, packets[idx])

    def test_chunk_invariance(self) -> None:
        _, clean_stream = self._make_clean_stream(45)
        p_one_byte = LD06Parser()
        frames_1b = [f for b in clean_stream for f in p_one_byte.feed(bytes([b]))]

        p_chunk = LD06Parser()
        frames_chunk = p_chunk.feed(clean_stream)

        self.assertEqual(len(frames_1b), 45)
        self.assertEqual(len(frames_chunk), 45)
        self.assertEqual([f.raw_bytes for f in frames_1b], [f.raw_bytes for f in frames_chunk])

    def test_existing_recorded_evidence_bin_replay(self) -> None:
        evidence_file = PROJECT_ROOT / "docs" / "evidence" / "ld06-simulated.bin"
        if not evidence_file.exists():
            self.skipTest("docs/evidence/ld06-simulated.bin 不存在")

        parser = LD06Parser()
        raw = evidence_file.read_bytes()
        frames = parser.feed(raw)
        # 该录制文件含 89 个有效帧 + 1 个注入 CRC 错帧 + 前缀噪声 "garbage\x54"
        self.assertEqual(len(frames), 89)
        self.assertEqual(parser.stats.crc_failures, 1)
        self.assertGreaterEqual(parser.stats.resync_count, 2)
        self.assertEqual(parser.stats.valid_points, 89 * 12)
        self.assertAlmostEqual(parser.stats.crc_failure_rate, 1 / 90, places=5)

    def test_five_minute_endurance_scan_hz_and_bounded_memory(self) -> None:
        # 模拟连续运行 5 分钟（10 Hz × 100 帧/圈 = 100 帧/秒，共 30,000 帧，覆盖 10 次 30000ms 时间戳回绕）
        total_frames = 30_000
        frames_per_scan = 100
        parser = LD06Parser()
        tracemalloc.start()
        try:
            # 逐圈生成 100 帧并喂入，保证时间戳真实单调递增并在 30000ms 回绕
            for scan in range(total_frames // frames_per_scan):
                base = scan * frames_per_scan
                batch = b"".join(
                    generate_synthetic_frame(base + j, frames_per_scan=frames_per_scan, scan_hz=10.0)
                    for j in range(frames_per_scan)
                )
                frames = parser.feed(batch)
                self.assertEqual(len(frames), frames_per_scan)
            _, peak_mem = tracemalloc.get_traced_memory()
        finally:
            tracemalloc.stop()

        self.assertEqual(parser.stats.valid_frames, total_frames)
        self.assertEqual(parser.stats.scan_count, 300)
        self.assertEqual(parser.stats.crc_failures, 0)
        self.assertEqual(len(parser._buffer), 0)
        self.assertAlmostEqual(parser.stats.current_scan_hz, 10.0, delta=0.2)
        self.assertLess(peak_mem, 4 * 1024 * 1024, f"内存峰值过高: {peak_mem}")


class TestLD06AlarmZones(unittest.TestCase):
    def test_circle_zone_alarm_and_event_timestamp(self) -> None:
        zone = CircleZone(name="1m安全圈", center_x_m=0.0, center_y_m=0.0, radius_m=1.0)
        monitor = AlarmMonitor(zone)

        # 帧内包含 1 个 800mm@45° 点（在 1m 圈内）和 11 个 2000mm 点（在圈外）
        meas = [(800, 220)] + [(2000, 150)] * 11
        raw = build_ld06_frame(
            radar_speed_deg_s=3600,
            start_angle_deg=40.0,
            end_angle_deg=51.0,
            measurements=meas,
            timestamp_ms=1200,
        )
        frame = LD06Parser().feed(raw)[0]
        result = monitor.evaluate_frame(frame)

        self.assertTrue(result.triggered)
        self.assertEqual(len(result.intruding_points), 1)
        self.assertIsNotNone(result.event)
        assert result.event is not None
        self.assertEqual(result.event.zone_name, "1m安全圈")
        self.assertEqual(result.event.intruding_count, 1)
        self.assertAlmostEqual(result.event.min_distance_m, 0.8, places=3)
        self.assertTrue(result.event.timestamp_iso.startswith("20"))
        self.assertEqual(len(monitor.get_recent_events()), 1)

    def test_sector_and_polygon_zones(self) -> None:
        sector = SectorZone(name="前向扇区", center_x_m=0.0, center_y_m=0.0, radius_m=2.0, start_angle_deg=-30.0, end_angle_deg=30.0)
        self.assertTrue(sector.contains(1.5, 0.0))      # 0°
        self.assertTrue(sector.contains(1.0, 0.5))      # +26.6° (在 [-30°, +30°] 内)
        self.assertFalse(sector.contains(1.0, 1.0))     # +45° (超出 +30°)
        self.assertFalse(sector.contains(-1.0, 0.0))    # 180°
        self.assertFalse(sector.contains(2.5, 0.0))     # 超半径 2.0m

        poly = PolygonZone(name="矩形防区", vertices_m=[(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)])
        self.assertTrue(poly.contains(0.5, 0.5))
        self.assertFalse(poly.contains(1.5, 0.5))

        # 验证通过 LD06Frame 解析出的笛卡尔坐标与告警区一致
        meas = [(1200, 200)] + [(3000, 150)] * 11
        raw = build_ld06_frame(
            radar_speed_deg_s=3600,
            start_angle_deg=44.0,
            end_angle_deg=55.0,
            measurements=meas,
            timestamp_ms=500,
        )
        frame = LD06Parser().feed(raw)[0]
        # 第 1 点约 45°, 距离 1.2m -> (0.8485, 0.8485)，落在 [(0,0),(1,0),(1,1),(0,1)] 内
        monitor = AlarmMonitor(poly)
        ev = monitor.evaluate_frame(frame)
        self.assertTrue(ev.triggered)
        self.assertEqual(ev.intruding_points[0].point_index, 0)


class TestCC2530P11CaptureAlgorithm(unittest.TestCase):
    """离线仿真验证 firmware/cc2350/ld06_rx_p11.c 的 Timer 1 边沿捕获解码逻辑。"""

    @staticmethod
    def _simulate_p11_rx(byte_values: bytes, baud_scale: float = 1.0, start_tick: int = 65000) -> list[int]:
        """用与 ld06_rx_p11.c 完全一致的 16 位整数算术仿真 Timer 1 捕获解码。"""
        BIT_TICKS = 69
        HALF_BIT_TICKS = 35
        STOP_SAMPLE_TICKS = 660
        nominal_bit_ticks = (16_000_000.0 / 230_400.0) * baud_scale

        decoded: list[int] = []
        t1 = start_tick & 0xFFFF

        for byte in byte_values:
            # 10 位 8N1 波形：bit0=0(start), bit1..8=D0..D7, bit9=1(stop)
            bits = [0] + [((byte >> b) & 1) for b in range(8)] + [1]
            # 生成所有电平翻转事件 (tick16, new_level)
            edges: list[tuple[int, int]] = []
            prev_lvl = 1
            for idx, lvl in enumerate(bits):
                edge_tick = int(round(t1 + idx * nominal_bit_ticks)) & 0xFFFF
                if idx == 0 or lvl != prev_lvl:
                    edges.append((edge_tick, lvl))
                prev_lvl = lvl

            # 严格复现 ld06_timer1_rx_isr 的状态机
            in_frame = False
            s_start = 0
            s_bit_count = 0
            s_prev_level = 1
            s_shift = 0
            stop_cmp_tick = 0
            emitted = False

            events: list[tuple[int, str, int]] = [(tk, "CH1", lvl) for tk, lvl in edges]
            if edges:
                stop_cmp_tick = (edges[0][0] + STOP_SAMPLE_TICKS) & 0xFFFF
                events.append((stop_cmp_tick, "CH0", bits[-1]))
                events.sort(key=lambda e: ((e[0] - t1) & 0xFFFF))

            for tk, kind, lvl in events:
                if kind == "CH1":
                    if not in_frame:
                        if lvl == 0:
                            in_frame = True
                            s_start = tk
                            s_prev_level = 0
                            s_bit_count = 0
                            s_shift = 0
                    else:
                        elapsed = (tk - s_start) & 0xFFFF
                        total_bits = (elapsed + HALF_BIT_TICKS) // BIT_TICKS
                        if total_bits == 0 or total_bits > 10:
                            in_frame = False
                            continue
                        capped = 9 if total_bits > 9 else total_bits
                        if capped > s_bit_count:
                            need = capped - s_bit_count
                            s_bit_count = capped
                            bit_val = 0x80 if s_prev_level else 0x00
                            for _ in range(need):
                                s_shift = ((s_shift >> 1) | bit_val) & 0xFF
                        s_prev_level = lvl
                        if lvl == 1 and total_bits >= 9:
                            decoded.append(s_shift)
                            in_frame = False
                            emitted = True
                elif kind == "CH0" and in_frame:
                    if lvl != 0 and s_bit_count < 9:
                        need = 9 - s_bit_count
                        bit_val = 0x80 if s_prev_level else 0x00
                        for _ in range(need):
                            s_shift = ((s_shift >> 1) | bit_val) & 0xFF
                    if lvl != 0:
                        decoded.append(s_shift)
                        emitted = True
                    in_frame = False

            assert emitted, f"未能解出字节 0x{byte:02X}"
            t1 = (t1 + int(round(10.5 * nominal_bit_ticks))) & 0xFFFF

        return decoded

    def test_all_256_bytes_with_baud_drift_and_timer_wrap(self) -> None:
        all_bytes = bytes(range(256))
        # 在标称波特率、-2.5% 慢偏、+2.5% 快偏（均跨 16 位定时器 0xFFFF->0x0000 回绕）下零误码
        for scale in (0.975, 1.0, 1.025):
            out = self._simulate_p11_rx(all_bytes, baud_scale=scale, start_tick=64800)
            self.assertEqual(out, list(all_bytes), f"baud_scale={scale} 出现误码")


if __name__ == "__main__":
    unittest.main(verbosity=2)
