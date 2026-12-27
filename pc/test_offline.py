import binascii
from pathlib import Path
import struct
import unittest

from ld06 import HEADER, SIZE, Stream, crc8, parse, synthetic_packet
from protocol import FrameError, LineStream, command, decode, encode


class ProtocolTests(unittest.TestCase):
    def test_fragmented_command_and_ack(self):
        self.assertEqual(binascii.crc_hqx(b"123456789", 0xFFFF), 0x29B1)
        request = command(513, "set_buzzer", False)
        response = encode({"v": 1, "type": "ack", "id": 513, "ok": True,
                           "code": "OK", "alarm": True, "buzzer": False})
        decoder = LineStream()
        data = request + response
        decoded = [item for i in range(0, len(data), 3) for item in decoder.feed(data[i:i+3])]
        self.assertEqual([item["id"] for item in decoded], [513, 513])
        self.assertFalse(decoded[1]["buzzer"])

    def test_errors_and_recovery(self):
        valid = command(1, "get_status")
        damaged = valid.replace(b"get_status", b"set_status")
        frames = list(LineStream().feed(damaged + b"x" * 400 + b"\n" + valid))
        self.assertEqual(str(frames[0]), "BAD_CRC")
        self.assertEqual(str(frames[1]), "LINE_TOO_LONG")
        self.assertIsInstance(frames[0], FrameError)
        self.assertEqual(frames[2], decode(valid))


class LidarTests(unittest.TestCase):
    def test_reference_crc_and_wrap(self):
        self.assertEqual(crc8(b"\x01"), 0x4D)
        frame = bytearray(HEADER + struct.pack("<HH", 3600, 35800))
        frame += struct.pack("<HB", 1000, 140) * 12 + struct.pack("<HH", 900, 29999)
        frame.append(crc8(frame))
        decoded = parse(frame)
        self.assertEqual(len(frame), SIZE)
        self.assertEqual(decoded.points[0].angle_deg, 358)
        self.assertEqual(decoded.points[2].angle_deg, 0)
        self.assertEqual(decoded.points[-1].angle_deg, 9)
        self.assertEqual(decoded.timestamp_ms, 29999)

    def test_noise_bad_crc_and_replay(self):
        packets = [synthetic_packet(index) for index in range(90)]
        corrupt = packets[44][:-1] + bytes([packets[44][-1] ^ 0x80])
        replay = b"garbage\x54" + b"".join(packets[:44]) + corrupt + b"".join(packets[45:])
        out = Path(__file__).resolve().parents[1] / "docs" / "evidence"
        out.mkdir(parents=True, exist_ok=True)
        path = out / "ld06-simulated.bin"
        path.write_bytes(replay)
        decoder = Stream()
        frames = []
        with path.open("rb") as handle:
            while chunk := handle.read(13):
                frames.extend(decoder.feed(chunk))
        self.assertEqual(decoder.frames, 89)
        self.assertEqual(decoder.invalid, 1)
        self.assertEqual(sum(len(frame.points) for frame in frames), 1068)
        print(f"LD06 模拟回放 {decoder.frames} 帧，{decoder.invalid} 个 CRC 错帧，1068 点")


if __name__ == "__main__":
    unittest.main(verbosity=2)
