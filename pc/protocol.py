"""协调器与上位机共享的 JSON 行协议。"""
import binascii
import json
import re

MAX_LINE = 256
ENVELOPE = re.compile(rb'\{"body":(\{.*\}),"crc":"([0-9A-F]{4})"\}\r?\n')


class FrameError(ValueError):
    pass


def encode(body):
    raw = json.dumps(body, ensure_ascii=False, separators=(",", ":"), allow_nan=False).encode()
    crc = binascii.crc_hqx(raw, 0xFFFF)
    frame = b'{"body":' + raw + f',"crc":"{crc:04X}"}}\n'.encode("ascii")
    if len(frame) > MAX_LINE:
        raise FrameError("LINE_TOO_LONG")
    return frame


def decode(line):
    if len(line) > MAX_LINE:
        raise FrameError("LINE_TOO_LONG")
    match = ENVELOPE.fullmatch(line)
    if not match:
        raise FrameError("BAD_FRAME")
    raw, crc = match.groups()
    if binascii.crc_hqx(raw, 0xFFFF) != int(crc, 16):
        raise FrameError("BAD_CRC")
    try:
        body = json.loads(raw)
    except (UnicodeError, ValueError) as exc:
        raise FrameError("BAD_FRAME") from exc
    if body.get("v") != 1 or not isinstance(body.get("type"), str):
        raise FrameError("BAD_VERSION_OR_TYPE")
    return body


def command(request_id, op, on=None):
    if not 1 <= request_id <= 65535:
        raise FrameError("BAD_ID")
    body = {"v": 1, "type": "cmd", "id": request_id, "op": op}
    if op == "set_buzzer":
        if type(on) is not bool:
            raise FrameError("BAD_ARGUMENT")
        body["on"] = on
    elif op != "get_status":
        raise FrameError("UNSUPPORTED")
    return encode(body)


class LineStream:
    def __init__(self):
        self.pending = bytearray()
        self.discard = False

    def feed(self, data):
        for byte in data:
            if self.discard:
                if byte == 10:
                    self.discard = False
                continue
            self.pending.append(byte)
            if byte == 10:
                line = bytes(self.pending)
                self.pending.clear()
                try:
                    yield decode(line)
                except FrameError as exc:
                    yield exc
            elif len(self.pending) >= MAX_LINE:
                self.pending.clear()
                self.discard = True
                yield FrameError("LINE_TOO_LONG")
