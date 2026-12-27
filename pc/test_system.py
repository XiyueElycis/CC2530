"""通过协调器串口和 BLE 检查两块 CC2530 的联调结果。"""
import argparse
import asyncio
import json
import time

import serial
from bleak import BleakClient, BleakScanner

from ble_nus import NAME, RX, SERVICE, TX
from protocol import FrameError, LineStream, command


def report(source, frame):
    print(f"{source} {json.dumps(frame, ensure_ascii=False)}", flush=True)


async def record_serial(port, stop, records):
    decoder = LineStream()
    while not stop.is_set():
        data = await asyncio.to_thread(port.read, 512)
        for frame in decoder.feed(data):
            if isinstance(frame, FrameError):
                continue
            if frame["type"] in ("ack", "telemetry"):
                records.append(frame)
                report("协调器串口", frame)


class Check:
    def __init__(self):
        self.decoder = LineStream()
        self.ack = asyncio.Queue()
        self.node = asyncio.Event()
        self.next_id = 1000

    def receive(self, _, data):
        for frame in self.decoder.feed(data):
            if isinstance(frame, FrameError):
                print(f"BLE 帧错误 · {frame}", flush=True)
            elif frame["type"] == "ack":
                report("BLE ACK", frame)
                self.ack.put_nowait(frame)
            elif frame["type"] == "telemetry" and not self.node.is_set():
                report("ZigBee 遥测", frame)
                self.node.set()

    async def send(self, client, op, on=None):
        request_id = self.next_id
        self.next_id += 1
        data = command(request_id, op, on)
        for offset in range(0, len(data), 20):
            await client.write_gatt_char(RX, data[offset:offset + 20], response=True)
        deadline = time.monotonic() + 3
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(f"协调器 ACK 超时 · id={request_id} · {op}")
            try:
                ack = await asyncio.wait_for(self.ack.get(), remaining)
            except TimeoutError as exc:
                raise TimeoutError(f"协调器 ACK 超时 · id={request_id} · {op}") from exc
            if ack.get("id") == request_id:
                if not ack.get("ok"):
                    raise RuntimeError(f"协调器拒绝命令 · {ack.get('code')}")
                return ack


async def verify(args, port):
    stop = asyncio.Event()
    serial_records = []
    worker = asyncio.create_task(record_serial(port, stop, serial_records)) if port else None
    check = Check()
    try:
        device = await BleakScanner.find_device_by_filter(
            lambda dev, adv: adv.local_name == NAME or dev.name == NAME, timeout=12)
        if not device:
            raise RuntimeError("未找到 Nano 网关")
        async with BleakClient(device) as client:
            if not client.services.get_service(SERVICE):
                raise RuntimeError("未找到 Nordic UART Service")
            await client.start_notify(TX, check.receive)
            status = await check.send(client, "get_status")
            if args.exercise_buzzer:
                previous = status["buzzer"]
                if type(previous) is not bool:
                    raise RuntimeError("蜂鸣器状态字段异常")
                try:
                    toggled = await check.send(client, "set_buzzer", not previous)
                    if toggled.get("buzzer") is not (not previous):
                        raise RuntimeError("蜂鸣器切换状态与命令不符")
                    await asyncio.sleep(0.45)
                finally:
                    restored = await check.send(client, "set_buzzer", previous)
                    if restored.get("buzzer") is not previous:
                        raise RuntimeError("恢复蜂鸣器时状态不符")
            if args.telemetry_timeout:
                try:
                    await asyncio.wait_for(check.node.wait(), args.telemetry_timeout)
                except TimeoutError as exc:
                    raise TimeoutError("已收到协调器 ACK，等待发送板 ZigBee 遥测超时") from exc
            if worker:
                await asyncio.sleep(0.5)
                if not any(frame["type"] == "ack" and frame.get("id") == status["id"]
                           for frame in serial_records):
                    raise RuntimeError("BLE 收到 ACK，协调器 USB 串口未捕获同一条 ACK")
            print("联调检查通过", flush=True)
    finally:
        if worker:
            stop.set()
            await worker


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--serial", help="协调器的板载 USB 串口，例如 COM10")
    parser.add_argument("--exercise-buzzer", action="store_true")
    parser.add_argument("--telemetry-timeout", type=float, default=0)
    args = parser.parse_args()
    if args.serial:
        with serial.Serial(args.serial, 115200, timeout=0.25) as port:
            asyncio.run(verify(args, port))
    else:
        asyncio.run(verify(args, None))


if __name__ == "__main__":
    main()
