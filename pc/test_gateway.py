"""Arduino Nano ESP32 的 NUS 与 UART 验收探针。"""
import argparse
import asyncio
import re
import time

from bleak import BleakClient, BleakScanner
import serial

from ble_nus import NAME, RX, SERVICE, TX
from protocol import command

COUNTERS = re.compile(r"connected=(\d+) uart_to_ble=(\d+) ble_to_uart=(\d+) discarded=(\d+)")


def read_counters(port, link_state, minimum=0, timeout=5):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        line = port.readline().decode(errors="replace").strip()
        if not line:
            continue
        print(f"USB {line}", flush=True)
        match = COUNTERS.search(line)
        if match:
            state, upward, downward, _ = map(int, match.groups())
            if state == link_state and downward >= minimum:
                return upward, downward
    raise TimeoutError("USB 网关计数器未达到期望")


async def test(port, loopback):
    device = await BleakScanner.find_device_by_filter(
        lambda dev, adv: adv.local_name == NAME or dev.name == NAME, timeout=15)
    if not device:
        raise RuntimeError(f"未找到 NUS 广播 {NAME}")
    print(f"发现网关 {device.address}", flush=True)
    data = command(531, "get_status")
    notifications = bytearray()
    ready = asyncio.Event()

    def receive(_, value):
        notifications.extend(value)
        if data in notifications:
            ready.set()

    async with BleakClient(device) as client:
        service = client.services.get_service(SERVICE)
        if service is None or service.get_characteristic(RX) is None or service.get_characteristic(TX) is None:
            raise RuntimeError("NUS 服务或特征缺失")
        await client.start_notify(TX, receive)
        sent_before = 0
        if port:
            _, sent_before = await asyncio.to_thread(read_counters, port, 1)
        for offset in range(0, len(data), 20):
            await client.write_gatt_char(RX, data[offset:offset + 20], response=True)
        print(f"写 NUS RX 完成，{len(data)} 字节，应用命令 get_status，id=531", flush=True)
        if loopback:
            await asyncio.wait_for(ready.wait(), 5)
            if notifications != data:
                raise AssertionError(f"内部 UART 回环字节不一致 · {notifications.hex()}")
            print(f"NUS TX 回环收到 {len(notifications)} 字节，与写入逐字节一致", flush=True)
        if port:
            up, down = await asyncio.to_thread(read_counters, port, 1, sent_before + len(data))
            if loopback and up < len(data):
                raise AssertionError("USB 计数器未反映 UART 上行字节数")
            print(f"UART 日志证实下行增加 {down - sent_before} 字节", flush=True)
        await client.stop_notify(TX)
    print("BLE 已断开，检查重新广播", flush=True)
    device = await BleakScanner.find_device_by_address(device.address, timeout=10)
    if not device:
        raise RuntimeError("断链后未重新广播")
    print("重新广播通过", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--usb")
    parser.add_argument("--loopback", action="store_true")
    args = parser.parse_args()
    if args.usb:
        with serial.Serial(args.usb, 115200, timeout=0.35) as port:
            asyncio.run(test(port, args.loopback))
    else:
        asyncio.run(test(None, args.loopback))


if __name__ == "__main__":
    main()
