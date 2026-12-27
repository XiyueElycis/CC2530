"""Windows BLE NUS 连接和收发。"""
import asyncio
import threading

from bleak import BleakClient, BleakScanner

NAME = "IoT-Nano-Gateway"
SERVICE = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"


class NusLink:
    def __init__(self, events):
        self.events = events
        self.loop = asyncio.new_event_loop()
        self.client = None
        self.write_lock = asyncio.Lock()
        self.thread = threading.Thread(target=self.loop.run_forever, daemon=True)
        self.thread.start()

    def submit(self, coro):
        future = asyncio.run_coroutine_threadsafe(coro, self.loop)
        future.add_done_callback(self._report_error)

    def _report_error(self, future):
        if not future.cancelled() and (error := future.exception()):
            self.events.put(("error", str(error)))

    async def connect(self, address=""):
        if self.client:
            return

        def matches(device, advertisement):
            if address:
                return device.address.casefold() == address.casefold()
            return advertisement.local_name == NAME or NAME == device.name

        self.events.put(("link", "正在扫描"))
        try:
            device = await BleakScanner.find_device_by_filter(matches, timeout=10)
            if device is None:
                raise RuntimeError("10 秒内未找到网关")
            client = BleakClient(device, disconnected_callback=self._disconnected)
            self.client = client
            await client.connect()
            if not client.services.get_service(SERVICE):
                raise RuntimeError("设备未提供 NUS 服务")
            await client.start_notify(TX, self._on_notification)
            self.events.put(("link", "BLE 已连接"))
        except Exception:
            await self.disconnect()
            raise

    def _on_notification(self, _, data):
        self.events.put(("bytes", bytes(data)))

    def _disconnected(self, client):
        if self.client is client:
            self.client = None
            self.events.put(("link", "未连接"))

    async def disconnect(self):
        client, self.client = self.client, None
        if client:
            await client.disconnect()
        self.events.put(("link", "未连接"))

    async def write(self, data):
        async with self.write_lock:
            client = self.client
            if client is None or not client.is_connected:
                raise RuntimeError("BLE 未连接")
            for offset in range(0, len(data), 20):
                await client.write_gatt_char(RX, data[offset:offset + 20], response=True)

    def close(self):
        async def shutdown():
            try:
                await self.disconnect()
            finally:
                self.loop.stop()

        self.submit(shutdown())
