"""LD06 独立数据采集线程（解耦数据源与 UI 绘制，禁止阻塞主线程）。

支持 4 种统一字节流输入源，全部复用同一个 LD06Parser：
1. serial : 从 ESP32-Nano 对应串口读取（如 USB 透传或任意串口转发，不硬编码 USB-TTL 直连假设）
2. ble    : 从 ESP32-Nano BLE Nordic UART Service (NUS) 网关接收（异步 Bleak 线程）
3. replay : 回放录制的原始 LD06 二进制字节文件（支持变速与循环回放）
4. demo   : 内置实时合成 LD06 原始字节流（含移动目标与可选损坏帧注入）
"""

from __future__ import annotations

import asyncio
from dataclasses import dataclass
from pathlib import Path
from queue import Empty, Full, Queue
import threading
import time
from typing import Callable

from ..config import (
    DEFAULT_ALARM_RADIUS_M,
    DEFAULT_ALARM_ZONE_TYPE,
    LD06_BAUDRATE,
)
from ..parser import (
    AlarmEvent,
    AlarmMonitor,
    AlarmZone,
    CircleZone,
    LD06Frame,
    LD06Parser,
    PolygonZone,
    SectorZone,
    generate_synthetic_frame,
    inject_stream_errors,
)
from ..parser.models import ParserStats

# 与现有工程 pc/ble_nus.py 和 firmware/esp32_nano 一致的 Nordic UART Service UUID
BLE_NUS_SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
BLE_NUS_TX_CHAR_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
BLE_NUS_RX_CHAR_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"


@dataclass(slots=True)
class StreamPacket:
    """后台线程投递给主线程 UI 的增量消息包。"""

    source_label: str
    frames: list[LD06Frame]
    stats: ParserStats
    alarm_triggered: bool
    alarm_event: AlarmEvent | None
    status_message: str = ""
    error_message: str = ""


@dataclass(slots=True)
class SourceConfig:
    """数据源配置。"""

    mode: str = "demo"  # "serial" | "ble" | "replay" | "demo"
    port: str = ""
    baudrate: int = LD06_BAUDRATE
    ble_address: str = ""
    ble_device_name: str = "IoT-Nano-Gateway"
    replay_path: str = ""
    replay_speed: float = 1.0
    replay_loop: bool = False
    demo_inject_errors: bool = False


def list_serial_ports() -> list[tuple[str, str]]:
    """列出本机可用串口设备及描述信息。"""
    try:
        from serial.tools import list_ports

        return [(p.device, p.description or "") for p in list_ports.comports()]
    except Exception:
        return []


class LD06StreamReader:
    """后台流读取与解析线程，产出结构化帧供 UI 线程非阻塞消费。"""

    def __init__(
        self,
        source: SourceConfig,
        out_queue: Queue[StreamPacket],
        *,
        alarm_zone_factory: Callable[[], AlarmZone] | None = None,
        max_queue_size: int = 64,
    ) -> None:
        self.source = source
        self.out_queue = out_queue
        self._alarm_zone_factory = alarm_zone_factory or (
            lambda: CircleZone(radius_m=DEFAULT_ALARM_RADIUS_M)
        )
        self._max_queue_size = max(8, max_queue_size)
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._zone_lock = threading.Lock()
        self._alarm_monitor = AlarmMonitor(self._alarm_zone_factory())

    def set_alarm_zone(self, zone: AlarmZone) -> None:
        """线程安全地切换告警区域配置。"""
        with self._zone_lock:
            self._alarm_monitor.set_zone(zone)

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._thread = threading.Thread(
            target=self._run,
            name=f"LD06Reader-{self.source.mode}",
            daemon=True,
        )
        self._thread.start()

    def stop(self, timeout: float = 2.0) -> None:
        self._stop_event.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=timeout)
        self._thread = None

    def is_running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def _enqueue(self, packet: StreamPacket) -> None:
        """非阻塞投递：队列满时丢弃最旧包，确保 UI 永远不被阻塞且内存不增长。"""
        while True:
            try:
                self.out_queue.put_nowait(packet)
                return
            except Full:
                try:
                    self.out_queue.get_nowait()
                except Empty:
                    return

    def _ingest_bytes(
        self,
        parser: LD06Parser,
        chunk: bytes,
        source_label: str,
    ) -> None:
        if not chunk:
            return
        frames = parser.feed(chunk)
        if not frames:
            return

        latest_triggered = False
        latest_event: AlarmEvent | None = None
        with self._zone_lock:
            for frame in frames:
                evaluation = self._alarm_monitor.evaluate_frame(frame)
                if evaluation.triggered:
                    latest_triggered = True
                if evaluation.event is not None:
                    latest_event = evaluation.event

        self._enqueue(
            StreamPacket(
                source_label=source_label,
                frames=frames,
                stats=parser.get_stats(),
                alarm_triggered=latest_triggered,
                alarm_event=latest_event,
            )
        )

    def _run(self) -> None:
        mode = self.source.mode
        try:
            if mode == "serial":
                self._run_serial()
            elif mode == "ble":
                self._run_ble()
            elif mode == "replay":
                self._run_replay()
            elif mode == "demo":
                self._run_demo()
            else:
                raise ValueError(f"不支持的数据源模式: {mode}")
        except Exception as exc:
            self._enqueue(
                StreamPacket(
                    source_label=mode,
                    frames=[],
                    stats=ParserStats(),
                    alarm_triggered=False,
                    alarm_event=None,
                    error_message=f"数据源异常({mode}): {exc}",
                )
            )

    def _run_serial(self) -> None:
        try:
            import serial
        except ImportError as exc:
            raise RuntimeError("未安装 pyserial，请先安装 pyserial") from exc

        if not self.source.port:
            raise ValueError("未指定串口端口（例如 --port COM17）")

        label = f"串口 {self.source.port} @ {self.source.baudrate}"
        parser = LD06Parser()
        self._enqueue(
            StreamPacket(
                source_label=label,
                frames=[],
                stats=parser.get_stats(),
                alarm_triggered=False,
                alarm_event=None,
                status_message=f"正在打开 {label} ...",
            )
        )

        with serial.Serial(
            port=self.source.port,
            baudrate=self.source.baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.05,
        ) as ser:
            # 清空残留缓冲区并放大系统驱动接收缓冲
            try:
                ser.set_buffer_size(rx_size=32768, tx_size=4096)
            except Exception:
                pass
            ser.reset_input_buffer()
            self._enqueue(
                StreamPacket(
                    source_label=label,
                    frames=[],
                    stats=parser.get_stats(),
                    alarm_triggered=False,
                    alarm_event=None,
                    status_message=f"已连接 {label}，等待 LD06 字节流...",
                )
            )

            while not self._stop_event.is_set():
                waiting = ser.in_waiting
                chunk = ser.read(max(1, min(waiting, 4096)))
                if chunk:
                    self._ingest_bytes(parser, chunk, label)

    def _run_ble(self) -> None:
        """通过 Bleak 异步订阅 ESP32-Nano BLE NUS 网关 TX 特征值。"""
        try:
            from bleak import BleakClient, BleakScanner
        except ImportError as exc:
            raise RuntimeError("未安装 bleak，无法通过 BLE 网关接收数据；可改用 --port 或安装 bleak") from exc

        async def _ble_worker() -> None:
            parser = LD06Parser()
            label = f"BLE 网关 ({self.source.ble_address or self.source.ble_device_name})"
            self._enqueue(
                StreamPacket(
                    source_label=label,
                    frames=[],
                    stats=parser.get_stats(),
                    alarm_triggered=False,
                    alarm_event=None,
                    status_message=f"正在扫描/连接 {label} ...",
                )
            )

            target = self.source.ble_address.strip()
            if not target:
                device = await BleakScanner.find_device_by_name(
                    self.source.ble_device_name,
                    timeout=10.0,
                )
                if device is None:
                    raise TimeoutError(f"未扫描到 BLE 设备 {self.source.ble_device_name}")
                target = device.address

            def _on_notify(_sender: object, data: bytearray) -> None:
                if not self._stop_event.is_set():
                    self._ingest_bytes(parser, bytes(data), f"BLE 网关 ({target})")

            async with BleakClient(target, timeout=12.0) as client:
                await client.start_notify(BLE_NUS_TX_CHAR_UUID, _on_notify)
                self._enqueue(
                    StreamPacket(
                        source_label=f"BLE 网关 ({target})",
                        frames=[],
                        stats=parser.get_stats(),
                        alarm_triggered=False,
                        alarm_event=None,
                        status_message=f"已连接 BLE 网关 {target}，订阅 LD06 数据流...",
                    )
                )
                try:
                    while not self._stop_event.is_set() and client.is_connected:
                        await asyncio.sleep(0.05)
                finally:
                    if client.is_connected:
                        await client.stop_notify(BLE_NUS_TX_CHAR_UUID)

        asyncio.run(_ble_worker())

    def _run_replay(self) -> None:
        path = Path(self.source.replay_path)
        if not path.exists():
            raise FileNotFoundError(f"回放文件不存在: {path}")

        raw = path.read_bytes()
        speed = max(0.1, float(self.source.replay_speed))
        label = f"回放 {path.name} ({speed:.1f}x)"
        parser = LD06Parser()

        self._enqueue(
            StreamPacket(
                source_label=label,
                frames=[],
                stats=parser.get_stats(),
                alarm_triggered=False,
                alarm_event=None,
                status_message=f"正在回放 {path} ({len(raw)} 字节)...",
            )
        )

        # 每次回放 47 字节（约 1 帧，LD06 10Hz*30帧/圈 ≈ 3.33ms/帧）
        frame_interval_s = (1.0 / 300.0) / speed
        pos = 0
        while not self._stop_event.is_set():
            if pos >= len(raw):
                if self.source.replay_loop:
                    pos = 0
                    parser.reset()
                else:
                    break
            chunk = raw[pos : pos + 47]
            pos += 47
            self._ingest_bytes(parser, chunk, label)
            if self._stop_event.wait(frame_interval_s):
                break

        self._enqueue(
            StreamPacket(
                source_label=label,
                frames=[],
                stats=parser.get_stats(),
                alarm_triggered=False,
                alarm_event=None,
                status_message=f"回放完成：{parser.stats.valid_frames} 有效帧，CRC 失败 {parser.stats.crc_failures}，重同步 {parser.stats.resync_count}",
            )
        )

    def _run_demo(self) -> None:
        label = "内置演示流 (LD06 10Hz)"
        parser = LD06Parser()
        frame_seq = 0
        frames_per_scan = 30

        self._enqueue(
            StreamPacket(
                source_label=label,
                frames=[],
                stats=parser.get_stats(),
                alarm_triggered=False,
                alarm_event=None,
                status_message="演示模式运行中：目标周期进入/离开告警区...",
            )
        )

        while not self._stop_event.is_set():
            # 入侵目标在 30°..75° 往返，距离在 0.55m（告警区内）与 1.45m（告警区外）间周期变化
            phase = (frame_seq % 180) / 180.0
            intruder_angle = 50.0 + 20.0 * __import__("math").sin(phase * 2.0 * __import__("math").pi)
            intruder_dist = 980 - 480 * __import__("math").sin(phase * 2.0 * __import__("math").pi)
            raw_frame = generate_synthetic_frame(
                frame_seq,
                frames_per_scan=frames_per_scan,
                scan_hz=10.0,
                intruder_angle_deg=intruder_angle,
                intruder_distance_mm=int(intruder_dist),
            )
            if self.source.demo_inject_errors and frame_seq in (35, 95):
                corrupted = bytearray(raw_frame)
                corrupted[15] ^= 0xFF
                raw_frame = inject_stream_errors(bytes(corrupted), prefix_noise=b"", corrupt_frame_indices=())
            elif self.source.demo_inject_errors and frame_seq == 35:
                raw_frame = inject_stream_errors(raw_frame, prefix_noise=b"\x54\x2c\x00\x01", corrupt_frame_indices=())

            self._ingest_bytes(parser, raw_frame, label)
            frame_seq += 1
            if self._stop_event.wait(1.0 / 150.0):
                break
