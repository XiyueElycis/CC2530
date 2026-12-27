"""室内环境与区域安防上位机。"""
import argparse
from datetime import datetime
from pathlib import Path
from queue import Empty, Queue
import time
import tkinter as tk
from tkinter import filedialog, ttk

import serial

from ble_nus import NusLink
from ld06 import BAUD, Stream, synthetic_packet
from ld06_view import RadarView
from protocol import FrameError, LineStream, command, decode, encode

BG = "#0b1220"
PANEL = "#101a29"
FG = "#e9f1fa"
MUTED = "#9cafc5"
MINT = "#57e6b6"
ORANGE = "#ffad7c"


class App:
    def __init__(self, root, options):
        self.root = root
        self.options = options
        self.events = Queue()
        self.link = NusLink(self.events)
        self.lines = LineStream()
        self.radar = Stream()
        self.lidar_source = None
        self.simulate_radar = False
        self.demo_index = 0
        self.request_id = 0
        self.pending = {}
        self.mode = "未连接"
        self.last_alarm = None
        self.last_buzzer = None
        self.last_sample = None
        self.demo_sequence = 0
        self.values = {}

        root.title("室内环境与区域安防")
        root.geometry("1150x720")
        root.minsize(850, 600)
        root.configure(bg=BG)
        root.protocol("WM_DELETE_WINDOW", self.close)
        style = ttk.Style(root)
        style.theme_use("clam")
        style.configure("TButton", padding=(9, 6), background="#20324b", foreground=FG,
                        bordercolor="#20324b", font=("Microsoft YaHei UI", 10))
        style.map("TButton", background=[("active", "#355575"), ("disabled", "#1a2737")],
                  foreground=[("disabled", MUTED)])
        style.configure("TEntry", padding=5, fieldbackground="#152338", foreground=FG,
                        insertcolor=FG)

        header = tk.Frame(root, bg=BG)
        header.pack(fill="x", padx=22, pady=(17, 7))
        self.label(header, "室内环境与区域安防", size=20, bold=True, bg=BG).pack(side="left")
        self.link_status = self.label(header, self.mode, color=MINT, bg=BG)
        self.link_status.pack(side="right")

        toolbar = tk.Frame(root, bg=BG)
        toolbar.pack(fill="x", padx=22, pady=(2, 13))
        self.address = tk.StringVar(value=options.address)
        self.label(toolbar, "BLE 地址（可留空）", color=MUTED, bg=BG).pack(side="left", padx=(0, 6))
        ttk.Entry(toolbar, textvariable=self.address, width=20).pack(side="left", padx=(0, 8))
        self.connect_button = self.button(toolbar, "连接网关", self.toggle_connection)
        self.button(toolbar, "模拟联调", self.start_demo)
        self.button(toolbar, "打开回放", self.choose_replay)
        self.port = tk.StringVar(value=options.ld06_port or "")
        ttk.Entry(toolbar, textvariable=self.port, width=9).pack(side="left", padx=(16, 6))
        self.button(toolbar, "连接雷达串口", self.open_port)
        self.button(toolbar, "停止雷达", self.stop_lidar)

        content = tk.Frame(root, bg=BG)
        content.pack(fill="both", expand=True, padx=22, pady=(0, 18))
        side = tk.Frame(content, bg=PANEL, width=365)
        side.pack(side="left", fill="y", padx=(0, 14))
        side.pack_propagate(False)
        self.view = RadarView(content)
        self.view.pack(side="right", expand=True, fill="both")

        self.label(side, "环境遥测", size=13, bold=True).pack(anchor="w", padx=18, pady=(15, 8))
        self.telemetry = self.label(side, "等待数据", color=MUTED, size=9)
        self.telemetry.pack(anchor="w", padx=18, pady=(0, 6))
        metrics = tk.Frame(side, bg=PANEL)
        metrics.pack(fill="x", padx=18)
        labels = (("temp_c", "温度 · °C"), ("humidity_rh", "湿度 · %RH"),
                  ("distance_mm", "测距 · mm"), ("ir_adc", "红外 ADC"))
        for index, (field, label) in enumerate(labels):
            card = tk.Frame(metrics, bg="#162337", padx=10, pady=7)
            card.grid(row=index // 2, column=index % 2, sticky="ew", padx=(0, 6), pady=3)
            metrics.columnconfigure(index % 2, weight=1)
            self.label(card, label, bg="#162337", color=MUTED, size=9).pack(anchor="w")
            self.values[field] = self.label(card, "—", bg="#162337", size=18, bold=True)
            self.values[field].pack(anchor="w")

        self.alarm_label = self.label(side, "报警状态  —", color=MUTED, size=12, bold=True)
        self.alarm_label.pack(anchor="w", padx=18, pady=(12, 2))
        self.buzzer_label = self.label(side, "蜂鸣器  —", color=MUTED)
        self.buzzer_label.pack(anchor="w", padx=18, pady=2)
        actions = tk.Frame(side, bg=PANEL)
        actions.pack(fill="x", padx=18, pady=8)
        self.actions = (
            self.button(actions, "鸣响", lambda: self.send("set_buzzer", True)),
            self.button(actions, "消音", lambda: self.send("set_buzzer", False)),
            self.button(actions, "读取状态", lambda: self.send("get_status")),
        )
        self.label(side, "联调日志", color=MUTED, size=9).pack(anchor="w", padx=18)
        self.log_widget = tk.Text(side, bg="#0c1523", fg=FG, relief="flat", height=6,
                                  font=("Microsoft YaHei UI", 9), wrap="word", state="disabled")
        self.log_widget.pack(fill="both", expand=True, padx=18, pady=(4, 14))
        self.set_link("未连接")

        if options.demo:
            self.start_demo()
        if options.replay:
            self.open_replay(options.replay)
        if options.ld06_port:
            self.open_port()
        if options.screenshot:
            root.after(2100, self.screenshot)
        root.after(60, self.tick)

    def label(self, parent, text, size=10, bold=False, color=FG, bg=PANEL):
        return tk.Label(parent, text=text, fg=color, bg=bg,
                        font=("Microsoft YaHei UI", size, "bold" if bold else "normal"))

    def button(self, parent, text, action):
        button = ttk.Button(parent, text=text, command=action)
        button.pack(side="left", padx=(0, 6))
        return button

    def log(self, message):
        line = f"{datetime.now():%H:%M:%S}  {message}\n"
        print(line.rstrip(), flush=True)
        self.log_widget.configure(state="normal")
        self.log_widget.insert("end", line)
        if int(self.log_widget.index("end-1c").split(".")[0]) > 250:
            self.log_widget.delete("1.0", "2.0")
        self.log_widget.see("end")
        self.log_widget.configure(state="disabled")

    def set_link(self, mode):
        was_online = self.mode in ("模拟联调", "BLE 已连接")
        self.mode = mode
        self.link_status.configure(text=mode)
        self.connect_button.configure(
            text="断开网关" if mode in ("正在扫描", "BLE 已连接") else "连接网关",
            state="disabled" if mode == "正在扫描" else "normal")
        online = mode in ("模拟联调", "BLE 已连接")
        for button in self.actions:
            button.configure(state="normal" if online else "disabled")
        if was_online and not online:
            self.lines = LineStream()
            for request_id in self.pending:
                self.log(f"连接已断开 · id={request_id}")
            self.pending.clear()
            self.last_alarm = self.last_buzzer = None
            self.last_sample = None
            for value in self.values.values():
                value.configure(text="—")
            self.telemetry.configure(text="等待数据")
            self.alarm_label.configure(text="报警状态  —", fg=MUTED)
            self.buzzer_label.configure(text="蜂鸣器  —", fg=MUTED)

    def toggle_connection(self):
        if self.mode == "BLE 已连接":
            self.link.submit(self.link.disconnect())
        else:
            self.set_link("正在扫描")
            self.link.submit(self.link.connect(self.address.get().strip()))

    def start_demo(self):
        if self.mode in ("BLE 已连接", "正在扫描"):
            self.log("请先断开 BLE 再开始模拟")
            return
        self.stop_lidar()
        self.set_link("模拟联调")
        self.simulate_radar = True
        self.demo_index = self.demo_sequence = 0
        self.demo_telemetry()
        if self.options.screenshot:
            self.send("get_status")

    def demo_telemetry(self):
        self.demo_sequence += 1
        alarm = self.demo_sequence % 5 in (1, 2)
        buzzer = alarm if alarm != self.last_alarm else bool(self.last_buzzer)
        self.receive_demo({"v": 1, "type": "telemetry", "seq": self.demo_sequence, "node": 1,
                           "temp_c": 24.6, "humidity_rh": 53.2, "distance_mm": 1150,
                           "ir_adc": 1620, "ir": alarm, "alarm": alarm, "buzzer": buzzer})

    def receive_demo(self, frame):
        data = encode(frame)
        for offset in range(0, len(data), 20):
            self.receive_bytes(data[offset:offset+20])

    def choose_replay(self):
        path = filedialog.askopenfilename(filetypes=[("二进制回放", "*.bin"), ("所有文件", "*")])
        if path:
            self.open_replay(path)

    def open_replay(self, path):
        self.stop_lidar()
        try:
            self.lidar_source = open(path, "rb")
        except OSError as exc:
            self.log(f"回放打开失败 · {exc}")
        else:
            self.log(f"LD06 回放 · {Path(path).name}")

    def open_port(self):
        requested = self.port.get().strip()
        if not requested:
            self.log("请输入 LD06 USB-TTL 端口")
            return
        self.stop_lidar()
        try:
            self.lidar_source = serial.Serial(requested, BAUD, timeout=0)
        except serial.SerialException as exc:
            self.log(f"LD06 串口打开失败 · {exc}")
        else:
            self.log(f"LD06 已接入 · {requested} · {BAUD} 8N1")

    def stop_lidar(self):
        self.simulate_radar = False
        if self.lidar_source:
            self.lidar_source.close()
            self.lidar_source = None
        self.radar = Stream()
        self.view.reset()

    def send(self, op, on=None):
        if len(self.pending) >= 8:
            self.log("正在等待命令回执")
            return
        self.request_id = self.request_id % 65535 + 1
        request_id = self.request_id
        data = command(request_id, op, on)
        self.pending[request_id] = time.monotonic() + 3
        self.log(f"发送 {op} · id={request_id}")
        if self.mode == "模拟联调":
            request = decode(data)
            buzzer = request.get("on", bool(self.last_buzzer))
            self.receive_demo({"v": 1, "type": "ack", "id": request_id, "ok": True, "code": "OK",
                               "alarm": bool(self.last_alarm), "buzzer": buzzer})
        elif self.mode == "BLE 已连接":
            self.link.submit(self.link.write(data))

    def receive_bytes(self, data):
        for message in self.lines.feed(data):
            if isinstance(message, FrameError):
                self.log(f"协议错误 · {message}")
            else:
                self.receive(message)

    def receive(self, frame):
        kind = frame["type"]
        if kind == "ack":
            matched = self.pending.pop(frame.get("id"), None)
            result = frame.get("code", "?")
            self.log(f"{'ACK' if matched else '未匹配 ACK'} · id={frame.get('id')} · {result}")
        elif kind == "telemetry":
            for field, value in self.values.items():
                reading = frame.get(field)
                value.configure(text=reading if type(reading) in (int, float) else "—")
            self.last_sample = time.monotonic()
            self.telemetry.configure(text=f"节点 {frame.get('node')}  ·  序号 {frame.get('seq')}")
        elif kind == "error":
            self.log(f"协调器错误 · {frame.get('code')}")
        alarm, buzzer = frame.get("alarm"), frame.get("buzzer")
        if type(alarm) is bool:
            if self.last_alarm != alarm and (alarm or self.last_alarm is not None):
                event = "红外报警" if alarm else "报警解除"
                self.view.show_event(event)
                self.log(event)
            self.last_alarm = alarm
            self.alarm_label.configure(text="报警状态  " + ("触发" if alarm else "正常"),
                                       fg=ORANGE if alarm else MINT)
        if type(buzzer) is bool:
            self.last_buzzer = buzzer
            self.buzzer_label.configure(text="蜂鸣器  " + ("鸣响" if buzzer else "静音"))

    def tick(self):
        while True:
            try:
                kind, data = self.events.get_nowait()
            except Empty:
                break
            if kind == "link":
                self.set_link(data)
                self.log(data)
                if data == "BLE 已连接":
                    self.send("get_status")
            elif kind == "bytes":
                self.receive_bytes(data)
            else:
                self.log(f"BLE 错误 · {data}")
        now = time.monotonic()
        for request_id, deadline in list(self.pending.items()):
            if now >= deadline:
                self.pending.pop(request_id)
                self.log(f"ACK 超时 · id={request_id}")
        if self.last_sample and now - self.last_sample > 6:
            self.telemetry.configure(text="遥测已超过 6 秒未更新")
        if self.mode == "模拟联调" and now - (self.last_sample or 0) >= 2:
            self.demo_telemetry()

        data = b""
        if self.lidar_source:
            try:
                live = isinstance(self.lidar_source, serial.Serial)
                data = self.lidar_source.read(4096 if live else 1024)
                if not data and not live:
                    self.log(f"回放完毕 · {self.radar.frames} 帧 · {self.radar.invalid} 错帧")
                    self.lidar_source.close()
                    self.lidar_source = None
            except (OSError, serial.SerialException) as exc:
                self.log(f"雷达读取失败 · {exc}")
                self.stop_lidar()
        elif self.simulate_radar:
            data = b"".join(synthetic_packet(index) for index in range(self.demo_index, self.demo_index+15))
            self.demo_index += 15
        for frame in self.radar.feed(data):
            self.view.ingest(frame)
        self.view.stats = (f"有效帧 {self.radar.frames}   ·   错帧 {self.radar.invalid}"
                           f"   ·   当前 {len(self.view.points)} 点")
        self.view.draw()
        self.root.after(60, self.tick)

    def screenshot(self):
        from PIL import ImageGrab

        self.root.lift()
        self.root.attributes("-topmost", True)
        self.root.update()
        x, y = self.root.winfo_rootx(), self.root.winfo_rooty()
        bbox = (x, y, x + self.root.winfo_width(), y + self.root.winfo_height())
        ImageGrab.grab(bbox=bbox, all_screens=True).save(self.options.screenshot)
        self.log(f"截图完成 · 有效雷达帧 {self.radar.frames}")
        self.close()

    def close(self):
        self.stop_lidar()
        self.link.close()
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--demo", action="store_true")
    parser.add_argument("--replay")
    parser.add_argument("--ld06-port")
    parser.add_argument("--address", default="")
    parser.add_argument("--screenshot", help="约 2 秒后保存窗口截图并退出")
    options = parser.parse_args()
    root = tk.Tk()
    App(root, options)
    root.mainloop()


if __name__ == "__main__":
    main()
