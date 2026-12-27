"""在 Tk 画布绘制一圈点云和近期报警事件。"""
from datetime import datetime
import math
import tkinter as tk

PANEL = "#101a29"
GRID = "#26384d"
TEXT = "#b0c1d5"
POINT = "#57e6b6"
ALARM = "#ffad7c"


class RadarView(tk.Canvas):
    def __init__(self, parent):
        super().__init__(parent, bg=PANEL, highlightthickness=0, width=600, height=480)
        self.points = {}
        self.event = None
        self.stats = ""
        self.bind("<Configure>", lambda _: self.draw())

    def ingest(self, frame):
        for point in frame.points:
            bucket = round(point.angle_deg * 2) % 720
            if point.distance_mm and point.intensity:
                self.points[bucket] = point
            else:
                self.points.pop(bucket, None)

    def show_event(self, label):
        self.event = (datetime.now(), label)

    def reset(self):
        self.points.clear()
        self.stats = ""
        self.draw()

    def draw(self):
        self.delete("all")
        width, height = self.winfo_width(), self.winfo_height()
        if width < 120 or height < 150:
            return
        self.create_text(20, 23, text="LD06 点云", anchor="w", fill=TEXT,
                         font=("Microsoft YaHei UI", 13, "bold"))
        x, y = width / 2, height / 2 + 3
        radius = min(width / 2 - 35, height / 2 - 55)
        span = max(4000, math.ceil(max((point.distance_mm for point in self.points.values()),
                                        default=0) / 1000) * 1000)
        for step in range(1, 5):
            ring = radius * step / 4
            self.create_oval(x-ring, y-ring, x+ring, y+ring, outline=GRID)
            self.create_text(x+ring-4, y-10, text=f"{span*step/4000:g} m", fill=TEXT, anchor="e")
        for angle in range(0, 360, 45):
            direction = math.radians(angle)
            sx, sy = math.sin(direction), -math.cos(direction)
            self.create_line(x, y, x + sx * radius, y + sy * radius, fill=GRID)
            self.create_text(x + sx*(radius+14), y + sy*(radius+14),
                             text=f"{angle}°", fill=TEXT)
        for point in self.points.values():
            angle = math.radians(point.angle_deg)
            distance = radius * point.distance_mm / span
            px, py = x + math.sin(angle)*distance, y - math.cos(angle)*distance
            self.create_oval(px-2, py-2, px+2, py+2, fill=POINT, outline="")
        if self.event:
            timestamp, label = self.event
            self.create_text(20, height - 46, text=f"{timestamp:%H:%M:%S}  {label}",
                             fill=ALARM, anchor="w", font=("Microsoft YaHei UI", 11))
        self.create_text(20, height-21, text=self.stats, fill=TEXT, anchor="w")
