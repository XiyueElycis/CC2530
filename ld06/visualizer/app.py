"""LD06 激光雷达 PC 端实时点云与告警可视化入口脚本。

核心特性：
1. 独立后台线程读取串口 / BLE 网关 / 回放文件 / 演示流，复用同一 LD06Parser，绝不阻塞 UI 主线程。
2. 点云使用 Matplotlib 现有 PathCollection 的 set_offsets() / set_array() 增量更新，流畅不闪烁。
3. 完整 360° 扫描点云：1m / 2m / 3m 范围环、按强度着色、笛卡尔坐标轴、实时扫描频率/有效点数/CRC与重同步 HUD。
4. 支持鼠标滚轮以光标为中心缩放、左键拖拽平移与一键复位视图。
5. 告警区域（圆形 / 扇形 / 多边形可配置并支持运行时切换）与点云共享同一 Axes 坐标变换，
   入侵点红色高亮、状态栏实时报警，并记录带毫秒时间戳的告警事件表。

命令行示例：
  python ld06/visualizer/app.py --port COM17 --baud 230400
  python ld06/visualizer/app.py --ble
  python ld06/visualizer/app.py --replay ld06/parser/tests/sample_corrupted_ld06.bin
  python ld06/visualizer/app.py --demo --inject-errors
  python ld06/visualizer/app.py --replay ld06/parser/tests/sample_corrupted_ld06.bin --headless-frames 120 --save-snapshot ld06/visualizer/snapshot_verify.png
"""

from __future__ import annotations

import argparse
from datetime import datetime
import math
import os
from pathlib import Path
from queue import Empty, Queue
import sys
import time
from typing import Any

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from ld06 import config
from ld06.parser import (
    AlarmEvent,
    AlarmMonitor,
    AlarmZone,
    CircleZone,
    LD06Frame,
    LD06Parser,
    PolygonZone,
    SectorZone,
    generate_synthetic_frame,
)
from ld06.parser.models import ParserStats
from ld06.visualizer.reader import (
    LD06StreamReader,
    SourceConfig,
    StreamPacket,
    list_serial_ports,
)

# 预分配 scatter 容量（LD06 约 300-500 点/圈，预留 2048 槽位避免重建 PathCollection）
MAX_SCATTER_SLOTS = 2048


def _configure_matplotlib_fonts() -> None:
    """配置中文字体与负号显示，避免 Windows 下中文渲染为方块。"""
    import matplotlib

    matplotlib.rcParams["font.sans-serif"] = [
        "Microsoft YaHei",
        "SimHei",
        "Noto Sans CJK SC",
        "PingFang SC",
        "DejaVu Sans",
    ]
    matplotlib.rcParams["axes.unicode_minus"] = False


def build_alarm_zone(args: argparse.Namespace) -> AlarmZone:
    zone_type = getattr(args, "zone_type", config.DEFAULT_ALARM_ZONE_TYPE)
    radius = getattr(args, "alarm_radius", config.DEFAULT_ALARM_RADIUS_M)
    if zone_type == "circle":
        return CircleZone(name=f"圆形安全区({radius:.1f}m)", center_x_m=0.0, center_y_m=0.0, radius_m=radius)
    if zone_type == "sector":
        return SectorZone(
            name=f"扇形警戒区({radius:.1f}m)",
            center_x_m=0.0,
            center_y_m=0.0,
            radius_m=radius,
            start_angle_deg=args.sector_start,
            end_angle_deg=args.sector_end,
        )
    if zone_type == "polygon":
        return PolygonZone(name="多边形防区", vertices_m=config.DEFAULT_ALARM_POLYGON_VERTICES_M)
    raise ValueError(f"未知告警区域类型: {zone_type}")


class PointCloudScene:
    """封装 Matplotlib 点云图层、1m/2m/3m 范围环、坐标轴与共享坐标变换的告警区图层。

    与 Qt 控件解耦，既可嵌入 PySide6 GUI 实时刷新，也可用于无头截图验证。
    """

    def __init__(self, ax: Any, zone: AlarmZone) -> None:
        _configure_matplotlib_fonts()
        self.ax = ax
        self.zone = zone
        self.view_radius_m = config.DEFAULT_MAX_RANGE_M
        self._alarm_active = False

        self._zone_patch = None
        self._zone_label_artist = None
        self.hud_text = None
        self._setup_static_grid()
        self._setup_scatter_artists()
        self.rebuild_zone_patch(zone)

    def _setup_static_grid(self) -> None:
        self.ax.set_facecolor("#0c1524")
        self.ax.set_aspect("equal", adjustable="box")
        self.ax.set_xlim(-self.view_radius_m, self.view_radius_m)
        self.ax.set_ylim(-self.view_radius_m, self.view_radius_m)
        self.ax.set_xlabel("X (m)  [x = distance * cos(angle)]", color="#c6d6e8", fontsize=10)
        self.ax.set_ylabel("Y (m)  [y = distance * sin(angle)]", color="#c6d6e8", fontsize=10)
        self.ax.tick_params(colors="#9eb3c8", labelsize=9)
        for spine in self.ax.spines.values():
            spine.set_color("#293d56")

        # 笛卡尔主坐标轴
        self.ax.axhline(0.0, color="#2c435f", linewidth=1.0, zorder=1)
        self.ax.axvline(0.0, color="#2c435f", linewidth=1.0, zorder=1)

        # 45° 方位角参考射线与刻度
        theta = np.linspace(0.0, 2.0 * np.pi, 360)
        for deg in range(0, 360, 45):
            rad = math.radians(deg)
            self.ax.plot(
                [0.0, 3.2 * math.cos(rad)],
                [0.0, 3.2 * math.sin(rad)],
                color="#1d2f46",
                linewidth=0.8,
                linestyle="--",
                zorder=1,
            )
            self.ax.text(
                3.32 * math.cos(rad),
                3.32 * math.sin(rad),
                f"{deg}°",
                color="#8ba4bf",
                fontsize=8,
                ha="center",
                va="center",
                zorder=2,
            )

        # 1m / 2m / 3m 范围环（动态重绘时保持清晰）
        self._draw_range_rings(self.view_radius_m)

        # 雷达原点标记
        self.ax.scatter([0.0], [0.0], s=55, c="#57e6b6", marker="^", zorder=6, label="LD06 原点")

    def _draw_range_rings(self, max_r: float) -> None:
        theta = np.linspace(0.0, 2.0 * np.pi, 360)
        rings = [r for r in config.DEFAULT_RANGE_RINGS_M if r <= max_r + 0.05]
        if max_r > 3.5:
            rings.append(5.0)
        for ring_m in rings:
            self.ax.plot(
                ring_m * np.cos(theta),
                ring_m * np.sin(theta),
                color="#2a4466",
                linewidth=1.1,
                linestyle=":",
                zorder=2,
            )
            self.ax.text(
                ring_m * math.cos(math.radians(32)),
                ring_m * math.sin(math.radians(32)),
                f"{ring_m:.0f}m",
                color="#76b7ff",
                fontsize=8,
                ha="left",
                va="bottom",
                zorder=3,
            )

    def _setup_scatter_artists(self) -> None:
        empty_xy = np.empty((0, 2), dtype=np.float32)
        empty_val = np.empty((0,), dtype=np.float32)

        # 1. 正常点云图层（按强度着色，固定 PathCollection，后续只更新 offsets 与 array）
        self.point_scatter = self.ax.scatter(
            empty_xy[:, 0] if len(empty_xy) else [],
            empty_xy[:, 1] if len(empty_xy) else [],
            c=empty_val,
            cmap="viridis",
            vmin=40,
            vmax=255,
            s=18,
            alpha=0.92,
            linewidths=0.0,
            zorder=4,
            label="点云(按强度着色)",
        )
        self.point_scatter.set_offsets(empty_xy)
        self.point_scatter.set_array(empty_val)

        # 2. 入侵告警高亮图层（与点云层共享完全相同的 self.ax.transData 变换！）
        self.alarm_scatter = self.ax.scatter(
            [],
            [],
            c="#ff3355",
            s=46,
            alpha=0.98,
            edgecolors="#ffd1d9",
            linewidths=0.8,
            zorder=7,
            label="告警入侵点",
        )
        self.alarm_scatter.set_offsets(empty_xy)

        # 3. 左上角实时 HUD 文本
        self.hud_text = self.ax.text(
            0.02,
            0.98,
            "等待 LD06 数据...",
            transform=self.ax.transAxes,
            va="top",
            ha="left",
            fontsize=9,
            color="#e6f1ff",
            bbox=dict(boxstyle="round,pad=0.45", facecolor="#101e33", edgecolor="#2f4b70", alpha=0.88),
            zorder=10,
        )

    def rebuild_zone_patch(self, zone: AlarmZone) -> None:
        """在共享坐标系中重建告警区域 Patch（圆形 / 扇形 / 多边形）。"""
        from matplotlib.patches import Circle, Polygon, Wedge

        self.zone = zone
        if self._zone_patch is not None:
            try:
                self._zone_patch.remove()
            except ValueError:
                pass
            self._zone_patch = None
        if self._zone_label_artist is not None:
            try:
                self._zone_label_artist.remove()
            except ValueError:
                pass
            self._zone_label_artist = None

        if isinstance(zone, CircleZone):
            patch = Circle(
                (zone.center_x_m, zone.center_y_m),
                zone.radius_m,
                facecolor="#ff3355",
                edgecolor="#ff5c77",
                linewidth=1.8,
                linestyle="--",
                alpha=0.12,
                zorder=3,
                label=f"告警区: {zone.name}",
            )
            lx, ly = zone.center_x_m, zone.center_y_m + zone.radius_m * 0.72
        elif isinstance(zone, SectorZone):
            patch = Wedge(
                (zone.center_x_m, zone.center_y_m),
                zone.radius_m,
                zone.start_angle_deg,
                zone.start_angle_deg + zone.span_deg,
                facecolor="#ff3355",
                edgecolor="#ff5c77",
                linewidth=1.8,
                linestyle="--",
                alpha=0.14,
                zorder=3,
                label=f"告警区: {zone.name}",
            )
            mid_rad = math.radians(zone.start_angle_deg + zone.span_deg * 0.5)
            lx = zone.center_x_m + zone.radius_m * 0.72 * math.cos(mid_rad)
            ly = zone.center_y_m + zone.radius_m * 0.72 * math.sin(mid_rad)
        elif isinstance(zone, PolygonZone):
            patch = Polygon(
                zone.vertices_m,
                closed=True,
                facecolor="#ff3355",
                edgecolor="#ff5c77",
                linewidth=1.8,
                linestyle="--",
                alpha=0.14,
                zorder=3,
                label=f"告警区: {zone.name}",
            )
            cx = sum(v[0] for v in zone.vertices_m) / len(zone.vertices_m)
            cy = sum(v[1] for v in zone.vertices_m) / len(zone.vertices_m)
            lx, ly = cx, cy
        else:
            return

        self._zone_patch = self.ax.add_patch(patch)
        self._zone_label_artist = self.ax.text(
            lx,
            ly,
            zone.name,
            color="#ff99aa",
            fontsize=8,
            ha="center",
            va="center",
            zorder=5,
        )
        self._apply_alarm_style(self._alarm_active)

    def _apply_alarm_style(self, triggered: bool) -> None:
        self._alarm_active = triggered
        if self._zone_patch is None:
            return
        if triggered:
            self._zone_patch.set_facecolor("#ff1e42")
            self._zone_patch.set_edgecolor("#ff2442")
            self._zone_patch.set_alpha(0.32)
            self._zone_patch.set_linewidth(2.6)
            if self._zone_label_artist is not None:
                self._zone_label_artist.set_color("#ff3b5c")
                self._zone_label_artist.set_fontweight("bold")
        else:
            self._zone_patch.set_facecolor("#ff3355")
            self._zone_patch.set_edgecolor("#ff5c77")
            self._zone_patch.set_alpha(0.12)
            self._zone_patch.set_linewidth(1.8)
            if self._zone_label_artist is not None:
                self._zone_label_artist.set_color("#ff99aa")
                self._zone_label_artist.set_fontweight("normal")

    def update_points(
        self,
        xy: np.ndarray,
        intensities: np.ndarray,
        alarm_xy: np.ndarray,
        *,
        alarm_triggered: bool,
        hud_text_str: str,
    ) -> None:
        """直接更新现有 scatter 的 offsets 与颜色映射，零重建开销。"""
        self.point_scatter.set_offsets(xy)
        self.point_scatter.set_array(intensities)
        self.alarm_scatter.set_offsets(alarm_xy)
        self._apply_alarm_style(alarm_triggered)
        if self.hud_text is not None:
            self.hud_text.set_text(hud_text_str)
            if alarm_triggered:
                self.hud_text.get_bbox_patch().set_edgecolor("#ff3355")
            else:
                self.hud_text.get_bbox_patch().set_edgecolor("#2f4b70")

    def reset_view(self) -> None:
        self.ax.set_xlim(-self.view_radius_m, self.view_radius_m)
        self.ax.set_ylim(-self.view_radius_m, self.view_radius_m)


class LD06VisualizerWindow:
    """PySide6 + Matplotlib 非阻塞实时点云可视化主窗口。"""

    def __init__(self, args: argparse.Namespace) -> None:
        from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg
        from matplotlib.figure import Figure
        from PySide6 import QtCore, QtGui, QtWidgets

        self.QtCore = QtCore
        self.QtGui = QtGui
        self.QtWidgets = QtWidgets
        self.args = args

        self.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication(sys.argv)
        self.window = QtWidgets.QMainWindow()
        self.window.setWindowTitle("LD06 激光雷达点云与区域安防可视化")
        self.window.resize(1280, 780)
        self.window.setStyleSheet(
            """
            QMainWindow, QWidget { background-color: #0b1220; color: #e6f1ff; font-family: "Microsoft YaHei UI", sans-serif; font-size: 12px; }
            QGroupBox { border: 1px solid #253952; border-radius: 6px; margin-top: 10px; padding-top: 8px; font-weight: bold; }
            QGroupBox::title { subcontrol-origin: margin; left: 10px; color: #7ec8ff; }
            QPushButton { background-color: #1c314d; border: 1px solid #33547d; border-radius: 4px; padding: 6px 10px; color: #e6f1ff; }
            QPushButton:hover { background-color: #29476e; }
            QPushButton:disabled { background-color: #142033; color: #6c8099; }
            QLineEdit, QComboBox, QDoubleSpinBox { background-color: #122036; border: 1px solid #2d4668; border-radius: 4px; padding: 4px 6px; color: #e6f1ff; }
            QTableWidget { background-color: #0f192b; gridline-color: #22354f; border: 1px solid #253952; }
            QHeaderView::section { background-color: #162740; color: #a7c0dc; border: none; padding: 4px; }
            """
        )

        # 点云 360° 桶缓冲区（720 桶 = 0.5° 分辨率，恒定内存不增长）
        self._scan_buckets: dict[int, tuple[float, float, float]] = {}
        self._latest_alarm_xy: np.ndarray = np.empty((0, 2), dtype=np.float32)
        self._alarm_active: bool = False
        self._latest_stats: ParserStats = ParserStats()
        self._source_label: str = "未启动"
        self._status_text: str = "就绪"
        self._event_log: list[AlarmEvent] = []
        self._seen_event_keys: set[tuple[str, int, int]] = set()

        # 后台线程通信队列
        self._packet_queue: Queue[StreamPacket] = Queue(maxsize=64)
        self._reader: LD06StreamReader | None = None
        self._current_zone: AlarmZone = build_alarm_zone(args)

        self._build_ui(Figure, FigureCanvasQTAgg)
        self._setup_interactions()

        # 定时刷新 UI（33 ms ≈ 30 FPS，绝不阻塞主线程）
        self._timer = QtCore.QTimer(self.window)
        self._timer.setInterval(33)
        self._timer.timeout.connect(self._poll_queue)
        self._timer.start()

        # 若启动参数指定了数据源，则自动启动后台读取线程
        self._autostart_from_args(args)

    def _build_ui(self, figure_cls: Any, canvas_cls: Any) -> None:
        QtWidgets = self.QtWidgets
        central = QtWidgets.QWidget()
        self.window.setCentralWidget(central)
        root_layout = QtWidgets.QHBoxLayout(central)
        root_layout.setContentsMargins(10, 10, 10, 10)
        root_layout.setSpacing(10)

        # ===== 左侧：控制 + HUD + 告警状态 + 告警事件日志 =====
        left_panel = QtWidgets.QVBoxLayout()
        left_panel.setSpacing(8)
        left_container = QtWidgets.QWidget()
        left_container.setFixedWidth(390)
        left_container.setLayout(left_panel)
        root_layout.addWidget(left_container)

        # 1. 数据源控制组
        src_group = QtWidgets.QGroupBox("数据源（ESP32-Nano 网关 / 串口 / 回放）")
        src_layout = QtWidgets.QGridLayout(src_group)

        self.port_combo = QtWidgets.QComboBox()
        self.port_combo.setEditable(True)
        self._refresh_ports()
        if self.args.port:
            self.port_combo.setCurrentText(self.args.port)
        refresh_btn = QtWidgets.QPushButton("刷新")
        refresh_btn.clicked.connect(self._refresh_ports)

        self.baud_spin = QtWidgets.QSpinBox()
        self.baud_spin.setRange(9600, 921600)
        self.baud_spin.setValue(self.args.baud)

        self.ble_edit = QtWidgets.QLineEdit(self.args.ble or "")
        self.ble_edit.setPlaceholderText("留空自动扫描 IoT-Nano-Gateway")

        self.btn_serial = QtWidgets.QPushButton("连接串口")
        self.btn_serial.clicked.connect(self._start_serial)
        self.btn_ble = QtWidgets.QPushButton("连接 BLE 网关")
        self.btn_ble.clicked.connect(self._start_ble)
        self.btn_replay = QtWidgets.QPushButton("打开回放文件")
        self.btn_replay.clicked.connect(self._choose_replay)
        self.btn_demo = QtWidgets.QPushButton("演示模式")
        self.btn_demo.clicked.connect(self._start_demo)
        self.btn_stop = QtWidgets.QPushButton("停止采集")
        self.btn_stop.clicked.connect(self._stop_reader)

        src_layout.addWidget(QtWidgets.QLabel("串口:"), 0, 0)
        src_layout.addWidget(self.port_combo, 0, 1)
        src_layout.addWidget(refresh_btn, 0, 2)
        src_layout.addWidget(QtWidgets.QLabel("波特率:"), 1, 0)
        src_layout.addWidget(self.baud_spin, 1, 1, 1, 2)
        src_layout.addWidget(QtWidgets.QLabel("BLE:"), 2, 0)
        src_layout.addWidget(self.ble_edit, 2, 1, 1, 2)
        src_layout.addWidget(self.btn_serial, 3, 0)
        src_layout.addWidget(self.btn_ble, 3, 1, 1, 2)
        src_layout.addWidget(self.btn_replay, 4, 0)
        src_layout.addWidget(self.btn_demo, 4, 1)
        src_layout.addWidget(self.btn_stop, 4, 2)
        left_panel.addWidget(src_group)

        # 2. 告警区域配置组
        zone_group = QtWidgets.QGroupBox("告警区域叠加（与点云共享坐标变换）")
        zone_layout = QtWidgets.QGridLayout(zone_group)

        self.zone_type_combo = QtWidgets.QComboBox()
        self.zone_type_combo.addItems(["circle", "sector", "polygon"])
        self.zone_type_combo.setCurrentText(self.args.zone_type)

        self.zone_radius_spin = QtWidgets.QDoubleSpinBox()
        self.zone_radius_spin.setRange(0.1, 8.0)
        self.zone_radius_spin.setSingleStep(0.1)
        self.zone_radius_spin.setValue(self.args.alarm_radius)

        self.btn_apply_zone = QtWidgets.QPushButton("应用告警区")
        self.btn_apply_zone.clicked.connect(self._apply_alarm_zone)

        zone_layout.addWidget(QtWidgets.QLabel("类型:"), 0, 0)
        zone_layout.addWidget(self.zone_type_combo, 0, 1)
        zone_layout.addWidget(QtWidgets.QLabel("半径(m):"), 0, 2)
        zone_layout.addWidget(self.zone_radius_spin, 0, 3)
        zone_layout.addWidget(self.btn_apply_zone, 1, 0, 1, 4)
        left_panel.addWidget(zone_group)

        # 3. 实时 HUD 与链路质量统计
        hud_group = QtWidgets.QGroupBox("实时 HUD 与链路质量（CC2530 → ESP32-Nano）")
        hud_layout = QtWidgets.QVBoxLayout(hud_group)

        self.alarm_banner = QtWidgets.QLabel("状态：正常（无目标侵入）")
        self.alarm_banner.setAlignment(self.QtCore.Qt.AlignmentFlag.AlignCenter)
        self.alarm_banner.setFixedHeight(38)
        self.alarm_banner.setStyleSheet(
            "background-color: #123828; color: #57e6b6; border: 1px solid #2b8a64; "
            "border-radius: 6px; font-size: 14px; font-weight: bold;"
        )
        hud_layout.addWidget(self.alarm_banner)

        self.hud_metrics_label = QtWidgets.QLabel("扫描频率: 0.00 Hz\n当前点云数: 0\n有效帧: 0 | CRC失败: 0 | 重同步: 0")
        self.hud_metrics_label.setStyleSheet("font-family: Consolas, monospace; color: #cde2fa; line-height: 1.45;")
        hud_layout.addWidget(self.hud_metrics_label)
        left_panel.addWidget(hud_group)

        # 4. 告警事件时间戳记录表
        event_group = QtWidgets.QGroupBox("告警事件记录（含时间戳）")
        event_layout = QtWidgets.QVBoxLayout(event_group)
        self.event_table = QtWidgets.QTableWidget(0, 5)
        self.event_table.setHorizontalHeaderLabels(["时间戳", "区域", "点数", "最近(m)", "扫描#"])
        self.event_table.horizontalHeader().setStretchLastSection(True)
        self.event_table.setEditTriggers(QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers)
        event_layout.addWidget(self.event_table)
        left_panel.addWidget(event_group, stretch=1)

        # ===== 右侧：Matplotlib 点云画布 =====
        right_layout = QtWidgets.QVBoxLayout()
        right_container = QtWidgets.QWidget()
        right_container.setLayout(right_layout)
        root_layout.addWidget(right_container, stretch=1)

        top_bar = QtWidgets.QHBoxLayout()
        self.status_label = QtWidgets.QLabel("提示：鼠标滚轮缩放，左键拖拽平移，按键 R 复位视图")
        self.status_label.setStyleSheet("color: #8fb0d1;")
        reset_btn = QtWidgets.QPushButton("复位视图 (R)")
        reset_btn.clicked.connect(self._reset_view)
        clear_btn = QtWidgets.QPushButton("清空点云")
        clear_btn.clicked.connect(self._clear_points)
        top_bar.addWidget(self.status_label, stretch=1)
        top_bar.addWidget(clear_btn)
        top_bar.addWidget(reset_btn)
        right_layout.addLayout(top_bar)

        self.figure = figure_cls(figsize=(7.6, 7.2), dpi=100, facecolor="#0b1220")
        self.ax = self.figure.add_subplot(111)
        self.figure.subplots_adjust(left=0.10, right=0.88, top=0.95, bottom=0.09)
        self.scene = PointCloudScene(self.ax, self._current_zone)

        # 强度色条
        cbar = self.figure.colorbar(self.scene.point_scatter, ax=self.ax, fraction=0.042, pad=0.02)
        cbar.set_label("反射强度 (Intensity)", color="#c6d6e8", fontsize=9)
        cbar.ax.tick_params(colors="#9eb3c8", labelsize=8)

        self.canvas = canvas_cls(self.figure)
        self.canvas.setFocusPolicy(self.QtCore.Qt.FocusPolicy.StrongFocus)
        right_layout.addWidget(self.canvas, stretch=1)

        self.window.closeEvent = self._on_close  # type: ignore[method-assign]

    def _setup_interactions(self) -> None:
        """绑定鼠标滚轮缩放、左键拖拽平移与快捷键 R 复位。"""
        self._dragging = False
        self._drag_last_px: tuple[float, float] | None = None

        def _on_scroll(event: Any) -> None:
            if event.inaxes != self.ax or event.xdata is None or event.ydata is None:
                return
            scale = 0.85 if event.button == "up" else 1.18
            x_min, x_max = self.ax.get_xlim()
            y_min, y_max = self.ax.get_ylim()
            cx, cy = float(event.xdata), float(event.ydata)
            new_w = max(0.4, min(24.0, (x_max - x_min) * scale))
            new_h = max(0.4, min(24.0, (y_max - y_min) * scale))
            rel_x = (cx - x_min) / (x_max - x_min)
            rel_y = (cy - y_min) / (y_max - y_min)
            self.ax.set_xlim(cx - rel_x * new_w, cx + (1.0 - rel_x) * new_w)
            self.ax.set_ylim(cy - rel_y * new_h, cy + (1.0 - rel_y) * new_h)
            self.canvas.draw_idle()

        def _on_press(event: Any) -> None:
            if event.inaxes == self.ax and event.button == 1 and event.x is not None and event.y is not None:
                self._dragging = True
                self._drag_last_px = (float(event.x), float(event.y))

        def _on_release(_event: Any) -> None:
            self._dragging = False
            self._drag_last_px = None

        def _on_move(event: Any) -> None:
            if not self._dragging or self._drag_last_px is None or event.inaxes != self.ax:
                return
            if event.x is None or event.y is None:
                return
            dx_px = float(event.x) - self._drag_last_px[0]
            dy_px = float(event.y) - self._drag_last_px[1]
            self._drag_last_px = (float(event.x), float(event.y))

            x_min, x_max = self.ax.get_xlim()
            y_min, y_max = self.ax.get_ylim()
            bbox = self.ax.bbox
            if bbox.width <= 0 or bbox.height <= 0:
                return
            dx_data = dx_px * (x_max - x_min) / bbox.width
            dy_data = dy_px * (y_max - y_min) / bbox.height
            self.ax.set_xlim(x_min - dx_data, x_max - dx_data)
            self.ax.set_ylim(y_min - dy_data, y_max - dy_data)
            self.canvas.draw_idle()

        def _on_key(event: Any) -> None:
            if event.key in ("r", "R"):
                self._reset_view()

        self.canvas.mpl_connect("scroll_event", _on_scroll)
        self.canvas.mpl_connect("button_press_event", _on_press)
        self.canvas.mpl_connect("button_release_event", _on_release)
        self.canvas.mpl_connect("motion_notify_event", _on_move)
        self.canvas.mpl_connect("key_press_event", _on_key)

    def _refresh_ports(self) -> None:
        current = self.port_combo.currentText()
        self.port_combo.clear()
        for device, desc in list_serial_ports():
            self.port_combo.addItem(f"{device} ({desc})" if desc else device, device)
        if current:
            self.port_combo.setCurrentText(current)

    def _selected_port_name(self) -> str:
        idx = self.port_combo.currentIndex()
        text = self.port_combo.currentText().strip()
        if idx >= 0 and self.port_combo.itemData(idx):
            return str(self.port_combo.itemData(idx))
        return text.split()[0] if text else ""

    def _stop_reader(self) -> None:
        if self._reader is not None:
            self._reader.stop()
            self._reader = None
        self._status_text = "已停止采集"
        self.status_label.setText(self._status_text)

    def _launch_reader(self, source: SourceConfig) -> None:
        self._stop_reader()
        self._scan_buckets.clear()
        self._latest_alarm_xy = np.empty((0, 2), dtype=np.float32)
        self._alarm_active = False
        self._reader = LD06StreamReader(
            source,
            self._packet_queue,
            alarm_zone_factory=lambda: self._current_zone,
        )
        self._reader.start()

    def _start_serial(self) -> None:
        port = self._selected_port_name()
        if not port:
            self.status_label.setText("请先选择或输入串口号（例如 COM17）")
            return
        self._launch_reader(SourceConfig(mode="serial", port=port, baudrate=int(self.baud_spin.value())))

    def _start_ble(self) -> None:
        addr = self.ble_edit.text().strip()
        self._launch_reader(SourceConfig(mode="ble", ble_address=addr))

    def _choose_replay(self) -> None:
        path, _ = self.QtWidgets.QFileDialog.getOpenFileName(
            self.window,
            "选择 LD06 原始字节回放文件",
            str(PROJECT_ROOT),
            "Binary Files (*.bin *.raw *.dat);;All Files (*)",
        )
        if path:
            self._launch_reader(SourceConfig(mode="replay", replay_path=path, replay_speed=self.args.replay_speed))

    def _start_demo(self) -> None:
        self._launch_reader(SourceConfig(mode="demo", demo_inject_errors=self.args.inject_errors))

    def _apply_alarm_zone(self) -> None:
        ns = argparse.Namespace(
            zone_type=self.zone_type_combo.currentText(),
            alarm_radius=float(self.zone_radius_spin.value()),
            sector_start=self.args.sector_start,
            sector_end=self.args.sector_end,
        )
        zone = build_alarm_zone(ns)
        self._current_zone = zone
        self.scene.rebuild_zone_patch(zone)
        if self._reader is not None:
            self._reader.set_alarm_zone(zone)
        self.canvas.draw_idle()

    def _reset_view(self) -> None:
        self.scene.reset_view()
        self.canvas.draw_idle()

    def _clear_points(self) -> None:
        self._scan_buckets.clear()
        self._latest_alarm_xy = np.empty((0, 2), dtype=np.float32)
        self.scene.update_points(
            np.empty((0, 2), dtype=np.float32),
            np.empty((0,), dtype=np.float32),
            self._latest_alarm_xy,
            alarm_triggered=False,
            hud_text_str="点云已清空",
        )
        self.canvas.draw_idle()

    def _autostart_from_args(self, args: argparse.Namespace) -> None:
        if args.port:
            self._launch_reader(SourceConfig(mode="serial", port=args.port, baudrate=args.baud))
        elif args.ble is not None:
            self._launch_reader(SourceConfig(mode="ble", ble_address=args.ble))
        elif args.replay:
            self._launch_reader(
                SourceConfig(
                    mode="replay",
                    replay_path=args.replay,
                    replay_speed=args.replay_speed,
                    replay_loop=args.loop,
                )
            )
        elif args.demo:
            self._launch_reader(SourceConfig(mode="demo", demo_inject_errors=args.inject_errors))

    def _append_alarm_event(self, event: AlarmEvent) -> None:
        key = (event.timestamp_iso, event.scan_index, event.frame_index)
        if key in self._seen_event_keys:
            return
        self._seen_event_keys.add(key)
        self._event_log.append(event)
        if len(self._event_log) > config.MAX_EVENT_HISTORY:
            self._event_log = self._event_log[-config.MAX_EVENT_HISTORY :]

        row = 0
        self.event_table.insertRow(row)
        short_time = event.timestamp_iso.split(" ")[-1]
        values = [
            short_time,
            event.zone_name,
            str(event.intruding_count),
            f"{event.min_distance_m:.2f}",
            str(event.scan_index),
        ]
        for col, text in enumerate(values):
            item = self.QtWidgets.QTableWidgetItem(text)
            if col == 0:
                item.setForeground(self.QtGui.QColor("#ff7a92"))
            self.event_table.setItem(row, col, item)
        if self.event_table.rowCount() > 200:
            self.event_table.removeRow(self.event_table.rowCount() - 1)

    def _poll_queue(self) -> None:
        latest_packet: StreamPacket | None = None
        all_frames: list[LD06Frame] = []
        alarm_events: list[AlarmEvent] = []
        any_alarm = False
        has_alarm_update = False

        while True:
            try:
                pkt = self._packet_queue.get_nowait()
            except Empty:
                break
            latest_packet = pkt
            if pkt.status_message:
                self._status_text = pkt.status_message
            if pkt.error_message:
                self._status_text = pkt.error_message
            if pkt.frames:
                all_frames.extend(pkt.frames)
            if pkt.stats.valid_frames > 0:
                self._latest_stats = pkt.stats
            if pkt.alarm_triggered:
                any_alarm = True
                has_alarm_update = True
            elif not any_alarm and pkt.stats.valid_frames > 0:
                has_alarm_update = True
            if pkt.alarm_event is not None:
                alarm_events.append(pkt.alarm_event)

        if latest_packet is not None:
            self._source_label = latest_packet.source_label

        if all_frames:
            for frame in all_frames:
                for pt in frame.points:
                    bucket = int(round(pt.angle_deg * 2.0)) % 720
                    if pt.is_valid:
                        self._scan_buckets[bucket] = (pt.x_m, pt.y_m, float(pt.intensity))
                    else:
                        self._scan_buckets.pop(bucket, None)

        if has_alarm_update:
            self._alarm_active = any_alarm
            if any_alarm and all_frames:
                intruding_xy: list[tuple[float, float]] = []
                for frame in all_frames:
                    for pt in frame.points:
                        if pt.is_valid and self._current_zone.contains(pt.x_m, pt.y_m):
                            intruding_xy.append((pt.x_m, pt.y_m))
                if intruding_xy:
                    self._latest_alarm_xy = np.asarray(intruding_xy, dtype=np.float32)
            elif not any_alarm:
                self._latest_alarm_xy = np.empty((0, 2), dtype=np.float32)

        for ev in alarm_events:
            self._append_alarm_event(ev)

        if all_frames or has_alarm_update or latest_packet is not None:
            if self._scan_buckets:
                values = np.asarray(list(self._scan_buckets.values()), dtype=np.float32)
                xy = values[:, :2]
                intensity = values[:, 2]
            else:
                xy = np.empty((0, 2), dtype=np.float32)
                intensity = np.empty((0,), dtype=np.float32)

            stats = self._latest_stats
            crc_pct = stats.crc_failure_rate * 100.0
            hud_str = (
                f"源: {self._source_label}\n"
                f"扫描频率: {stats.current_scan_hz:5.2f} Hz | 转速: {stats.last_speed_deg_s}°/s\n"
                f"点云数: {len(xy):4d} | 有效帧: {stats.valid_frames} | 扫描#: {stats.scan_count}\n"
                f"CRC失败: {stats.crc_failures} ({crc_pct:.2f}%) | 重同步: {stats.resync_count}\n"
                f"告警状态: {'【告警触发】' if self._alarm_active else '正常'}"
            )
            self.scene.update_points(
                xy,
                intensity,
                self._latest_alarm_xy,
                alarm_triggered=self._alarm_active,
                hud_text_str=hud_str,
            )

            now_str = datetime.now().strftime("%H:%M:%S")
            if self._alarm_active:
                self.alarm_banner.setText(f"【告警】检测到入侵点 ({now_str})")
                self.alarm_banner.setStyleSheet(
                    "background-color: #4d1020; color: #ff4d6d; border: 2px solid #ff3355; "
                    "border-radius: 6px; font-size: 14px; font-weight: bold;"
                )
            else:
                self.alarm_banner.setText(f"状态：正常（无目标侵入 {now_str}）")
                self.alarm_banner.setStyleSheet(
                    "background-color: #123828; color: #57e6b6; border: 1px solid #2b8a64; "
                    "border-radius: 6px; font-size: 14px; font-weight: bold;"
                )

            self.hud_metrics_label.setText(
                f"数据源: {self._source_label}\n"
                f"扫描频率: {stats.current_scan_hz:.2f} Hz  |  有效点云: {len(xy)}\n"
                f"有效帧: {stats.valid_frames}  |  扫描圈数: {stats.scan_count}\n"
                f"CRC 失败: {stats.crc_failures} ({crc_pct:.3f}%)  |  重同步: {stats.resync_count}"
            )
            self.status_label.setText(self._status_text)
            self.canvas.draw_idle()

    def _on_close(self, event: Any) -> None:
        self._timer.stop()
        self._stop_reader()
        event.accept()

    def run(self) -> int:
        self.window.show()
        return int(self.app.exec())


def render_headless_snapshot(args: argparse.Namespace) -> int:
    """无头离线渲染验证：复用同一 LD06Parser、AlarmMonitor 与 PointCloudScene 输出 PNG。"""
    import matplotlib

    matplotlib.use("Agg")
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg

    parser = LD06Parser()
    zone = build_alarm_zone(args)
    monitor = AlarmMonitor(zone)

    buckets: dict[int, tuple[float, float, float]] = {}
    alarm_xy_list: list[tuple[float, float]] = []
    alarm_triggered = False
    last_event: AlarmEvent | None = None

    if args.replay:
        raw = Path(args.replay).read_bytes()
        frames = parser.feed(raw)[: args.headless_frames]
    else:
        raw_stream = b"".join(
            generate_synthetic_frame(
                i,
                frames_per_scan=30,
                scan_hz=10.0,
                intruder_angle_deg=48.0,
                intruder_distance_mm=620,
            )
            for i in range(args.headless_frames)
        )
        frames = parser.feed(raw_stream)

    for frame in frames:
        for pt in frame.points:
            bucket = int(round(pt.angle_deg * 2.0)) % 720
            if pt.is_valid:
                buckets[bucket] = (pt.x_m, pt.y_m, float(pt.intensity))
            else:
                buckets.pop(bucket, None)
        ev = monitor.evaluate_frame(frame)
        if ev.triggered:
            alarm_triggered = True
            alarm_xy_list = [(p.x_m, p.y_m) for p in ev.intruding_points]
        if ev.event is not None:
            last_event = ev.event

    fig = Figure(figsize=(8.2, 7.6), dpi=120, facecolor="#0b1220")
    canvas = FigureCanvasAgg(fig)
    ax = fig.add_subplot(111)
    fig.subplots_adjust(left=0.10, right=0.87, top=0.96, bottom=0.09)
    scene = PointCloudScene(ax, zone)
    cbar = fig.colorbar(scene.point_scatter, ax=ax, fraction=0.042, pad=0.02)
    cbar.set_label("Intensity", color="#c6d6e8", fontsize=9)

    if buckets:
        arr = np.asarray(list(buckets.values()), dtype=np.float32)
        xy = arr[:, :2]
        intensity = arr[:, 2]
    else:
        xy = np.empty((0, 2), dtype=np.float32)
        intensity = np.empty((0,), dtype=np.float32)

    alarm_xy = np.asarray(alarm_xy_list, dtype=np.float32) if alarm_xy_list else np.empty((0, 2), dtype=np.float32)
    stats = parser.get_stats()
    hud_str = (
        f"扫描频率: {stats.current_scan_hz:.2f} Hz | 点云数: {len(xy)}\n"
        f"有效帧: {stats.valid_frames} | CRC失败: {stats.crc_failures} | 重同步: {stats.resync_count}\n"
        f"告警区: {zone.describe()}\n"
        f"告警状态: {'[ALARM] 触发入侵!' if alarm_triggered else '正常'}"
    )
    scene.update_points(xy, intensity, alarm_xy, alarm_triggered=alarm_triggered, hud_text_str=hud_str)

    if last_event is not None:
        short_ts = last_event.timestamp_iso.split(" ")[-1]
        banner = (
            f"[{short_ts}] 告警区={last_event.zone_name}({last_event.zone_type})  "
            f"入侵点数={last_event.intruding_count}  最近距离={last_event.min_distance_m:.3f}m\n"
            f"触发角={last_event.trigger_angle_deg:.2f}°  坐标=({last_event.trigger_x_m:.2f}, {last_event.trigger_y_m:.2f})m  "
            f"scan=#{last_event.scan_index}"
        )
        ax.text(
            0.02,
            0.02,
            banner,
            transform=ax.transAxes,
            va="bottom",
            ha="left",
            fontsize=8.5,
            color="#ff99aa",
            bbox=dict(boxstyle="round,pad=0.35", facecolor="#2e1019", edgecolor="#ff3355", alpha=0.92),
            zorder=11,
        )

    out_path = Path(args.save_snapshot)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, facecolor=fig.get_facecolor())
    print(
        f"Saved snapshot: {out_path} | valid_frames={stats.valid_frames}, "
        f"crc_failures={stats.crc_failures}, resyncs={stats.resync_count}, "
        f"points={len(xy)}, alarm={alarm_triggered}"
    )
    return 0


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="LD06 激光雷达点云与区域安防可视化工具")
    parser.add_argument("--port", type=str, default="", help="ESP32-Nano 对应串口（例如 COM17 或 /dev/ttyUSB0）")
    parser.add_argument("--baud", type=int, default=config.LD06_BAUDRATE, help="串口波特率（默认 230400）")
    parser.add_argument("--ble", nargs="?", const="", default=None, help="连接 ESP32-Nano BLE NUS 网关（可选 MAC 地址）")
    parser.add_argument("--replay", type=str, default="", help="离线回放录制的 LD06 原始二进制文件路径")
    parser.add_argument("--replay-speed", type=float, default=1.0, help="回放倍速（默认 1.0）")
    parser.add_argument("--loop", action="store_true", help="循环回放文件")
    parser.add_argument("--demo", action="store_true", help="启动内置实时模拟流")
    parser.add_argument("--inject-errors", action="store_true", help="演示模式注入损坏帧与伪帧头以验证重同步")
    parser.add_argument(
        "--zone-type",
        choices=("circle", "sector", "polygon"),
        default=config.DEFAULT_ALARM_ZONE_TYPE,
        help="告警区域类型（默认 circle）",
    )
    parser.add_argument(
        "--alarm-radius",
        type=float,
        default=config.DEFAULT_ALARM_RADIUS_M,
        help="告警区域半径（米，默认 1.0）",
    )
    parser.add_argument("--sector-start", type=float, default=config.DEFAULT_ALARM_SECTOR_ANGLES_DEG[0], help="扇形起始角(度)")
    parser.add_argument("--sector-end", type=float, default=config.DEFAULT_ALARM_SECTOR_ANGLES_DEG[1], help="扇形结束角(度)")
    parser.add_argument("--headless-frames", type=int, default=90, help="无头快照模式解析帧数")
    parser.add_argument("--save-snapshot", type=str, default="", help="保存无头渲染截图路径并退出（用于自动化验收）")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    if args.save_snapshot:
        return render_headless_snapshot(args)

    win = LD06VisualizerWindow(args)
    return win.run()


if __name__ == "__main__":
    raise SystemExit(main())
