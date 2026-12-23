#!/usr/bin/env python3
"""
RobStride 00 (RS00) 24V / 6.25A 综合测试小上位机 (PyQt5 + SocketCAN)

功能:
  - 自动探测电机通信协议 (Private 29-bit / MIT 11-bit / CANopen) 与 ID（零运动）
  - 24V / 6.25A 电源安全保护（电流/转矩/速度硬限幅 + VBUS 欠压/回生自动急停）
  - 一键 24V 静态体检 & 一键低速微动自检（测 VBUS 压降与反灌）
  - 全模式手动控制（运控 MIT / 位置 PP / 位置 CSP / 速度 / 电流 + 正弦测试）
  - 实时 4 通道波形绘制 + CSV 数据记录
  - 参数表一键全读与单参数写入
  - 原始 CAN TX/RX 报文监控
  - 空格键随时急停失能，窗口关闭自动失能
"""

from __future__ import annotations

import atexit
import collections
import csv
import math
import os
import signal
import sys
import threading
import time
from datetime import datetime
from typing import Deque, List, Optional

import can
from PyQt5 import QtCore, QtGui, QtWidgets

import matplotlib
matplotlib.use("Qt5Agg")
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure

from rs00_protocol import (
    MODE_STATE_NAMES,
    PARAM_TABLE,
    RS00_P_MAX,
    RS00_P_MIN,
    RUN_MODE_NAMES,
    SAFE_24V_DEFAULT_CURRENT_A,
    SAFE_24V_DEFAULT_TORQUE_NM,
    SAFE_24V_DEFAULT_VEL_RAD_S,
    SAFE_24V_MAX_CURRENT_A,
    SAFE_24V_MAX_TORQUE_NM,
    SAFE_24V_MAX_VEL_RAD_S,
    SAFE_24V_VBUS_WARN_HIGH,
    SAFE_24V_VBUS_WARN_LOW,
    DiscoveredMotor,
    MotorTelemetry,
    RobStride00Client,
    RunMode,
    SafeLimits,
    detect_can_defaults,
    list_serial_ports,
    list_socketcan_interfaces,
)


DARK_QSS = """
QMainWindow, QWidget {
    background-color: #181b20;
    color: #e4e8ef;
    font-family: "Microsoft YaHei", "Noto Sans CJK SC", "WenQuanYi Micro Hei", "DejaVu Sans", sans-serif;
    font-size: 13px;
}
QGroupBox {
    border: 1px solid #2e3440;
    border-radius: 6px;
    margin-top: 10px;
    padding-top: 8px;
    font-weight: bold;
    color: #93c5fd;
}
QGroupBox::title {
    subcontrol-origin: margin;
    left: 10px;
    padding: 0 6px;
}
QPushButton {
    background-color: #2b3240;
    border: 1px solid #3f495c;
    border-radius: 5px;
    padding: 6px 12px;
    color: #f1f5f9;
}
QPushButton:hover {
    background-color: #364152;
    border-color: #60a5fa;
}
QPushButton:pressed {
    background-color: #202733;
}
QPushButton:disabled {
    background-color: #1f232b;
    color: #64748b;
    border-color: #282d36;
}
QLineEdit, QSpinBox, QDoubleSpinBox, QComboBox {
    background-color: #111317;
    border: 1px solid #334155;
    border-radius: 4px;
    padding: 4px 6px;
    color: #f8fafc;
}
QTabWidget::pane {
    border: 1px solid #2e3440;
    border-radius: 4px;
}
QTabBar::tab {
    background-color: #222730;
    color: #cbd5e1;
    padding: 7px 14px;
    border-top-left-radius: 4px;
    border-top-right-radius: 4px;
    margin-right: 2px;
}
QTabBar::tab:selected {
    background-color: #2e3b4e;
    color: #ffffff;
    font-weight: bold;
}
QTableWidget {
    background-color: #111317;
    alternate-background-color: #161a20;
    gridline-color: #272d38;
    border: 1px solid #2e3440;
}
QHeaderView::section {
    background-color: #222730;
    color: #cbd5e1;
    padding: 5px;
    border: 1px solid #2e3440;
}
QPlainTextEdit {
    background-color: #0e1014;
    border: 1px solid #2e3440;
    font-family: "JetBrains Mono", "DejaVu Sans Mono", monospace;
    font-size: 12px;
    color: #d1fae5;
}
"""


class TelemetryPlotCanvas(FigureCanvas):
    """4-subplot live telemetry canvas (VBUS, Position, Velocity, Torque/Iq)."""

    def __init__(self, parent=None) -> None:
        self.fig = Figure(figsize=(7, 5.2), dpi=100, facecolor="#181b20")
        super().__init__(self.fig)
        self.setParent(parent)

        self.axes = []
        titles = [
            ("VBUS (V) [24V Safe Window: 21.5V - 28.5V]", "#38bdf8"),
            ("Position (rad)", "#34d399"),
            ("Velocity (rad/s)", "#fbbf24"),
            ("Torque (N*m) / Iq (A)", "#f472b6"),
        ]
        self.lines = []
        self.extra_line = None

        for i, (title, color) in enumerate(titles, 1):
            ax = self.fig.add_subplot(4, 1, i, facecolor="#101318")
            ax.set_title(title, fontsize=9, color="#cbd5e1", loc="left", pad=2)
            ax.tick_params(colors="#94a3b8", labelsize=8)
            for spine in ax.spines.values():
                spine.set_color("#334155")
            ax.grid(True, color="#252c38", linestyle="--", linewidth=0.6)
            (line,) = ax.plot([], [], color=color, linewidth=1.4)
            self.axes.append(ax)
            self.lines.append(line)

        # VBUS safety reference lines
        self.axes[0].axhline(24.0, color="#22c55e", linestyle=":", linewidth=0.9, alpha=0.7)
        self.axes[0].axhline(SAFE_24V_VBUS_WARN_LOW, color="#f59e0b", linestyle="--", linewidth=0.9, alpha=0.8)
        self.axes[0].axhline(SAFE_24V_VBUS_WARN_HIGH, color="#ef4444", linestyle="--", linewidth=0.9, alpha=0.8)
        self.axes[0].set_ylim(18.0, 32.0)

        # Secondary Iq line on subplot 4
        (self.extra_line,) = self.axes[3].plot([], [], color="#a78bfa", linewidth=1.1, linestyle="--", label="Iq (A)")

        self.fig.tight_layout(pad=0.8, h_pad=0.6)

    def update_data(
        self,
        ts: List[float],
        vbus: List[float],
        pos: List[float],
        vel: List[float],
        trq: List[float],
        iq: List[float],
    ) -> None:
        if not ts:
            return
        t0 = ts[-1]
        x = [t - t0 for t in ts]
        series = [vbus, pos, vel, trq]
        for i, (ax, line, y) in enumerate(zip(self.axes, self.lines, series)):
            line.set_data(x, y)
            ax.set_xlim(min(-15.0, x[0] if x else -15.0), 0.2)
            if i == 0:
                valid = [v for v in y if v > 0.1]
                if valid:
                    lo = min(19.0, min(valid) - 1.5)
                    hi = max(30.0, max(valid) + 1.5)
                    ax.set_ylim(lo, hi)
            else:
                if y:
                    ymin, ymax = min(y), max(y)
                    span = max(0.5, (ymax - ymin) * 0.25)
                    ax.set_ylim(ymin - span, ymax + span)

        self.extra_line.set_data(x, iq)
        self.draw_idle()


class RobStride00Window(QtWidgets.QMainWindow):
    sig_log = QtCore.pyqtSignal(str)
    sig_can_frame = QtCore.pyqtSignal(str)
    sig_scan_done = QtCore.pyqtSignal(list)
    sig_health_done = QtCore.pyqtSignal(bool)
    sig_watchdog = QtCore.pyqtSignal(str)

    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("RobStride 00 (RS00) 24V / 6.25A 测试小上位机")
        self.resize(1280, 820)

        def_bustype, def_channel = detect_can_defaults()
        self.client = RobStride00Client(channel=def_channel, bustype=def_bustype, safe_limits=SafeLimits())
        self.client.add_frame_listener(self._on_can_frame_thread)
        self.client.set_watchdog_callback(lambda msg: self.sig_watchdog.emit(msg))

        # Rolling plot buffers (last 300 samples)
        self.buf_max = 300
        self.buf_t: Deque[float] = collections.deque(maxlen=self.buf_max)
        self.buf_vbus: Deque[float] = collections.deque(maxlen=self.buf_max)
        self.buf_pos: Deque[float] = collections.deque(maxlen=self.buf_max)
        self.buf_vel: Deque[float] = collections.deque(maxlen=self.buf_max)
        self.buf_trq: Deque[float] = collections.deque(maxlen=self.buf_max)
        self.buf_iq: Deque[float] = collections.deque(maxlen=self.buf_max)

        # CSV recording
        self._csv_file = None
        self._csv_writer = None

        # Periodic MIT / Sine streaming state
        self._stream_active = False
        self._sine_active = False
        self._sine_t0 = 0.0
        self._sine_center = 0.0
        self._poll_counter = 0

        self._build_ui()
        self._connect_signals()

        # UI refresh & telemetry polling timer (10 Hz)
        self.ui_timer = QtCore.QTimer(self)
        self.ui_timer.setInterval(100)
        self.ui_timer.timeout.connect(self._on_ui_tick)
        self.ui_timer.start()

        # High-rate MIT/Motion stream timer (40 Hz)
        self.stream_timer = QtCore.QTimer(self)
        self.stream_timer.setInterval(25)
        self.stream_timer.timeout.connect(self._on_stream_tick)
        self.stream_timer.start()

        # Spacebar Emergency Stop shortcut
        estop_sc = QtWidgets.QShortcut(QtGui.QKeySequence(QtCore.Qt.Key_Space), self)
        estop_sc.activated.connect(self.on_estop)

        atexit.register(self._safe_shutdown)

        # Auto-connect can0 if present
        QtCore.QTimer.singleShot(250, self._try_auto_connect)

    # ------------------------------------------------------------------
    # UI Construction
    # ------------------------------------------------------------------

    def _build_ui(self) -> None:
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        root = QtWidgets.QVBoxLayout(central)
        root.setSpacing(8)

        # 1. Top Connection & Safety Toolbar
        top_bar = QtWidgets.QHBoxLayout()
        top_bar.addWidget(QtWidgets.QLabel("后端:"))
        self.combo_bustype = QtWidgets.QComboBox()
        if sys.platform.startswith("win"):
            self.combo_bustype.addItems(["pcan", "gs_usb"])
        else:
            self.combo_bustype.addItems(["socketcan"])
        if self.combo_bustype.findText(self.client.bustype) >= 0:
            self.combo_bustype.setCurrentText(self.client.bustype)
        self.combo_bustype.setFixedWidth(96)
        self.combo_bustype.currentTextChanged.connect(self._on_bustype_changed)
        top_bar.addWidget(self.combo_bustype)

        top_bar.addWidget(QtWidgets.QLabel("接口:"))
        self.combo_channel = QtWidgets.QComboBox()
        self.combo_channel.setEditable(True)
        self.combo_channel.setMinimumWidth(165)
        self.combo_channel.setMaximumWidth(235)
        top_bar.addWidget(self.combo_channel)

        self.btn_refresh_ports = QtWidgets.QPushButton("刷新")
        self.btn_refresh_ports.setToolTip("重新扫描可用的串口 / CAN 接口")
        self.btn_refresh_ports.setFixedWidth(52)
        self.btn_refresh_ports.clicked.connect(lambda: self._populate_channels(self.combo_bustype.currentText()))
        top_bar.addWidget(self.btn_refresh_ports)

        self._populate_channels(self.client.bustype, preferred=self.client.channel)

        self.btn_connect = QtWidgets.QPushButton("连接 CAN")
        self.btn_connect.clicked.connect(self.on_toggle_connect)
        top_bar.addWidget(self.btn_connect)

        self.btn_scan = QtWidgets.QPushButton("一键扫描协议 & ID (零运动)")
        self.btn_scan.setStyleSheet("background-color: #1d4ed8; font-weight: bold;")
        self.btn_scan.clicked.connect(self.on_scan_bus)
        top_bar.addWidget(self.btn_scan)

        top_bar.addWidget(QtWidgets.QLabel("协议:"))
        self.combo_proto = QtWidgets.QComboBox()
        self.combo_proto.addItems(["Private", "MIT"])
        self.combo_proto.currentTextChanged.connect(self.on_motor_target_changed)
        top_bar.addWidget(self.combo_proto)

        top_bar.addWidget(QtWidgets.QLabel("电机 ID:"))
        self.spin_motor_id = QtWidgets.QSpinBox()
        self.spin_motor_id.setRange(1, 127)
        self.spin_motor_id.setValue(127)
        self.spin_motor_id.valueChanged.connect(self.on_motor_target_changed)
        top_bar.addWidget(self.spin_motor_id)

        self.chk_24v_guard = QtWidgets.QCheckBox("24V/6.25A 安全保护 (限流≤3.5A 限速≤12.5rad/s)")
        self.chk_24v_guard.setChecked(True)
        self.chk_24v_guard.setStyleSheet("color: #4ade80; font-weight: bold;")
        self.chk_24v_guard.stateChanged.connect(self.on_guard_toggled)
        top_bar.addWidget(self.chk_24v_guard)

        top_bar.addStretch(1)

        self.btn_estop = QtWidgets.QPushButton("急停 / 失能 (SPACE)")
        self.btn_estop.setMinimumWidth(170)
        self.btn_estop.setMinimumHeight(36)
        self.btn_estop.setStyleSheet(
            "background-color: #dc2626; color: white; font-size: 14px; font-weight: bold; border: 2px solid #fca5a5;"
        )
        self.btn_estop.clicked.connect(self.on_estop)
        top_bar.addWidget(self.btn_estop)

        root.addLayout(top_bar)

        # 2. Main Split Area
        splitter = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        root.addWidget(splitter, 1)

        # ---- Left Column: Telemetry + 24V Diagnostics + Basic Actions ----
        left_w = QtWidgets.QWidget()
        left_w.setMinimumWidth(340)
        left_w.setMaximumWidth(420)
        left_l = QtWidgets.QVBoxLayout(left_w)
        left_l.setContentsMargins(0, 0, 0, 0)

        # Status Card
        grp_stat = QtWidgets.QGroupBox("实时遥测与 24V 电源状态")
        form = QtWidgets.QFormLayout(grp_stat)
        self.lbl_conn = self._make_val_label("未连接", "#f87171")
        self.lbl_uid = self._make_val_label("-", "#94a3b8")
        self.lbl_run_mode = self._make_val_label("未知", "#cbd5e1")
        self.lbl_mode_state = self._make_val_label("Reset (失能)", "#cbd5e1")
        self.lbl_vbus = self._make_val_label("--.- V", "#38bdf8", big=True)
        self.lbl_pos = self._make_val_label("0.000 rad (0.0°)", "#34d399")
        self.lbl_vel = self._make_val_label("0.00 rad/s (0.0 rpm)", "#fbbf24")
        self.lbl_trq_iq = self._make_val_label("0.00 N·m | Iq -- A", "#f472b6")
        self.lbl_temp = self._make_val_label("--.- °C", "#e2e8f0")
        self.lbl_fault = self._make_val_label("无故障", "#4ade80")

        form.addRow("连接/通信:", self.lbl_conn)
        form.addRow("MCU UID:", self.lbl_uid)
        form.addRow("运行模式(0x7005):", self.lbl_run_mode)
        form.addRow("驱动状态:", self.lbl_mode_state)
        form.addRow("母线电压 VBUS:", self.lbl_vbus)
        form.addRow("机械位置:", self.lbl_pos)
        form.addRow("输出转速:", self.lbl_vel)
        form.addRow("转矩 / Iq:", self.lbl_trq_iq)
        form.addRow("驱动温度:", self.lbl_temp)
        form.addRow("故障状态:", self.lbl_fault)
        left_l.addWidget(grp_stat)

        # Basic Motor Control Buttons
        grp_basic = QtWidgets.QGroupBox("基础操作")
        grid_b = QtWidgets.QGridLayout(grp_basic)
        self.btn_enable = QtWidgets.QPushButton("使能电机 (Enable)")
        self.btn_enable.setStyleSheet("background-color: #15803d; font-weight: bold;")
        self.btn_enable.clicked.connect(self.on_enable)

        self.btn_disable = QtWidgets.QPushButton("失能停止 (Disable)")
        self.btn_disable.setStyleSheet("background-color: #b45309; font-weight: bold;")
        self.btn_disable.clicked.connect(self.on_disable)

        self.btn_clear_fault = QtWidgets.QPushButton("清除故障")
        self.btn_clear_fault.clicked.connect(self.on_clear_fault)

        self.btn_set_zero = QtWidgets.QPushButton("设当前位置为零点")
        self.btn_set_zero.clicked.connect(self.on_set_zero)

        self.btn_poll_now = QtWidgets.QPushButton("立即刷新遥测")
        self.btn_poll_now.clicked.connect(self.on_poll_once)

        self.chk_auto_poll = QtWidgets.QCheckBox("后台持续轮询 VBUS/位置 (5Hz)")
        self.chk_auto_poll.setChecked(True)

        grid_b.addWidget(self.btn_enable, 0, 0)
        grid_b.addWidget(self.btn_disable, 0, 1)
        grid_b.addWidget(self.btn_clear_fault, 1, 0)
        grid_b.addWidget(self.btn_set_zero, 1, 1)
        grid_b.addWidget(self.btn_poll_now, 2, 0)
        grid_b.addWidget(self.chk_auto_poll, 2, 1)
        left_l.addWidget(grp_basic)

        # 24V Self-Test Panel
        grp_diag = QtWidgets.QGroupBox("24V / 6.25A 专项验证")
        diag_l = QtWidgets.QVBoxLayout(grp_diag)
        self.btn_check_static = QtWidgets.QPushButton("① 一键 24V 静态体检 (零运动，最安全)")
        self.btn_check_static.setStyleSheet("background-color: #0369a1; font-weight: bold;")
        self.btn_check_static.clicked.connect(lambda: self.on_run_health_check(False))

        self.btn_check_motion = QtWidgets.QPushButton("② 一键 24V 微动综合测试 (±28.6° 测压降)")
        self.btn_check_motion.setStyleSheet("background-color: #7c3aed; font-weight: bold;")
        self.btn_check_motion.clicked.connect(lambda: self.on_run_health_check(True))

        diag_l.addWidget(self.btn_check_static)
        diag_l.addWidget(self.btn_check_motion)
        left_l.addWidget(grp_diag)

        # Log Box
        grp_log = QtWidgets.QGroupBox("诊断与操作日志")
        log_l = QtWidgets.QVBoxLayout(grp_log)
        self.txt_log = QtWidgets.QPlainTextEdit()
        self.txt_log.setReadOnly(True)
        self.txt_log.setMaximumBlockCount(400)
        log_l.addWidget(self.txt_log)
        left_l.addWidget(grp_log, 1)

        splitter.addWidget(left_w)

        # ---- Right Column: Tabs (Plots, Control Modes, Params, Raw CAN) ----
        self.tabs = QtWidgets.QTabWidget()
        splitter.addWidget(self.tabs)
        splitter.setSizes([380, 880])

        self._build_tab_plot()
        self._build_tab_control()
        self._build_tab_params()
        self._build_tab_can_monitor()

    def _make_val_label(self, text: str, color: str, big: bool = False) -> QtWidgets.QLabel:
        lbl = QtWidgets.QLabel(text)
        size = "18px" if big else "13px"
        lbl.setStyleSheet(f"color: {color}; font-weight: bold; font-size: {size};")
        return lbl

    def _build_tab_plot(self) -> None:
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)

        bar = QtWidgets.QHBoxLayout()
        self.btn_csv = QtWidgets.QPushButton("开始录制 CSV")
        self.btn_csv.clicked.connect(self.on_toggle_csv)
        bar.addWidget(self.btn_csv)

        btn_clr = QtWidgets.QPushButton("清空波形")
        btn_clr.clicked.connect(self.on_clear_plot)
        bar.addWidget(btn_clr)

        self.lbl_csv_status = QtWidgets.QLabel("未录制")
        self.lbl_csv_status.setStyleSheet("color: #94a3b8;")
        bar.addWidget(self.lbl_csv_status)
        bar.addStretch(1)
        lay.addLayout(bar)

        self.plot_canvas = TelemetryPlotCanvas(w)
        lay.addWidget(self.plot_canvas, 1)
        self.tabs.addTab(w, "实时波形 & 数据记录")

    def _build_tab_control(self) -> None:
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)

        # Mode Switch Banner (Private Protocol)
        grp_mode = QtWidgets.QGroupBox("1. 切换控制模式 (安全流程: 自动先失能 -> 写 0x7005 -> 写 24V 限幅)")
        hm = QtWidgets.QHBoxLayout(grp_mode)
        self.combo_run_mode = QtWidgets.QComboBox()
        for k, name in RUN_MODE_NAMES.items():
            self.combo_run_mode.addItem(name, k)
        hm.addWidget(self.combo_run_mode, 1)

        btn_apply_mode = QtWidgets.QPushButton("切换模式并应用 24V 限幅")
        btn_apply_mode.setStyleSheet("background-color: #1d4ed8; font-weight: bold;")
        btn_apply_mode.clicked.connect(self.on_switch_run_mode)
        hm.addWidget(btn_apply_mode)
        lay.addWidget(grp_mode)

        # Sub-panels in a 2x2 grid
        grid = QtWidgets.QGridLayout()
        lay.addLayout(grid, 1)

        # Panel A: Position Mode (PP / CSP)
        grp_pos = QtWidgets.QGroupBox("位置模式 (PP=1 / CSP=5)")
        fl_p = QtWidgets.QFormLayout(grp_pos)
        self.sp_pos_target = QtWidgets.QDoubleSpinBox()
        self.sp_pos_target.setRange(RS00_P_MIN, RS00_P_MAX)
        self.sp_pos_target.setSingleStep(0.2)
        self.sp_pos_target.setDecimals(3)
        self.sp_pos_target.setSuffix(" rad")

        self.sp_pos_spd = QtWidgets.QDoubleSpinBox()
        self.sp_pos_spd.setRange(0.2, 33.0)
        self.sp_pos_spd.setValue(3.0)
        self.sp_pos_spd.setSuffix(" rad/s")

        self.sp_pos_cur = QtWidgets.QDoubleSpinBox()
        self.sp_pos_cur.setRange(0.2, 10.0)
        self.sp_pos_cur.setValue(SAFE_24V_DEFAULT_CURRENT_A)
        self.sp_pos_cur.setSuffix(" A")

        fl_p.addRow("目标位置 (0x7016):", self.sp_pos_target)
        fl_p.addRow("速度限制 (0x7017):", self.sp_pos_spd)
        fl_p.addRow("电流限制 (0x7018):", self.sp_pos_cur)

        btn_send_pos = QtWidgets.QPushButton("发送位置指令")
        btn_send_pos.setStyleSheet("background-color: #047857; font-weight: bold;")
        btn_send_pos.clicked.connect(self.on_send_position)
        fl_p.addRow(btn_send_pos)

        jog_row = QtWidgets.QHBoxLayout()
        for deg in (-90, -30, 0, 30, 90):
            label = "归零 0°" if deg == 0 else f"{deg:+d}°"
            b = QtWidgets.QPushButton(label)
            b.clicked.connect(lambda _, d=deg: self.on_jog_deg(d))
            jog_row.addWidget(b)
        fl_p.addRow("快捷微动:", jog_row)
        grid.addWidget(grp_pos, 0, 0)

        # Panel B: Velocity Mode (2)
        grp_vel = QtWidgets.QGroupBox("速度模式 (Velocity=2，24V 建议 ≤12 rad/s ≈ 115 rpm)")
        fl_v = QtWidgets.QFormLayout(grp_vel)
        self.sp_vel_target = QtWidgets.QDoubleSpinBox()
        self.sp_vel_target.setRange(-33.0, 33.0)
        self.sp_vel_target.setSingleStep(1.0)
        self.sp_vel_target.setValue(2.0)
        self.sp_vel_target.setSuffix(" rad/s")

        self.sp_vel_cur = QtWidgets.QDoubleSpinBox()
        self.sp_vel_cur.setRange(0.2, 10.0)
        self.sp_vel_cur.setValue(SAFE_24V_DEFAULT_CURRENT_A)
        self.sp_vel_cur.setSuffix(" A")

        self.lbl_vel_rpm_hint = QtWidgets.QLabel("≈ 19.1 rpm")
        self.sp_vel_target.valueChanged.connect(
            lambda v: self.lbl_vel_rpm_hint.setText(f"≈ {v * 60.0 / (2 * math.pi):.1f} rpm")
        )

        fl_v.addRow("目标转速 (0x700A):", self.sp_vel_target)
        fl_v.addRow("对应 RPM:", self.lbl_vel_rpm_hint)
        fl_v.addRow("电流限制 (0x7018):", self.sp_vel_cur)

        vel_btns = QtWidgets.QHBoxLayout()
        b_sv = QtWidgets.QPushButton("发送速度")
        b_sv.setStyleSheet("background-color: #047857; font-weight: bold;")
        b_sv.clicked.connect(self.on_send_velocity)
        b_zv = QtWidgets.QPushButton("速度归零 (0)")
        b_zv.clicked.connect(lambda: self.on_send_velocity(zero=True))
        vel_btns.addWidget(b_sv)
        vel_btns.addWidget(b_zv)
        fl_v.addRow(vel_btns)
        grid.addWidget(grp_vel, 0, 1)

        # Panel C: Current Mode (3)
        grp_cur = QtWidgets.QGroupBox("电流 / 力矩模式 (Current=3，24V/6.25A 限幅 ≤3.5A)")
        fl_c = QtWidgets.QFormLayout(grp_cur)
        self.sp_iq_target = QtWidgets.QDoubleSpinBox()
        self.sp_iq_target.setRange(-10.0, 10.0)
        self.sp_iq_target.setSingleStep(0.1)
        self.sp_iq_target.setDecimals(2)
        self.sp_iq_target.setValue(0.30)
        self.sp_iq_target.setSuffix(" A")

        self.lbl_iq_torque_hint = QtWidgets.QLabel("理论转矩 ≈ 0.44 N·m (Kt=1.48)")
        self.sp_iq_target.valueChanged.connect(
            lambda v: self.lbl_iq_torque_hint.setText(f"理论转矩 ≈ {v * 1.48:.2f} N·m (Kt=1.48)")
        )

        fl_c.addRow("目标 Iq (0x7006):", self.sp_iq_target)
        fl_c.addRow("估算转矩:", self.lbl_iq_torque_hint)

        cur_btns = QtWidgets.QHBoxLayout()
        b_sc = QtWidgets.QPushButton("发送电流")
        b_sc.setStyleSheet("background-color: #047857; font-weight: bold;")
        b_sc.clicked.connect(self.on_send_current)
        b_zc = QtWidgets.QPushButton("电流归零 (0 A)")
        b_zc.clicked.connect(lambda: self.on_send_current(zero=True))
        cur_btns.addWidget(b_sc)
        cur_btns.addWidget(b_zc)
        fl_c.addRow(cur_btns)
        grid.addWidget(grp_cur, 1, 0)

        # Panel D: MIT / Motion Control (Private Type 1 or MIT 11-bit)
        grp_mit = QtWidgets.QGroupBox("运控 / MIT 阻抗控制 (Type 1 或 MIT 11-bit)")
        fl_m = QtWidgets.QFormLayout(grp_mit)
        self.sp_mit_p = QtWidgets.QDoubleSpinBox()
        self.sp_mit_p.setRange(RS00_P_MIN, RS00_P_MAX)
        self.sp_mit_p.setSingleStep(0.2)
        self.sp_mit_p.setSuffix(" rad")

        self.sp_mit_v = QtWidgets.QDoubleSpinBox()
        self.sp_mit_v.setRange(-33.0, 33.0)
        self.sp_mit_v.setSuffix(" rad/s")

        self.sp_mit_kp = QtWidgets.QDoubleSpinBox()
        self.sp_mit_kp.setRange(0.0, 500.0)
        self.sp_mit_kp.setValue(10.0)

        self.sp_mit_kd = QtWidgets.QDoubleSpinBox()
        self.sp_mit_kd.setRange(0.0, 5.0)
        self.sp_mit_kd.setSingleStep(0.1)
        self.sp_mit_kd.setValue(0.8)

        self.sp_mit_t = QtWidgets.QDoubleSpinBox()
        self.sp_mit_t.setRange(-14.0, 14.0)
        self.sp_mit_t.setSingleStep(0.2)
        self.sp_mit_t.setSuffix(" N·m")

        fl_m.addRow("位置 p:", self.sp_mit_p)
        fl_m.addRow("速度 v:", self.sp_mit_v)
        fl_m.addRow("刚度 Kp:", self.sp_mit_kp)
        fl_m.addRow("阻尼 Kd:", self.sp_mit_kd)
        fl_m.addRow("前馈力矩 τ:", self.sp_mit_t)

        mit_btns = QtWidgets.QHBoxLayout()
        b_mit_once = QtWidgets.QPushButton("单次发送")
        b_mit_once.clicked.connect(self.on_send_mit_once)
        self.btn_mit_stream = QtWidgets.QPushButton("开启 40Hz 连续发帧")
        self.btn_mit_stream.setCheckable(True)
        self.btn_mit_stream.clicked.connect(self.on_toggle_mit_stream)
        self.btn_sine = QtWidgets.QPushButton("正弦跟踪测试 (±0.5rad, 0.5Hz)")
        self.btn_sine.setCheckable(True)
        self.btn_sine.clicked.connect(self.on_toggle_sine)
        mit_btns.addWidget(b_mit_once)
        mit_btns.addWidget(self.btn_mit_stream)
        fl_m.addRow(mit_btns)
        fl_m.addRow(self.btn_sine)
        grid.addWidget(grp_mit, 1, 1)

        self.tabs.addTab(w, "全模式控制测试")

    def _build_tab_params(self) -> None:
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)

        top = QtWidgets.QHBoxLayout()
        btn_read_all = QtWidgets.QPushButton("读取全部参数 (0x7005 ~ 0x7025)")
        btn_read_all.setStyleSheet("background-color: #0369a1; font-weight: bold;")
        btn_read_all.clicked.connect(self.on_read_all_params)
        top.addWidget(btn_read_all)

        top.addWidget(QtWidgets.QLabel("写入参数:"))
        self.combo_param_write = QtWidgets.QComboBox()
        for idx, spec in PARAM_TABLE.items():
            if "W" in spec.access:
                self.combo_param_write.addItem(f"0x{idx:04X} {spec.name} ({spec.unit})", idx)
        top.addWidget(self.combo_param_write)

        self.edit_param_val = QtWidgets.QLineEdit("0")
        self.edit_param_val.setFixedWidth(90)
        top.addWidget(self.edit_param_val)

        btn_w = QtWidgets.QPushButton("写入")
        btn_w.clicked.connect(self.on_write_single_param)
        top.addWidget(btn_w)
        top.addStretch(1)
        lay.addLayout(top)

        self.tbl_params = QtWidgets.QTableWidget(len(PARAM_TABLE), 6)
        self.tbl_params.setHorizontalHeaderLabels(["索引", "名称", "类型", "当前值", "单位", "说明"])
        self.tbl_params.setAlternatingRowColors(True)
        self.tbl_params.horizontalHeader().setStretchLastSection(True)
        for row, (idx, spec) in enumerate(PARAM_TABLE.items()):
            self.tbl_params.setItem(row, 0, QtWidgets.QTableWidgetItem(f"0x{idx:04X}"))
            self.tbl_params.setItem(row, 1, QtWidgets.QTableWidgetItem(spec.name))
            self.tbl_params.setItem(row, 2, QtWidgets.QTableWidgetItem(f"{spec.dtype} ({spec.access})"))
            self.tbl_params.setItem(row, 3, QtWidgets.QTableWidgetItem("--"))
            self.tbl_params.setItem(row, 4, QtWidgets.QTableWidgetItem(spec.unit))
            self.tbl_params.setItem(row, 5, QtWidgets.QTableWidgetItem(spec.desc))
        self.tbl_params.resizeColumnsToContents()
        lay.addWidget(self.tbl_params, 1)

        self.tabs.addTab(w, "参数表读写 (Private)")

    def _build_tab_can_monitor(self) -> None:
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)

        top = QtWidgets.QHBoxLayout()
        self.chk_can_mon = QtWidgets.QCheckBox("启用原始 CAN 帧打印")
        self.chk_can_mon.setChecked(True)
        top.addWidget(self.chk_can_mon)
        btn_clr = QtWidgets.QPushButton("清空")
        btn_clr.clicked.connect(lambda: self.txt_can.clear())
        top.addWidget(btn_clr)
        top.addStretch(1)
        lay.addLayout(top)

        self.txt_can = QtWidgets.QPlainTextEdit()
        self.txt_can.setReadOnly(True)
        self.txt_can.setMaximumBlockCount(500)
        lay.addWidget(self.txt_can, 1)

        self.tabs.addTab(w, "原始 CAN 报文监控")

    def _connect_signals(self) -> None:
        self.sig_log.connect(self._append_log)
        self.sig_can_frame.connect(self._append_can_frame)
        self.sig_scan_done.connect(self._on_scan_done)
        self.sig_health_done.connect(self._on_health_done)
        self.sig_watchdog.connect(self._on_watchdog_trip)

    # ------------------------------------------------------------------
    # Logging & Safe Shutdown
    # ------------------------------------------------------------------

    def _append_log(self, text: str) -> None:
        ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        self.txt_log.appendPlainText(f"[{ts}] {text}")

    def _on_can_frame_thread(self, direction: str, msg: can.Message) -> None:
        if not self.chk_can_mon.isChecked():
            return
        ext = "EXT" if msg.is_extended_id else "STD"
        id_str = f"0x{msg.arbitration_id:08X}" if msg.is_extended_id else f"0x{msg.arbitration_id:03X}"
        data_hex = " ".join(f"{b:02X}" for b in msg.data)
        extra = ""
        if msg.is_extended_id:
            ct = (msg.arbitration_id >> 24) & 0x1F
            extra = f" [Type={ct}]"
        self.sig_can_frame.emit(f"{direction} {ext} {id_str} [{len(msg.data)}] {data_hex}{extra}")

    def _append_can_frame(self, line: str) -> None:
        self.txt_can.appendPlainText(line)

    def _on_watchdog_trip(self, reason: str) -> None:
        self._stop_streams()
        self._append_log(f"!!! {reason}")
        QtWidgets.QMessageBox.critical(self, "24V 电压安全保护触发", reason)

    def _safe_shutdown(self) -> None:
        self._stop_streams()
        if self._csv_file:
            try:
                self._csv_file.close()
            except Exception:
                pass
            self._csv_file = None
        if self.client.is_connected:
            self.client.disconnect(safe_disable=True)

    def closeEvent(self, event: QtGui.QCloseEvent) -> None:
        self._safe_shutdown()
        super().closeEvent(event)

    # ------------------------------------------------------------------
    # Connection & Bus Scan
    # ------------------------------------------------------------------

    def _get_selected_channel(self) -> str:
        txt = self.combo_channel.currentText().strip()
        idx = self.combo_channel.currentIndex()
        if idx >= 0 and self.combo_channel.itemText(idx) == txt:
            data = self.combo_channel.itemData(idx)
            if data:
                return str(data)
        return txt.split()[0] if txt else ""

    def _populate_channels(self, bustype: str, preferred: Optional[str] = None) -> None:
        self.combo_channel.blockSignals(True)
        self.combo_channel.clear()
        if bustype == "socketcan":
            cans = list_socketcan_interfaces()
            for name in cans:
                self.combo_channel.addItem(name, name)
            if not cans:
                self.combo_channel.addItem("can0", "can0")
        elif bustype == "pcan":
            for i in range(1, 5):
                ch = f"PCAN_USBBUS{i}"
                self.combo_channel.addItem(ch, ch)
        elif bustype == "gs_usb":
            for i in range(4):
                self.combo_channel.addItem(str(i), str(i))

        if preferred:
            matched = False
            for i in range(self.combo_channel.count()):
                if self.combo_channel.itemData(i) == preferred or self.combo_channel.itemText(i) == preferred:
                    self.combo_channel.setCurrentIndex(i)
                    matched = True
                    break
            if not matched:
                self.combo_channel.setEditText(preferred)
        self.combo_channel.blockSignals(False)

    def _on_bustype_changed(self, bustype: str) -> None:
        self._populate_channels(bustype)

    def _conn_error_hint(self, bustype: str) -> str:
        if bustype == "pcan":
            return (
                "\n\n排查建议 (紫色隔离 PCAN / PEAK PCAN-USB):\n"
                "1. Windows 请先安装 PEAK 官方驱动 PEAK-System_Driver-Setup.exe (勾选 PCAN-USB 和 PCAN-Basic)\n"
                "2. 设备管理器确认 CAN-Hardware 下出现 PCAN-USB 且无黄色感叹号\n"
                "3. 关闭 PCAN-View 等正在占用该设备的软件后重试"
            )
        if bustype == "gs_usb":
            return (
                "\n\n排查建议 (已刷 gs_usb / candleLight 固件的 CAN 卡):\n"
                "1. Windows 需先用 Zadig (https://zadig.akeo.ie/) 将该设备驱动替换为 WinUSB\n"
                "2. 确认设备 VID:PID 为 1D50:606F（未刷固件的达妙原厂卡不可用）"
            )
        if bustype == "socketcan":
            return (
                "\n\n排查建议 (Ubuntu SocketCAN):\n"
                "请先拉起 CAN 接口至 1 Mbps:\n"
                "sudo ip link set can0 up type can bitrate 1000000 restart-ms 100"
            )
        return ""

    def _try_auto_connect(self) -> None:
        try:
            self.client.bustype = self.combo_bustype.currentText().strip()
            self.client.channel = self._get_selected_channel()
            self.client.connect()
            self.btn_connect.setText("断开 CAN")
            self.lbl_conn.setText(f"已连接 ({self.client.bustype}:{self.client.channel})")
            self.lbl_conn.setStyleSheet("color: #4ade80; font-weight: bold;")
            rate_hint = "921600bps -> CAN 1Mbps" if self.client.bustype == "robstride_at" else "1 Mbps"
            self._append_log(f"已自动连接 {self.client.bustype} 接口: {self.client.channel} ({rate_hint})")
            self._append_log("请点击上方蓝色【一键扫描协议 & ID (零运动)】检测当前电机协议与 24V 供电状态。")
        except Exception as e:
            self._append_log(f"自动连接 {self.client.bustype}:{self._get_selected_channel()} 失败: {e}")
            if self.client.bustype == "robstride_at":
                self._append_log("提示：请确认 CAN_FDV01 已插牢、已装 CH340 驱动且串口未被其他软件占用。")
            elif self.client.bustype == "pcan":
                self._append_log("提示：Windows 使用 PCAN 请先安装 PEAK 官方 PCAN-Basic 驱动。")

    def on_toggle_connect(self) -> None:
        if self.client.is_connected:
            self._stop_streams()
            self.client.disconnect(safe_disable=True)
            self.btn_connect.setText("连接 CAN")
            self.lbl_conn.setText("未连接")
            self.lbl_conn.setStyleSheet("color: #f87171; font-weight: bold;")
            self._append_log("已安全断开 CAN 总线。")
        else:
            try:
                self.client.bustype = self.combo_bustype.currentText().strip()
                self.client.channel = self._get_selected_channel()
                self.client.connect()
                self.btn_connect.setText("断开 CAN")
                self.lbl_conn.setText(f"已连接 ({self.client.bustype}:{self.client.channel})")
                self.lbl_conn.setStyleSheet("color: #4ade80; font-weight: bold;")
                rate_hint = "921600bps -> CAN 1Mbps" if self.client.bustype == "robstride_at" else "1 Mbps"
                self._append_log(f"已连接 {self.client.bustype} 接口: {self.client.channel} ({rate_hint})")
            except Exception as e:
                hint = self._conn_error_hint(self.combo_bustype.currentText())
                QtWidgets.QMessageBox.warning(self, "连接失败", f"{e}{hint}")

    def on_motor_target_changed(self) -> None:
        self.client.select_motor(self.spin_motor_id.value(), self.combo_proto.currentText())

    def on_guard_toggled(self) -> None:
        en = self.chk_24v_guard.isChecked()
        self.client.safe_limits.enabled_24v_guard = en
        if en:
            self.chk_24v_guard.setStyleSheet("color: #4ade80; font-weight: bold;")
            self._append_log("已开启 24V/6.25A 安全保护 (限流≤3.5A, 限速≤12.5rad/s, VBUS 看门狗开启)")
        else:
            self.chk_24v_guard.setStyleSheet("color: #f87171; font-weight: bold;")
            self._append_log("[警告] 已关闭 24V 软件保护限幅，请自行注意电源电流与转速！")

    def on_scan_bus(self) -> None:
        if not self.client.is_connected:
            QtWidgets.QMessageBox.warning(self, "未连接", "请先连接 CAN 接口。")
            return
        self.btn_scan.setEnabled(False)
        self._append_log("开始零运动总线扫描...")

        def _worker() -> None:
            try:
                res = self.client.scan_bus(progress_cb=lambda s: self.sig_log.emit(s))
                self.sig_scan_done.emit(res)
            except Exception as e:
                self.sig_log.emit(f"扫描异常: {e}")
                self.sig_scan_done.emit([])

        threading.Thread(target=_worker, daemon=True).start()

    def _on_scan_done(self, results: List[DiscoveredMotor]) -> None:
        self.btn_scan.setEnabled(True)
        if not results:
            return
        first = results[0]
        self.spin_motor_id.blockSignals(True)
        self.combo_proto.blockSignals(True)
        self.spin_motor_id.setValue(first.motor_id)
        if first.protocol in ("Private", "MIT"):
            self.combo_proto.setCurrentText(first.protocol)
        self.spin_motor_id.blockSignals(False)
        self.combo_proto.blockSignals(False)
        self.client.select_motor(first.motor_id, first.protocol)

        summary = "\n".join(
            f"• 协议={m.protocol}, ID={m.motor_id}, VBUS={f'{m.vbus_v:.2f}V' if m.vbus_v else 'N/A'}, "
            f"run_mode={RUN_MODE_NAMES.get(m.run_mode, str(m.run_mode)) if m.run_mode is not None else 'N/A'} ({m.detail})"
            for m in results
        )
        self._append_log(f"扫描完成，已自动选中 ID={first.motor_id} ({first.protocol}):\n{summary}")
        if first.protocol == "Private":
            self.on_read_all_params()

    # ------------------------------------------------------------------
    # Basic Actions & 24V Self-Tests
    # ------------------------------------------------------------------

    def _stop_streams(self) -> None:
        self._stream_active = False
        self._sine_active = False
        if hasattr(self, "btn_mit_stream"):
            self.btn_mit_stream.setChecked(False)
            self.btn_mit_stream.setText("开启 40Hz 连续发帧")
        if hasattr(self, "btn_sine"):
            self.btn_sine.setChecked(False)
            self.btn_sine.setText("正弦跟踪测试 (±0.5rad, 0.5Hz)")

    def on_estop(self) -> None:
        self._stop_streams()
        if self.client.is_connected:
            self.client.emergency_stop()
        self._append_log("!!! [急停] 已立即发送失能指令并停止所有连续发帧。")

    def on_enable(self) -> None:
        if not self.client.is_connected:
            return
        try:
            ok = self.client.enable()
            self._append_log(f"发送使能 (Enable) -> {'收到反馈' if ok else '已发送(无应答)'}")
        except Exception as e:
            self._append_log(f"使能发送失败（可能 USB 已断开，请点断开->刷新重连）: {e}")

    def on_disable(self) -> None:
        self._stop_streams()
        if not self.client.is_connected:
            return
        try:
            ok = self.client.disable(clear_fault=False)
            self._append_log(f"发送失能 (Disable) -> {'收到反馈' if ok else '已发送'}")
        except Exception as e:
            self._append_log(f"失能发送失败（可能 USB 已断开，请点断开->刷新重连）: {e}")

    def on_clear_fault(self) -> None:
        if not self.client.is_connected:
            return
        try:
            ok = self.client.disable(clear_fault=True)
            self._append_log(f"发送清错指令 -> {'成功' if ok else '无应答'}")
        except Exception as e:
            self._append_log(f"清错失败: {e}")

    def on_set_zero(self) -> None:
        if not self.client.is_connected:
            return
        reply = QtWidgets.QMessageBox.question(
            self, "确认设零", "确定将当前机械位置设为零点吗？", QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No
        )
        if reply == QtWidgets.QMessageBox.Yes:
            try:
                ok = self.client.set_zero()
                self._append_log(f"设机械零点 -> {'成功' if ok else '无应答'}")
            except Exception as e:
                self._append_log(f"设零失败: {e}")

    def on_poll_once(self) -> None:
        if not self.client.is_connected:
            return
        threading.Thread(target=self.client.poll_telemetry, daemon=True).start()

    def on_run_health_check(self, with_motion: bool) -> None:
        if not self.client.is_connected:
            QtWidgets.QMessageBox.warning(self, "未连接", "请先连接 CAN 并扫描电机。")
            return
        if with_motion:
            ans = QtWidgets.QMessageBox.question(
                self,
                "确认 24V 微动测试",
                "即将使能电机并在当前位置左右缓慢微动 ±0.5 rad (约 ±28.6°)，限流 2.0 A、限速 2.0 rad/s。\n\n"
                "请确认：\n1. 电机已稳妥固定（不会打飞或缠线）\n2. 24V 电源已开启\n\n是否开始？",
                QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
            )
            if ans != QtWidgets.QMessageBox.Yes:
                return

        self._stop_streams()
        self.btn_check_static.setEnabled(False)
        self.btn_check_motion.setEnabled(False)

        def _worker() -> None:
            ok, _ = self.client.run_24v_health_check(
                include_gentle_motion=with_motion,
                log_cb=lambda s: self.sig_log.emit(s),
            )
            self.sig_health_done.emit(ok)

        threading.Thread(target=_worker, daemon=True).start()

    def _on_health_done(self, ok: bool) -> None:
        self.btn_check_static.setEnabled(True)
        self.btn_check_motion.setEnabled(True)
        if ok:
            self._append_log(">>> 体检结论：PASS（24V 供电工作正常）")
        else:
            self._append_log(">>> 体检结论：未通过，请查看上方具体日志项。")

    # ------------------------------------------------------------------
    # Control Modes
    # ------------------------------------------------------------------

    def on_switch_run_mode(self) -> None:
        if not self.client.is_connected:
            return
        self._stop_streams()
        mode_val = self.combo_run_mode.currentData()
        try:
            ok = self.client.set_run_mode(mode_val, disable_first=True)
            self._append_log(
                f"切换模式 -> {RUN_MODE_NAMES.get(mode_val, mode_val)} ({'成功' if ok else '无应答'})，已先失能并应用 24V 安全限幅。"
            )
        except Exception as e:
            QtWidgets.QMessageBox.warning(self, "切换模式失败", str(e))

    def on_send_position(self) -> None:
        if not self.client.is_connected:
            return
        tgt = self.sp_pos_target.value()
        spd = self.sp_pos_spd.value()
        cur = self.sp_pos_cur.value()
        self.client.write_param(0x7018, cur)
        self.client.write_param(0x7017, spd)
        self.client.write_param(0x7024, spd)
        ok = self.client.write_param(0x7016, tgt)
        self._append_log(f"发送位置指令: loc_ref={tgt:.3f} rad, limit_spd={spd:.1f}, limit_cur={cur:.1f}A -> {'OK' if ok else '无应答'}")

    def on_jog_deg(self, deg: int) -> None:
        if not self.client.is_connected:
            return
        if deg == 0:
            tgt = 0.0
        else:
            tgt = self.client.telemetry.position_rad + math.radians(deg)
        tgt = max(RS00_P_MIN, min(RS00_P_MAX, tgt))
        self.sp_pos_target.setValue(tgt)
        self.on_send_position()

    def on_send_velocity(self, zero: bool = False) -> None:
        if not self.client.is_connected:
            return
        vel = 0.0 if zero else self.sp_vel_target.value()
        if zero:
            self.sp_vel_target.setValue(0.0)
        cur = self.sp_vel_cur.value()
        self.client.write_param(0x7018, cur)
        ok = self.client.write_param(0x700A, vel)
        self._append_log(f"发送速度指令: spd_ref={vel:.2f} rad/s, limit_cur={cur:.1f}A -> {'OK' if ok else '无应答'}")

    def on_send_current(self, zero: bool = False) -> None:
        if not self.client.is_connected:
            return
        iq = 0.0 if zero else self.sp_iq_target.value()
        if zero:
            self.sp_iq_target.setValue(0.0)
        ok = self.client.write_param(0x7006, iq)
        self._append_log(f"发送电流指令: iq_ref={iq:.2f} A -> {'OK' if ok else '无应答'}")

    def on_send_mit_once(self) -> None:
        if not self.client.is_connected:
            return
        self.client.send_motion_control(
            self.sp_mit_p.value(),
            self.sp_mit_v.value(),
            self.sp_mit_kp.value(),
            self.sp_mit_kd.value(),
            self.sp_mit_t.value(),
        )
        self._append_log(
            f"MIT 单帧: p={self.sp_mit_p.value():.2f}, v={self.sp_mit_v.value():.2f}, "
            f"kp={self.sp_mit_kp.value():.1f}, kd={self.sp_mit_kd.value():.2f}, t={self.sp_mit_t.value():.2f}"
        )

    def on_toggle_mit_stream(self, checked: bool) -> None:
        self._stream_active = checked
        if checked:
            self._sine_active = False
            self.btn_sine.setChecked(False)
            self.btn_mit_stream.setText("停止 40Hz 连续发帧")
            self._append_log("已开启 40Hz 运控连续发帧。")
        else:
            self.btn_mit_stream.setText("开启 40Hz 连续发帧")
            self._append_log("已停止 40Hz 运控连续发帧。")

    def on_toggle_sine(self, checked: bool) -> None:
        self._sine_active = checked
        if checked:
            self._stream_active = False
            self.btn_mit_stream.setChecked(False)
            self._sine_t0 = time.time()
            self._sine_center = self.client.telemetry.position_rad
            self.btn_sine.setText("停止正弦测试")
            self._append_log(f"开始 MIT 正弦跟踪: 中心={self._sine_center:.3f} rad, 幅值=0.5 rad, 频率=0.5 Hz")
        else:
            self.btn_sine.setText("正弦跟踪测试 (±0.5rad, 0.5Hz)")
            self._append_log("已停止正弦跟踪测试。")

    def _on_stream_tick(self) -> None:
        if not self.client.is_connected:
            return
        try:
            if self._stream_active:
                self.client.send_motion_control(
                    self.sp_mit_p.value(),
                    self.sp_mit_v.value(),
                    self.sp_mit_kp.value(),
                    self.sp_mit_kd.value(),
                    self.sp_mit_t.value(),
                )
            elif self._sine_active:
                dt = time.time() - self._sine_t0
                amp = 0.5
                freq = 0.5
                omega = 2.0 * math.pi * freq
                p_ref = self._sine_center + amp * math.sin(omega * dt)
                v_ref = amp * omega * math.cos(omega * dt)
                self.client.send_motion_control(
                    p_ref,
                    v_ref,
                    self.sp_mit_kp.value(),
                    self.sp_mit_kd.value(),
                    0.0,
                )
        except Exception as e:
            self._stop_streams()
            self._append_log(f"连续发帧异常: {e}")

    # ------------------------------------------------------------------
    # Parameters Table
    # ------------------------------------------------------------------

    def on_read_all_params(self) -> None:
        if not self.client.is_connected or self.client.protocol != "Private":
            return

        def _worker() -> None:
            self.client.read_all_params()
            QtCore.QTimer.singleShot(0, self._refresh_param_table)

        threading.Thread(target=_worker, daemon=True).start()

    def _refresh_param_table(self) -> None:
        for row, (idx, spec) in enumerate(PARAM_TABLE.items()):
            val = self.client.params.get(idx)
            if val is None:
                txt = "--"
            elif spec.dtype == "f32":
                txt = f"{float(val):.4f}"
            else:
                txt = str(val)
            self.tbl_params.item(row, 3).setText(txt)

    def on_write_single_param(self) -> None:
        if not self.client.is_connected or self.client.protocol != "Private":
            return
        idx = self.combo_param_write.currentData()
        spec = PARAM_TABLE[idx]
        try:
            val = float(self.edit_param_val.text().strip()) if spec.dtype == "f32" else int(self.edit_param_val.text().strip())
        except ValueError:
            QtWidgets.QMessageBox.warning(self, "输入错误", "请输入合法数值")
            return
        ok = self.client.write_param(idx, val)
        self._append_log(f"写参数 0x{idx:04X} ({spec.name}) = {val} -> {'成功' if ok else '无应答'}")
        self.on_read_all_params()

    # ------------------------------------------------------------------
    # CSV Logging & Periodic UI Update
    # ------------------------------------------------------------------

    def on_toggle_csv(self) -> None:
        if self._csv_file is None:
            log_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")
            os.makedirs(log_dir, exist_ok=True)
            fname = os.path.join(log_dir, f"rs00_24v_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv")
            self._csv_file = open(fname, "w", newline="", encoding="utf-8")
            self._csv_writer = csv.writer(self._csv_file)
            self._csv_writer.writerow(
                ["timestamp", "protocol", "motor_id", "vbus_v", "pos_rad", "vel_rad_s", "torque_nm", "iqf_a", "temp_c", "fault_bits"]
            )
            self.btn_csv.setText("停止录制 CSV")
            self.lbl_csv_status.setText(f"录制中: {os.path.basename(fname)}")
            self.lbl_csv_status.setStyleSheet("color: #4ade80;")
            self._append_log(f"开始 CSV 数据记录 -> {fname}")
        else:
            self._csv_file.close()
            self._csv_file = None
            self._csv_writer = None
            self.btn_csv.setText("开始录制 CSV")
            self.lbl_csv_status.setText("已停止录制")
            self.lbl_csv_status.setStyleSheet("color: #94a3b8;")
            self._append_log("CSV 数据记录已保存关闭。")

    def on_clear_plot(self) -> None:
        self.buf_t.clear()
        self.buf_vbus.clear()
        self.buf_pos.clear()
        self.buf_vel.clear()
        self.buf_trq.clear()
        self.buf_iq.clear()

    def _on_ui_tick(self) -> None:
        self._poll_counter += 1
        # Poll VBUS & basic params at ~2.5 Hz when connected in Private mode
        if (
            self.client.is_connected
            and self.client.protocol == "Private"
            and self.chk_auto_poll.isChecked()
            and self._poll_counter % 4 == 0
            and not (self._stream_active or self._sine_active)
        ):
            def _bg_poll() -> None:
                try:
                    self.client.read_param(0x701C, timeout=0.04)  # VBUS
                    self.client.read_param(0x7019, timeout=0.04)  # mechPos
                    self.client.read_param(0x701B, timeout=0.04)  # mechVel
                    self.client.read_param(0x701A, timeout=0.04)  # iqf
                except Exception:
                    pass
            threading.Thread(target=_bg_poll, daemon=True).start()

        t = self.client.telemetry
        if t.mcu_uid:
            self.lbl_uid.setText(t.mcu_uid)
        if t.run_mode is not None:
            self.lbl_run_mode.setText(RUN_MODE_NAMES.get(t.run_mode, str(t.run_mode)))
        self.lbl_mode_state.setText(MODE_STATE_NAMES.get(t.mode_state, str(t.mode_state)))
        self.lbl_mode_state.setStyleSheet(
            "color: #4ade80; font-weight: bold;" if t.mode_state == 2 else "color: #cbd5e1; font-weight: bold;"
        )

        # VBUS coloring for 24V supply
        if t.vbus_v is not None:
            self.lbl_vbus.setText(f"{t.vbus_v:.2f} V")
            if t.vbus_v < SAFE_24V_VBUS_WARN_LOW:
                self.lbl_vbus.setStyleSheet("color: #ef4444; font-weight: bold; font-size: 18px;")
            elif t.vbus_v > SAFE_24V_VBUS_WARN_HIGH:
                self.lbl_vbus.setStyleSheet("color: #f59e0b; font-weight: bold; font-size: 18px;")
            else:
                self.lbl_vbus.setStyleSheet("color: #4ade80; font-weight: bold; font-size: 18px;")
        else:
            self.lbl_vbus.setText("--.- V")

        self.lbl_pos.setText(f"{t.position_rad:.3f} rad ({t.position_deg:.1f}°)")
        self.lbl_vel.setText(f"{t.velocity_rad_s:.2f} rad/s ({t.velocity_rpm:.1f} rpm)")
        iq_str = f"{t.iqf_a:.2f} A" if t.iqf_a is not None else "-- A"
        self.lbl_trq_iq.setText(f"{t.torque_nm:.2f} N·m | Iq {iq_str}")
        self.lbl_temp.setText(f"{t.temp_c:.1f} °C")

        if t.fault_bits:
            self.lbl_fault.setText("; ".join(t.fault_list))
            self.lbl_fault.setStyleSheet("color: #ef4444; font-weight: bold;")
        else:
            self.lbl_fault.setText("无故障 (OK)")
            self.lbl_fault.setStyleSheet("color: #4ade80; font-weight: bold;")

        if t.rx_count > 0:
            now = time.time()
            vbus_val = t.vbus_v if t.vbus_v is not None else 0.0
            iq_val = t.iqf_a if t.iqf_a is not None else 0.0
            self.buf_t.append(now)
            self.buf_vbus.append(vbus_val)
            self.buf_pos.append(t.position_rad)
            self.buf_vel.append(t.velocity_rad_s)
            self.buf_trq.append(t.torque_nm)
            self.buf_iq.append(iq_val)

            if self._csv_writer is not None:
                self._csv_writer.writerow([
                    f"{now:.3f}",
                    t.protocol,
                    t.motor_id,
                    f"{vbus_val:.3f}",
                    f"{t.position_rad:.5f}",
                    f"{t.velocity_rad_s:.4f}",
                    f"{t.torque_nm:.4f}",
                    f"{iq_val:.4f}",
                    f"{t.temp_c:.1f}",
                    f"0x{t.fault_bits:02X}",
                ])

            if self.tabs.currentIndex() == 0 and self._poll_counter % 2 == 0:
                self.plot_canvas.update_data(
                    list(self.buf_t),
                    list(self.buf_vbus),
                    list(self.buf_pos),
                    list(self.buf_vel),
                    list(self.buf_trq),
                    list(self.buf_iq),
                )


def main() -> int:
    signal.signal(signal.SIGINT, signal.SIG_DFL)
    app = QtWidgets.QApplication(sys.argv)
    app.setStyleSheet(DARK_QSS)
    win = RobStride00Window()
    win.show()
    return app.exec_()


if __name__ == "__main__":
    sys.exit(main())
