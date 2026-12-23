#!/usr/bin/env python3
"""
RobStride (RS00 ~ RS06, CAN 2.0) 简易控制上位机 (PyQt5 + PCAN / gs_usb / SocketCAN)

精简界面，保留四大核心区：
  1. 接口连接（后端 / 端口 / 电机型号 RS00~RS06 / 电机 ID / 一键扫描）
  2. 模式选择（位置 PP / 速度 Velocity / 运控 MIT + 24V/48V 供电模式）
  3. 转速与转角设置（角度° 直观输入 + 快捷微动 + 转速 rad/s & rpm）
  4. 启停控制（启动使能 / 停止失能 / 空格急停）+ 底部实时状态栏
"""

from __future__ import annotations

import atexit
import math
import signal
import sys
import threading
from datetime import datetime
from typing import List, Optional

from PyQt5 import QtCore, QtGui, QtWidgets

from rs00_protocol import (
    MODE_STATE_NAMES,
    MOTOR_MODEL_SPECS,
    RUN_MODE_NAMES,
    SAFE_24V_DEFAULT_CURRENT_A,
    SAFE_24V_VBUS_WARN_HIGH,
    SAFE_24V_VBUS_WARN_LOW,
    DiscoveredMotor,
    MotorModelSpec,
    RobStride00Client,
    RunMode,
    SafeLimits,
    detect_can_defaults,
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
    padding: 10px 10px 8px 10px;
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
QSpinBox, QDoubleSpinBox, QComboBox {
    background-color: #111317;
    border: 1px solid #334155;
    border-radius: 4px;
    padding: 4px 6px;
    color: #f8fafc;
}
QPlainTextEdit {
    background-color: #0e1014;
    border: 1px solid #2e3440;
    border-radius: 4px;
    font-family: "JetBrains Mono", "Consolas", "DejaVu Sans Mono", monospace;
    font-size: 12px;
    color: #d1fae5;
}
"""

SIMPLE_MODES = [
    ("位置模式 (转角控制 PP)", int(RunMode.POSITION_PP)),
    ("速度模式 (转速控制 Velocity)", int(RunMode.VELOCITY)),
    ("运控模式 (MIT 阻抗控制)", int(RunMode.MIT_MOTION)),
]

POWER_PROFILES = [
    ("48V 标准供电 (默认，支持 24~60V 宽压，放开电压/电流限制)", "48V"),
    ("24V 小电源保护 (限流≤3.5A, 限速≤12.5 rad/s)", "24V"),
]


class RobStride00Window(QtWidgets.QMainWindow):
    sig_log = QtCore.pyqtSignal(str)
    sig_scan_done = QtCore.pyqtSignal(list)
    sig_watchdog = QtCore.pyqtSignal(str)

    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("RobStride 灵足电机简易控制上位机 (RS00~RS06)")
        self.resize(650, 640)
        self.setMinimumWidth(600)

        def_bustype, def_channel = detect_can_defaults()
        self.client = RobStride00Client(channel=def_channel, bustype=def_bustype, safe_limits=SafeLimits())
        self.client.set_watchdog_callback(lambda msg: self.sig_watchdog.emit(msg))

        self._mit_stream_active = False
        self._poll_counter = 0

        self._build_ui()
        self._connect_signals()
        self.client.set_power_profile("48V")
        self._on_model_changed()
        self._update_mode_fields()

        # 实时状态轮询与刷新 (10 Hz UI, ~2.5 Hz CAN)
        self.ui_timer = QtCore.QTimer(self)
        self.ui_timer.setInterval(100)
        self.ui_timer.timeout.connect(self._on_ui_tick)
        self.ui_timer.start()

        # MIT 模式 40 Hz 连续发帧定时器
        self.stream_timer = QtCore.QTimer(self)
        self.stream_timer.setInterval(25)
        self.stream_timer.timeout.connect(self._on_mit_stream_tick)
        self.stream_timer.start()

        # 空格键急停
        estop_sc = QtWidgets.QShortcut(QtGui.QKeySequence(QtCore.Qt.Key_Space), self)
        estop_sc.activated.connect(self.on_estop)

        atexit.register(self._safe_shutdown)
        QtCore.QTimer.singleShot(250, self._try_auto_connect)

    # ------------------------------------------------------------------
    # UI Construction
    # ------------------------------------------------------------------

    def _build_ui(self) -> None:
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        root = QtWidgets.QVBoxLayout(central)
        root.setSpacing(10)
        root.setContentsMargins(12, 10, 12, 10)

        # ============== 1. 接口连接 ==============
        grp_conn = QtWidgets.QGroupBox("1. 接口连接 (CAN 2.0, 1 Mbps)")
        conn_v = QtWidgets.QVBoxLayout(grp_conn)
        conn_v.setSpacing(8)

        row1 = QtWidgets.QHBoxLayout()
        row1.addWidget(QtWidgets.QLabel("后端:"))
        self.combo_bustype = QtWidgets.QComboBox()
        if sys.platform.startswith("win"):
            self.combo_bustype.addItems(["pcan", "gs_usb"])
        else:
            self.combo_bustype.addItems(["socketcan"])
        if self.combo_bustype.findText(self.client.bustype) >= 0:
            self.combo_bustype.setCurrentText(self.client.bustype)
        self.combo_bustype.setFixedWidth(94)
        self.combo_bustype.currentTextChanged.connect(self._on_bustype_changed)
        row1.addWidget(self.combo_bustype)

        row1.addWidget(QtWidgets.QLabel("端口:"))
        self.combo_channel = QtWidgets.QComboBox()
        self.combo_channel.setEditable(True)
        self.combo_channel.setMinimumWidth(140)
        row1.addWidget(self.combo_channel, 1)

        self.btn_refresh = QtWidgets.QPushButton("刷新")
        self.btn_refresh.setFixedWidth(56)
        self.btn_refresh.clicked.connect(lambda: self._populate_channels(self.combo_bustype.currentText()))
        row1.addWidget(self.btn_refresh)

        self.btn_connect = QtWidgets.QPushButton("连接")
        self.btn_connect.setFixedWidth(84)
        self.btn_connect.setStyleSheet("background-color: #1d4ed8; font-weight: bold;")
        self.btn_connect.clicked.connect(self.on_toggle_connect)
        row1.addWidget(self.btn_connect)
        conn_v.addLayout(row1)

        row2 = QtWidgets.QHBoxLayout()
        row2.addWidget(QtWidgets.QLabel("型号:"))
        self.combo_model = QtWidgets.QComboBox()
        for name, spec in MOTOR_MODEL_SPECS.items():
            self.combo_model.addItem(name, name)
            self.combo_model.setItemData(self.combo_model.count() - 1, spec.desc, QtCore.Qt.ToolTipRole)
        self.combo_model.setFixedWidth(74)
        self.combo_model.currentIndexChanged.connect(self._on_model_changed)
        row2.addWidget(self.combo_model)

        row2.addWidget(QtWidgets.QLabel("电机 ID:"))
        self.spin_motor_id = QtWidgets.QSpinBox()
        self.spin_motor_id.setRange(1, 127)
        self.spin_motor_id.setValue(127)
        self.spin_motor_id.setFixedWidth(64)
        self.spin_motor_id.valueChanged.connect(self.on_motor_target_changed)
        row2.addWidget(self.spin_motor_id)

        row2.addWidget(QtWidgets.QLabel("协议:"))
        self.combo_proto = QtWidgets.QComboBox()
        self.combo_proto.addItems(["Private", "MIT"])
        self.combo_proto.setFixedWidth(80)
        self.combo_proto.currentTextChanged.connect(self.on_motor_target_changed)
        row2.addWidget(self.combo_proto)

        self.btn_scan = QtWidgets.QPushButton("扫描 ID")
        self.btn_scan.clicked.connect(self.on_scan_bus)
        row2.addWidget(self.btn_scan)

        row2.addStretch(1)
        self.lbl_conn = QtWidgets.QLabel("● 未连接")
        self.lbl_conn.setStyleSheet("color: #f87171; font-weight: bold;")
        row2.addWidget(self.lbl_conn)
        conn_v.addLayout(row2)

        cur_bt = self.combo_bustype.currentText()
        self._populate_channels(cur_bt, preferred=self.client.channel if self.client.bustype == cur_bt else None)
        root.addWidget(grp_conn)

        # ============== 2. 模式选择 ==============
        grp_mode = QtWidgets.QGroupBox("2. 模式与供电选择")
        mode_v = QtWidgets.QVBoxLayout(grp_mode)
        mode_v.setSpacing(8)

        mrow = QtWidgets.QHBoxLayout()
        mrow.addWidget(QtWidgets.QLabel("运行模式:"))
        self.combo_run_mode = QtWidgets.QComboBox()
        for label, val in SIMPLE_MODES:
            self.combo_run_mode.addItem(label, val)
        self.combo_run_mode.currentIndexChanged.connect(self._update_mode_fields)
        mrow.addWidget(self.combo_run_mode, 1)

        self.btn_apply_mode = QtWidgets.QPushButton("切换模式")
        self.btn_apply_mode.setFixedWidth(100)
        self.btn_apply_mode.setStyleSheet("background-color: #0369a1; font-weight: bold;")
        self.btn_apply_mode.clicked.connect(self.on_switch_run_mode)
        mrow.addWidget(self.btn_apply_mode)
        mode_v.addLayout(mrow)

        prow = QtWidgets.QHBoxLayout()
        prow.addWidget(QtWidgets.QLabel("供电电源:"))
        self.combo_power = QtWidgets.QComboBox()
        for label, code in POWER_PROFILES:
            self.combo_power.addItem(label, code)
        self.combo_power.currentIndexChanged.connect(self.on_power_profile_changed)
        prow.addWidget(self.combo_power, 1)
        mode_v.addLayout(prow)

        root.addWidget(grp_mode)

        # ============== 3. 转速 / 转角设置 ==============
        grp_ctrl = QtWidgets.QGroupBox("3. 转速与转角设置")
        ctrl_v = QtWidgets.QVBoxLayout(grp_ctrl)
        ctrl_v.setSpacing(8)

        form = QtWidgets.QFormLayout()
        form.setSpacing(8)

        # 转角设置 (度 + rad 实时换算)
        ang_row = QtWidgets.QHBoxLayout()
        self.sp_angle_deg = QtWidgets.QDoubleSpinBox()
        self.sp_angle_deg.setRange(-720.0, 720.0)
        self.sp_angle_deg.setSingleStep(15.0)
        self.sp_angle_deg.setDecimals(1)
        self.sp_angle_deg.setSuffix(" °")
        self.sp_angle_deg.setMinimumWidth(140)
        self.lbl_angle_rad = QtWidgets.QLabel("= 0.000 rad")
        self.lbl_angle_rad.setStyleSheet("color: #94a3b8;")
        self.sp_angle_deg.valueChanged.connect(
            lambda d: self.lbl_angle_rad.setText(f"= {math.radians(d):.3f} rad")
        )
        ang_row.addWidget(self.sp_angle_deg)
        ang_row.addWidget(self.lbl_angle_rad)
        ang_row.addStretch(1)
        self.lbl_angle_title = QtWidgets.QLabel("目标转角:")
        form.addRow(self.lbl_angle_title, ang_row)

        # 快捷转角微调
        jog_row = QtWidgets.QHBoxLayout()
        self.jog_buttons: List[QtWidgets.QPushButton] = []
        for deg in (-90, -30, 0, 30, 90):
            txt = "回 0°" if deg == 0 else f"{deg:+d}°"
            b = QtWidgets.QPushButton(txt)
            b.clicked.connect(lambda _, d=deg: self.on_jog_deg(d))
            jog_row.addWidget(b)
            self.jog_buttons.append(b)
        self.btn_set_zero = QtWidgets.QPushButton("设当前为零点")
        self.btn_set_zero.clicked.connect(self.on_set_zero)
        jog_row.addWidget(self.btn_set_zero)
        self.lbl_jog_title = QtWidgets.QLabel("快捷微调:")
        form.addRow(self.lbl_jog_title, jog_row)

        # 转速设置 (rad/s + rpm 实时换算)
        spd_row = QtWidgets.QHBoxLayout()
        self.sp_speed = QtWidgets.QDoubleSpinBox()
        self.sp_speed.setRange(-33.0, 33.0)
        self.sp_speed.setSingleStep(1.0)
        self.sp_speed.setDecimals(2)
        self.sp_speed.setValue(3.0)
        self.sp_speed.setSuffix(" rad/s")
        self.sp_speed.setMinimumWidth(140)
        self.lbl_speed_rpm = QtWidgets.QLabel("≈ 28.6 rpm")
        self.lbl_speed_rpm.setStyleSheet("color: #94a3b8;")
        self.sp_speed.valueChanged.connect(
            lambda v: self.lbl_speed_rpm.setText(f"≈ {v * 60.0 / (2.0 * math.pi):.1f} rpm")
        )
        spd_row.addWidget(self.sp_speed)
        spd_row.addWidget(self.lbl_speed_rpm)
        spd_row.addStretch(1)
        self.lbl_speed_title = QtWidgets.QLabel("运动限速:")
        form.addRow(self.lbl_speed_title, spd_row)

        # MIT 参数行 (仅运控模式显示)
        self.mit_widget = QtWidgets.QWidget()
        mit_h = QtWidgets.QHBoxLayout(self.mit_widget)
        mit_h.setContentsMargins(0, 0, 0, 0)
        mit_h.addWidget(QtWidgets.QLabel("Kp:"))
        self.sp_mit_kp = QtWidgets.QDoubleSpinBox()
        self.sp_mit_kp.setRange(0.0, 500.0)
        self.sp_mit_kp.setValue(10.0)
        self.sp_mit_kp.setFixedWidth(86)
        mit_h.addWidget(self.sp_mit_kp)
        mit_h.addWidget(QtWidgets.QLabel("Kd:"))
        self.sp_mit_kd = QtWidgets.QDoubleSpinBox()
        self.sp_mit_kd.setRange(0.0, 5.0)
        self.sp_mit_kd.setSingleStep(0.1)
        self.sp_mit_kd.setValue(0.8)
        self.sp_mit_kd.setFixedWidth(86)
        mit_h.addWidget(self.sp_mit_kd)
        self.lbl_model_limit = QtWidgets.QLabel("")
        self.lbl_model_limit.setStyleSheet("color: #94a3b8; font-size: 12px;")
        mit_h.addWidget(self.lbl_model_limit)
        mit_h.addStretch(1)
        self.lbl_mit_title = QtWidgets.QLabel("MIT 刚度:")
        form.addRow(self.lbl_mit_title, self.mit_widget)

        ctrl_v.addLayout(form)

        # 执行 / 速度归零按钮
        send_row = QtWidgets.QHBoxLayout()
        self.btn_send_cmd = QtWidgets.QPushButton("执行设置 (发送指令)")
        self.btn_send_cmd.setMinimumHeight(36)
        self.btn_send_cmd.setStyleSheet("background-color: #047857; font-size: 14px; font-weight: bold;")
        self.btn_send_cmd.clicked.connect(self.on_send_command)
        send_row.addWidget(self.btn_send_cmd, 2)

        self.btn_zero_vel = QtWidgets.QPushButton("转速归零 (0)")
        self.btn_zero_vel.setMinimumHeight(36)
        self.btn_zero_vel.clicked.connect(self.on_zero_velocity)
        send_row.addWidget(self.btn_zero_vel, 1)
        ctrl_v.addLayout(send_row)

        root.addWidget(grp_ctrl)

        # ============== 4. 启停控制 ==============
        grp_run = QtWidgets.QGroupBox("4. 启停控制")
        run_h = QtWidgets.QHBoxLayout(grp_run)
        run_h.setSpacing(10)

        self.btn_enable = QtWidgets.QPushButton("启动 / 使能")
        self.btn_enable.setMinimumHeight(44)
        self.btn_enable.setStyleSheet("background-color: #15803d; font-size: 15px; font-weight: bold;")
        self.btn_enable.clicked.connect(self.on_enable)

        self.btn_disable = QtWidgets.QPushButton("停止 / 失能")
        self.btn_disable.setMinimumHeight(44)
        self.btn_disable.setStyleSheet("background-color: #b45309; font-size: 15px; font-weight: bold;")
        self.btn_disable.clicked.connect(self.on_disable)

        self.btn_estop = QtWidgets.QPushButton("急停 (SPACE)")
        self.btn_estop.setMinimumHeight(44)
        self.btn_estop.setStyleSheet(
            "background-color: #dc2626; color: white; font-size: 15px; font-weight: bold; border: 2px solid #fca5a5;"
        )
        self.btn_estop.clicked.connect(self.on_estop)

        self.btn_clear_fault = QtWidgets.QPushButton("清故障")
        self.btn_clear_fault.setMinimumHeight(44)
        self.btn_clear_fault.setFixedWidth(74)
        self.btn_clear_fault.clicked.connect(self.on_clear_fault)

        run_h.addWidget(self.btn_enable, 2)
        run_h.addWidget(self.btn_disable, 2)
        run_h.addWidget(self.btn_estop, 2)
        run_h.addWidget(self.btn_clear_fault)
        root.addWidget(grp_run)

        # ============== 底部实时状态 + 简短日志 ==============
        grp_stat = QtWidgets.QGroupBox("实时状态")
        stat_grid = QtWidgets.QGridLayout(grp_stat)
        stat_grid.setSpacing(6)

        self.lbl_vbus = self._make_val_label("--.- V", "#38bdf8")
        self.lbl_pos = self._make_val_label("0.0° (0.00 rad)", "#34d399")
        self.lbl_vel = self._make_val_label("0.00 rad/s (0 rpm)", "#fbbf24")
        self.lbl_state = self._make_val_label("失能 | 正常", "#cbd5e1")

        stat_grid.addWidget(QtWidgets.QLabel("母线电压:"), 0, 0)
        stat_grid.addWidget(self.lbl_vbus, 0, 1)
        stat_grid.addWidget(QtWidgets.QLabel("当前转角:"), 0, 2)
        stat_grid.addWidget(self.lbl_pos, 0, 3)
        stat_grid.addWidget(QtWidgets.QLabel("当前转速:"), 1, 0)
        stat_grid.addWidget(self.lbl_vel, 1, 1)
        stat_grid.addWidget(QtWidgets.QLabel("运行状态:"), 1, 2)
        stat_grid.addWidget(self.lbl_state, 1, 3)
        stat_grid.setColumnStretch(1, 1)
        stat_grid.setColumnStretch(3, 1)
        root.addWidget(grp_stat)

        self.txt_log = QtWidgets.QPlainTextEdit()
        self.txt_log.setReadOnly(True)
        self.txt_log.setMaximumBlockCount(150)
        self.txt_log.setMinimumHeight(82)
        self.txt_log.setMaximumHeight(110)
        root.addWidget(self.txt_log)

    def _make_val_label(self, text: str, color: str) -> QtWidgets.QLabel:
        lbl = QtWidgets.QLabel(text)
        lbl.setStyleSheet(f"color: {color}; font-weight: bold;")
        return lbl

    def _connect_signals(self) -> None:
        self.sig_log.connect(self._append_log)
        self.sig_scan_done.connect(self._on_scan_done)
        self.sig_watchdog.connect(self._on_watchdog_trip)

    # ------------------------------------------------------------------
    # Model / Power / Mode Adaptation
    # ------------------------------------------------------------------

    def _current_mode(self) -> int:
        return int(self.combo_run_mode.currentData())

    def _current_spec(self) -> MotorModelSpec:
        return self.client.model_spec

    def _is_24v_mode(self) -> bool:
        return str(self.combo_power.currentData()) == "24V"

    def _on_model_changed(self) -> None:
        model_name = str(self.combo_model.currentData() or "RS00")
        spec = self.client.set_motor_model(model_name)
        max_deg = math.degrees(spec.p_max)
        self.sp_angle_deg.setRange(-max_deg, max_deg)
        self.sp_mit_kp.setRange(spec.kp_min, spec.kp_max)
        self.sp_mit_kd.setRange(spec.kd_min, spec.kd_max)
        self.lbl_model_limit.setText(f"[{spec.name}: V≤{spec.v_max:.0f}, T≤{spec.t_max:g} N·m]")
        self._update_mode_fields()
        if hasattr(self, "txt_log"):
            self._append_log(f"已切换电机型号参数 -> {spec.desc} (Kp≤{spec.kp_max:g}, Kd≤{spec.kd_max:g})")

    def on_power_profile_changed(self) -> None:
        code = str(self.combo_power.currentData() or "48V")
        self.client.set_power_profile(code)
        if code == "24V":
            self._append_log("供电模式 -> 24V 小电源保护 (限流≤3.5A, 限速≤12.5 rad/s, VBUS 保护 19~34V)")
        else:
            self._append_log("供电模式 -> 48V 标准供电 (已放开电压与电流软限幅，支持 24~60V)")

    def _update_mode_fields(self) -> None:
        mode = self._current_mode()
        spec = self._current_spec()
        is_pos = mode == int(RunMode.POSITION_PP)
        is_vel = mode == int(RunMode.VELOCITY)
        is_mit = mode == int(RunMode.MIT_MOTION)

        self.sp_angle_deg.setEnabled(not is_vel)
        self.lbl_angle_rad.setEnabled(not is_vel)
        for b in self.jog_buttons:
            b.setEnabled(not is_vel)

        if is_pos:
            self.lbl_speed_title.setText("运动限速:")
            self.sp_speed.setRange(0.2, spec.v_max)
            if self.sp_speed.value() <= 0.2:
                self.sp_speed.setValue(3.0)
            self.btn_send_cmd.setText("执行转角定位")
        elif is_vel:
            self.lbl_speed_title.setText("目标转速:")
            self.sp_speed.setRange(-spec.v_max, spec.v_max)
            self.btn_send_cmd.setText("执行设定转速")
        else:
            self.lbl_speed_title.setText("目标速度:")
            self.sp_speed.setRange(-spec.v_max, spec.v_max)
            self.btn_send_cmd.setText("发送 MIT 控制 (40Hz 跟踪)")

        self.lbl_mit_title.setVisible(is_mit)
        self.mit_widget.setVisible(is_mit)
        self.btn_zero_vel.setVisible(is_vel)

    # ------------------------------------------------------------------
    # Logging & Safe Shutdown
    # ------------------------------------------------------------------

    def _append_log(self, text: str) -> None:
        ts = datetime.now().strftime("%H:%M:%S")
        self.txt_log.appendPlainText(f"[{ts}] {text}")

    def _on_watchdog_trip(self, reason: str) -> None:
        self._mit_stream_active = False
        self._append_log(f"!!! {reason}")
        QtWidgets.QMessageBox.critical(self, "电源安全保护触发", reason)

    def _safe_shutdown(self) -> None:
        self._mit_stream_active = False
        if self.client.is_connected:
            try:
                self.client.disconnect(safe_disable=True)
            except Exception:
                pass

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
                "\n\n排查建议 (紫色隔离 PCAN):\n"
                "1. 确认已安装 PEAK 官方驱动并勾选了 PCAN-USB 与 PCAN-Basic\n"
                "2. 关闭 PCAN-View 等正在占用通道的软件后重试"
            )
        if bustype == "gs_usb":
            return "\n\n排查建议 (gs_usb 卡):\n请先用 Zadig 将驱动替换为 WinUSB (VID:PID 1D50:606F)"
        if bustype == "socketcan":
            return "\n\n排查建议 (Ubuntu):\n请先拉起接口: sudo ip link set can0 up type can bitrate 1000000 restart-ms 100"
        return ""

    def _set_connected_ui(self, connected: bool) -> None:
        if connected:
            self.btn_connect.setText("断开")
            self.btn_connect.setStyleSheet("background-color: #475569; font-weight: bold;")
            self.lbl_conn.setText(f"● 已连接 ({self.client.bustype}:{self.client.channel})")
            self.lbl_conn.setStyleSheet("color: #4ade80; font-weight: bold;")
        else:
            self.btn_connect.setText("连接")
            self.btn_connect.setStyleSheet("background-color: #1d4ed8; font-weight: bold;")
            self.lbl_conn.setText("● 未连接")
            self.lbl_conn.setStyleSheet("color: #f87171; font-weight: bold;")

    def _try_auto_connect(self) -> None:
        try:
            self.client.bustype = self.combo_bustype.currentText().strip()
            self.client.channel = self._get_selected_channel()
            self.client.connect()
            self._set_connected_ui(True)
            self._append_log(f"已自动连接 {self.client.bustype}:{self.client.channel} (1 Mbps)，可点击【扫描 ID】。")
        except Exception as e:
            self._set_connected_ui(False)
            self._append_log(f"未自动连接 ({self.client.bustype}:{self._get_selected_channel()}): {e}")

    def on_toggle_connect(self) -> None:
        if self.client.is_connected:
            self._mit_stream_active = False
            try:
                self.client.disconnect(safe_disable=True)
            except Exception:
                pass
            self._set_connected_ui(False)
            self._append_log("已断开 CAN 连接。")
        else:
            try:
                self.client.bustype = self.combo_bustype.currentText().strip()
                self.client.channel = self._get_selected_channel()
                self.client.connect()
                self._set_connected_ui(True)
                self._append_log(f"已连接 {self.client.bustype}:{self.client.channel} (1 Mbps)。")
            except Exception as e:
                hint = self._conn_error_hint(self.combo_bustype.currentText())
                QtWidgets.QMessageBox.warning(self, "连接失败", f"{e}{hint}")

    def on_motor_target_changed(self) -> None:
        self.client.select_motor(self.spin_motor_id.value(), self.combo_proto.currentText())

    def on_scan_bus(self) -> None:
        if not self.client.is_connected:
            QtWidgets.QMessageBox.warning(self, "未连接", "请先点击【连接】打开 CAN 接口。")
            return
        self.btn_scan.setEnabled(False)
        self._append_log("正在全范围扫描电机 ID (1~127, 零运动)...")

        def _worker() -> None:
            try:
                res = self.client.scan_bus()
                self.sig_scan_done.emit(res)
            except Exception as e:
                self.sig_log.emit(f"扫描异常: {e}")
                self.sig_scan_done.emit([])

        threading.Thread(target=_worker, daemon=True).start()

    def _on_scan_done(self, results: List[DiscoveredMotor]) -> None:
        self.btn_scan.setEnabled(True)
        if not results:
            self._append_log("未扫到电机，请检查：供电电源、CAN_H/CAN_L 接线、120R 开关、是否为 CAN 2.0 版电机。")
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

        # 若检测到 48V 级电源但当前处于 24V 模式，自动提示
        if first.vbus_v is not None and first.vbus_v > 34.0 and self._is_24v_mode():
            self._append_log(f"[提示] 检测到母线电压 {first.vbus_v:.1f}V，建议将【供电电源】切到 48V 标准供电！")

        all_ids = ", ".join(f"{m.motor_id}({m.protocol})" for m in results)
        v_str = f"{first.vbus_v:.2f}V" if first.vbus_v is not None else "N/A"
        self._append_log(f"共发现 {len(results)} 颗电机: [{all_ids}]；已选中 ID={first.motor_id} (VBUS={v_str})")

    # ------------------------------------------------------------------
    # Mode Switch & Speed / Angle Commands
    # ------------------------------------------------------------------

    def on_switch_run_mode(self) -> None:
        if not self.client.is_connected:
            QtWidgets.QMessageBox.warning(self, "未连接", "请先连接 CAN 接口。")
            return
        self._mit_stream_active = False
        mode_val = self._current_mode()
        try:
            ok = self.client.set_run_mode(mode_val, disable_first=True)
            self._append_log(
                f"切换模式 -> {RUN_MODE_NAMES.get(mode_val, mode_val)} ({'成功' if ok else '已发送'})，已先失能。"
            )
        except Exception as e:
            QtWidgets.QMessageBox.warning(self, "切换模式失败", str(e))

    def on_send_command(self) -> None:
        if not self.client.is_connected:
            QtWidgets.QMessageBox.warning(self, "未连接", "请先连接 CAN 接口。")
            return
        mode = self._current_mode()
        try:
            if mode == int(RunMode.POSITION_PP):
                self._mit_stream_active = False
                deg = self.sp_angle_deg.value()
                rad = math.radians(deg)
                spd = abs(self.sp_speed.value())
                if self._is_24v_mode():
                    self.client.write_param(0x7018, SAFE_24V_DEFAULT_CURRENT_A)
                self.client.write_param(0x7017, spd)
                self.client.write_param(0x7024, spd)
                ok = self.client.write_param(0x7016, rad)
                self._append_log(f"转角指令: {deg:.1f}° ({rad:.3f} rad), 限速 {spd:.2f} rad/s -> {'OK' if ok else '无应答'}")

            elif mode == int(RunMode.VELOCITY):
                self._mit_stream_active = False
                vel = self.sp_speed.value()
                if self._is_24v_mode():
                    self.client.write_param(0x7018, SAFE_24V_DEFAULT_CURRENT_A)
                ok = self.client.write_param(0x700A, vel)
                rpm = vel * 60.0 / (2.0 * math.pi)
                self._append_log(f"转速指令: {vel:.2f} rad/s ({rpm:.1f} rpm) -> {'OK' if ok else '无应答'}")

            else:
                rad = math.radians(self.sp_angle_deg.value())
                vel = self.sp_speed.value()
                kp = self.sp_mit_kp.value()
                kd = self.sp_mit_kd.value()
                self.client.send_motion_control(rad, vel, kp, kd, 0.0)
                self._mit_stream_active = True
                self._append_log(
                    f"MIT ({self.client.model}) 跟踪: {self.sp_angle_deg.value():.1f}°, v={vel:.2f}, Kp={kp:.1f}, Kd={kd:.2f}"
                )
        except Exception as e:
            self._mit_stream_active = False
            self._append_log(f"发送指令失败: {e}")

    def on_jog_deg(self, deg: int) -> None:
        if not self.client.is_connected:
            QtWidgets.QMessageBox.warning(self, "未连接", "请先连接 CAN 接口。")
            return
        spec = self._current_spec()
        if deg == 0:
            tgt_rad = 0.0
        else:
            tgt_rad = self.client.telemetry.position_rad + math.radians(deg)
        tgt_rad = max(spec.p_min, min(spec.p_max, tgt_rad))
        self.sp_angle_deg.setValue(math.degrees(tgt_rad))
        self.on_send_command()

    def on_zero_velocity(self) -> None:
        if not self.client.is_connected:
            return
        self.sp_speed.setValue(0.0)
        try:
            ok = self.client.write_param(0x700A, 0.0)
            self._append_log(f"转速归零 -> {'OK' if ok else '已发送'}")
        except Exception as e:
            self._append_log(f"转速归零失败: {e}")

    def on_set_zero(self) -> None:
        if not self.client.is_connected:
            return
        reply = QtWidgets.QMessageBox.question(
            self, "确认设零", "确定将当前机械位置设为 0° 零点吗？", QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No
        )
        if reply == QtWidgets.QMessageBox.Yes:
            try:
                ok = self.client.set_zero()
                self.sp_angle_deg.setValue(0.0)
                self._append_log(f"已设当前位置为零点 -> {'成功' if ok else '无应答'}")
            except Exception as e:
                self._append_log(f"设零失败: {e}")

    # ------------------------------------------------------------------
    # Start / Stop / E-Stop
    # ------------------------------------------------------------------

    def on_enable(self) -> None:
        if not self.client.is_connected:
            QtWidgets.QMessageBox.warning(self, "未连接", "请先连接 CAN 接口。")
            return
        try:
            ok = self.client.enable()
            self._append_log(f"启动 / 使能 -> {'成功' if ok else '已发送(无应答)'}")
        except Exception as e:
            self._append_log(f"使能失败: {e}")

    def on_disable(self) -> None:
        self._mit_stream_active = False
        if not self.client.is_connected:
            return
        try:
            if self._current_mode() == int(RunMode.VELOCITY) and self.client.protocol == "Private":
                try:
                    self.client.write_param(0x700A, 0.0)
                except Exception:
                    pass
            ok = self.client.disable(clear_fault=False)
            self._append_log(f"停止 / 失能 -> {'成功' if ok else '已发送'}")
        except Exception as e:
            self._append_log(f"失能失败: {e}")

    def on_estop(self) -> None:
        self._mit_stream_active = False
        if self.client.is_connected:
            try:
                self.client.emergency_stop()
            except Exception:
                pass
        self._append_log("!!! [急停] 已立即失能停止。")

    def on_clear_fault(self) -> None:
        if not self.client.is_connected:
            return
        try:
            ok = self.client.disable(clear_fault=True)
            self._append_log(f"清除故障 -> {'成功' if ok else '无应答'}")
        except Exception as e:
            self._append_log(f"清除故障失败: {e}")

    # ------------------------------------------------------------------
    # Timers (MIT 40Hz & Telemetry Refresh)
    # ------------------------------------------------------------------

    def _on_mit_stream_tick(self) -> None:
        if not self._mit_stream_active or not self.client.is_connected:
            return
        try:
            self.client.send_motion_control(
                math.radians(self.sp_angle_deg.value()),
                self.sp_speed.value(),
                self.sp_mit_kp.value(),
                self.sp_mit_kd.value(),
                0.0,
            )
        except Exception as e:
            self._mit_stream_active = False
            self._append_log(f"MIT 连续发送中断: {e}")

    def _on_ui_tick(self) -> None:
        self._poll_counter += 1
        if (
            self.client.is_connected
            and self.client.protocol == "Private"
            and self._poll_counter % 4 == 0
            and not self._mit_stream_active
        ):
            def _bg_poll() -> None:
                try:
                    self.client.read_param(0x701C, timeout=0.04)  # VBUS
                    self.client.read_param(0x7019, timeout=0.04)  # mechPos
                    self.client.read_param(0x701B, timeout=0.04)  # mechVel
                except Exception:
                    pass
            threading.Thread(target=_bg_poll, daemon=True).start()

        t = self.client.telemetry
        if t.vbus_v is not None:
            self.lbl_vbus.setText(f"{t.vbus_v:.2f} V")
            if self._is_24v_mode():
                if t.vbus_v < SAFE_24V_VBUS_WARN_LOW:
                    c = "#ef4444"
                elif t.vbus_v > SAFE_24V_VBUS_WARN_HIGH:
                    c = "#f59e0b"
                else:
                    c = "#4ade80"
            else:
                if t.vbus_v < 20.0 or t.vbus_v > 60.0:
                    c = "#ef4444"
                else:
                    c = "#4ade80"
            self.lbl_vbus.setStyleSheet(f"color: {c}; font-weight: bold;")
        else:
            self.lbl_vbus.setText("--.- V")

        self.lbl_pos.setText(f"{t.position_deg:.1f}° ({t.position_rad:.2f} rad)")
        self.lbl_vel.setText(f"{t.velocity_rad_s:.2f} rad/s ({t.velocity_rpm:.1f} rpm)")

        state_txt = MODE_STATE_NAMES.get(t.mode_state, str(t.mode_state))
        if t.fault_bits:
            self.lbl_state.setText(f"{state_txt} | 故障: {'; '.join(t.fault_list)}")
            self.lbl_state.setStyleSheet("color: #ef4444; font-weight: bold;")
        else:
            c = "#4ade80" if t.mode_state == 2 else "#cbd5e1"
            self.lbl_state.setText(f"{state_txt} | 正常")
            self.lbl_state.setStyleSheet(f"color: {c}; font-weight: bold;")


def main() -> int:
    signal.signal(signal.SIGINT, signal.SIG_DFL)
    app = QtWidgets.QApplication(sys.argv)
    app.setStyleSheet(DARK_QSS)
    win = RobStride00Window()
    win.show()
    return app.exec_()


if __name__ == "__main__":
    sys.exit(main())
