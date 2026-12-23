#!/usr/bin/env python3
"""
RobStride 00 (RS00 / RSQDD-PG-05-14-01A) CAN Protocol & 24V Safe Driver.

Supports:
  - RobStride Private Protocol (29-bit extended CAN, 1 Mbps)
  - RobStride MIT Protocol (11-bit standard CAN, 1 Mbps)
  - Passive & read-only CANopen detection (0x700+id / SDO 0x600+id)
  - 24V / 6.25A (150W) power supply safety limits & VBUS watchdog
"""

from __future__ import annotations

import math
import os
import platform
import struct
import threading
import time
from dataclasses import dataclass, field
from enum import IntEnum
from typing import Any, Callable, Dict, List, Optional, Tuple

import can

try:
    import serial
    import serial.tools.list_ports
except ImportError:  # pragma: no cover
    serial = None  # type: ignore


def list_serial_ports(prefer: str = "all") -> List[Tuple[str, str]]:
    """
    List real USB serial ports with friendly hardware labels.
    prefer: 'damiao', 'robstride_at', or 'all'
    Returns list of (device, label).
    """
    if serial is None:
        return []
    ports = list(serial.tools.list_ports.comports())
    damiao_list: List[Tuple[str, str]] = []
    ch340_list: List[Tuple[str, str]] = []
    other_list: List[Tuple[str, str]] = []
    is_win = platform.system() == "Windows"

    for p in ports:
        dev = p.device
        desc = (p.description or "").strip()
        vid = p.vid
        pid = p.pid
        if not is_win and vid is None and dev.startswith("/dev/ttyS"):
            continue
        is_damiao = (vid == 0x2E88 and pid == 0x4603) or ("DAMIAO" in desc.upper())
        is_ch340 = (vid == 0x1A86) or ("CH340" in desc.upper()) or ("CH341" in desc.upper())
        if is_damiao:
            damiao_list.append((dev, f"{dev}  [达妙 USB-CAN (免驱)]"))
        elif is_ch340:
            ch340_list.append((dev, f"{dev}  [CH340 USB串口]"))
        else:
            other_list.append((dev, f"{dev}  [{desc or 'USB Serial'}]"))

    if prefer == "damiao":
        return damiao_list + other_list + ch340_list
    if prefer == "robstride_at":
        return ch340_list + other_list + damiao_list
    return damiao_list + ch340_list + other_list


def list_socketcan_interfaces() -> List[str]:
    """List Linux SocketCAN interfaces (can0, can1, ...)."""
    if platform.system() != "Linux":
        return []
    net_dir = "/sys/class/net"
    if not os.path.isdir(net_dir):
        return []
    out = []
    for name in sorted(os.listdir(net_dir)):
        if name.startswith(("can", "vcan", "slcan")):
            out.append(name)
    return out


def detect_can_defaults() -> Tuple[str, str]:
    """
    Return locked-down default (bustype, channel) for current OS:
      - Windows -> ('pcan', 'PCAN_USBBUS1')  [Purple Isolated PCAN-USB]
      - Linux   -> ('socketcan', first_can or 'can0')  [PCAN-USB / gs_usb via SocketCAN]
    """
    if platform.system() == "Windows":
        return ("pcan", "PCAN_USBBUS1")
    cans = list_socketcan_interfaces()
    if cans:
        return ("socketcan", cans[0])
    return ("socketcan", "can0")


# =============================================================================
# Damiao USB-to-CAN (DM-USB-CAN, VID:PID 2E88:4603) Serial Bridge
# =============================================================================

DAMIAO_BITRATE_MAP: Dict[int, int] = {
    1000000: 0,
    800000: 1,
    666000: 2,
    500000: 3,
    400000: 4,
    250000: 5,
    200000: 6,
    125000: 7,
}


def damiao_crc8(data: bytes) -> int:
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc >> 1) ^ 0x8C) if (crc & 0x01) else (crc >> 1)
    return crc


def encode_damiao_tx_frame(msg: can.Message) -> bytes:
    """
    Encode a python-can Message into Damiao USB-CAN 30-byte TX packet:
      [0..1]  0x55 0xAA  header
      [2]     0x1E       length (30)
      [3]     0x03       non-feedback CAN forward
      [4..7]  send_times (uint32 LE = 1)
      [8..11] interval   (uint32 LE = 10)
      [12]    id_type    (0=Std 11-bit, 1=Ext 29-bit)
      [13..16] can_id    (uint32 LE)
      [17]    frame_type (0=Data, 1=Remote)
      [18]    dlc        (0..8)
      [19]    idAcc      (0)
      [20]    dataAcc    (0)
      [21..28] data      (8 bytes)
      [29]    crc8       (CRC8 over bytes 0..29 with [29]=0)
    """
    raw_data = bytes(msg.data[:8]).ljust(8, b"\x00")
    frame = bytearray()
    frame.extend(b"\x55\xAA")
    frame.append(0x1E)
    frame.append(0x03)
    frame.extend(struct.pack("<I", 1))
    frame.extend(struct.pack("<I", 10))
    frame.append(1 if msg.is_extended_id else 0)
    frame.extend(struct.pack("<I", msg.arbitration_id & 0x1FFFFFFF))
    frame.append(1 if msg.is_remote_frame else 0)
    frame.append(min(8, len(msg.data)))
    frame.append(0)  # idAcc
    frame.append(0)  # dataAcc
    frame.extend(raw_data)
    frame.append(0)  # CRC placeholder
    frame[-1] = damiao_crc8(bytes(frame))
    return bytes(frame)


def pop_damiao_rx_frame(rx_buf: bytearray, id_little_endian: bool = True) -> Optional[can.Message]:
    """
    Extract one 16-byte Damiao USB-CAN RX packet:
      [0]     0xAA header
      [1]     cmd  (0x11 = CAN RX success, 0x12 = TX ack)
      [2]     info (bits 0..5 = DLC, bit 6 = IDE, bit 7 = RTR)
      [3..6]  can_id (4 bytes)
      [7..14] data (8 bytes)
      [15]    0x55 footer
    """
    while len(rx_buf) >= 16:
        idx = rx_buf.find(b"\xAA")
        if idx < 0:
            rx_buf.clear()
            return None
        if idx > 0:
            del rx_buf[:idx]
        if len(rx_buf) < 16:
            return None
        if rx_buf[15] != 0x55:
            del rx_buf[0]
            continue

        frame = bytes(rx_buf[:16])
        del rx_buf[:16]

        cmd = frame[1]
        if cmd != 0x11:
            continue

        info = frame[2]
        fmt = "<I" if id_little_endian else ">I"
        arb_id = struct.unpack(fmt, frame[3:7])[0]
        if info != 0:
            dlc = min(8, info & 0x3F)
            is_ext = bool((info >> 6) & 0x01)
            is_rtr = bool((info >> 7) & 0x01)
        else:
            dlc = 8
            is_ext = arb_id > 0x7FF
            is_rtr = False

        return can.Message(
            arbitration_id=arb_id & (0x1FFFFFFF if is_ext else 0x7FF),
            data=frame[7 : 7 + dlc],
            is_extended_id=is_ext,
            is_remote_frame=is_rtr,
            timestamp=time.time(),
        )
    return None


class DamiaoSerialBus:
    """
    python-can compatible Bus wrapper for Damiao USB-to-CAN (DM-USB-CAN, 2E88:4603).
    Driverless USB CDC on Windows 10/11 and Ubuntu Linux!
    """

    def __init__(
        self,
        channel: str,
        bitrate: int = 1000000,
        baudrate: int = 921600,
        id_little_endian: bool = True,
    ) -> None:
        if serial is None:
            raise RuntimeError("未安装 pyserial，请先执行: pip install pyserial")
        if bitrate not in DAMIAO_BITRATE_MAP:
            raise ValueError(f"达妙 USB-CAN 不支持的 CAN 波特率: {bitrate}")
        self.channel = channel
        self.bitrate = int(bitrate)
        self.id_little_endian = id_little_endian
        self._tx_lock = threading.Lock()
        self._rx_buf = bytearray()
        self._ser = serial.Serial(
            port=self.channel,
            baudrate=int(baudrate),
            timeout=0.02,
            write_timeout=0.2,
        )
        # Configure CAN bitrate: 55 05 <idx> AA 55 (idx=0 -> 1 Mbps)
        time.sleep(0.05)
        self._ser.reset_input_buffer()
        self._ser.write(struct.pack("BBBBB", 0x55, 0x05, DAMIAO_BITRATE_MAP[self.bitrate], 0xAA, 0x55))
        self._ser.flush()
        time.sleep(0.15)
        self._ser.reset_input_buffer()

    def send(self, msg: can.Message, timeout: Optional[float] = None) -> None:
        pkt = encode_damiao_tx_frame(msg)
        with self._tx_lock:
            self._ser.write(pkt)
            self._ser.flush()

    def recv(self, timeout: Optional[float] = 0.05) -> Optional[can.Message]:
        deadline = time.time() + (timeout if timeout is not None else 0.05)
        while True:
            msg = pop_damiao_rx_frame(self._rx_buf, id_little_endian=self.id_little_endian)
            if msg is not None:
                return msg
            rem = deadline - time.time()
            if rem <= 0:
                return None
            n_wait = self._ser.in_waiting
            if n_wait > 0:
                chunk = self._ser.read(n_wait)
            else:
                self._ser.timeout = min(rem, 0.02)
                chunk = self._ser.read(1)
            if chunk:
                self._rx_buf.extend(chunk)

    def shutdown(self) -> None:
        try:
            if self._ser and self._ser.is_open:
                self._ser.close()
        except Exception:
            pass


# =============================================================================
# RobStride Official USB-CAN (CAN_FDV01 / CH340) AT-Serial Bridge
# =============================================================================

AT_SERIAL_BAUDRATE = 921600


def encode_at_can_frame(msg: can.Message) -> bytes:
    """
    Encode a python-can Message into RobStride/CyberGear CH340 AT-CAN binary frame:
      Header : b'AT' (0x41 0x54)
      ID (4B): big-endian STM32/GD32 bxCAN TIxR layout:
                 Extended (29-bit): ((arb_id & 0x1FFFFFFF) << 3) | 0x04
                 Standard (11-bit): ((arb_id & 0x7FF) << 21)
      DLC(1B): payload length (0..8)
      Data   : payload bytes
      Tail   : b'\r\n' (0x0D 0x0A)
    """
    data = bytes(msg.data)
    if msg.is_extended_id:
        packed_id = ((msg.arbitration_id & 0x1FFFFFFF) << 3) | 0x04
    else:
        packed_id = (msg.arbitration_id & 0x7FF) << 21
    return b"AT" + struct.pack(">IB", packed_id, len(data)) + data + b"\r\n"


def pop_at_can_frame(rx_buf: bytearray) -> Optional[can.Message]:
    """
    Extract one complete AT-CAN frame from a streaming bytearray buffer.
    Length-validated so embedded 0x0D 0x0A inside CAN payload never splits frames,
    and non-CAN status lines (e.g. 'OK\r\n') are safely skipped.
    """
    while True:
        idx = rx_buf.find(b"AT")
        if idx < 0:
            # Keep last byte in case it's 'A' of a split 'AT' header
            if len(rx_buf) > 1:
                del rx_buf[:-1]
            return None
        if idx > 0:
            del rx_buf[:idx]

        # Need at least 2(AT) + 4(ID) + 1(DLC) = 7 bytes
        if len(rx_buf) < 7:
            return None

        dlc = rx_buf[6]
        if dlc > 64:
            # False 'AT' match in noise/text -> shift by 1 byte and resync
            del rx_buf[0]
            continue

        total_len = 7 + dlc + 2
        if len(rx_buf) < total_len:
            return None

        if rx_buf[7 + dlc : total_len] != b"\r\n":
            # Tail mismatch -> false 'AT' header, shift by 1 byte and resync
            del rx_buf[0]
            continue

        packed_id = struct.unpack(">I", bytes(rx_buf[2:6]))[0]
        payload = bytes(rx_buf[7 : 7 + dlc])
        del rx_buf[:total_len]

        is_ext = bool(packed_id & 0x04)
        if is_ext:
            arb_id = (packed_id >> 3) & 0x1FFFFFFF
        else:
            arb_id = (packed_id >> 21) & 0x7FF

        return can.Message(
            arbitration_id=arb_id,
            data=payload,
            is_extended_id=is_ext,
            timestamp=time.time(),
        )


class RobStrideATSerialBus:
    """
    Minimal python-can compatible Bus wrapper for RobStride official CH340 USB-CAN
    (CAN_FDV01, 921600 bps, AT transparent CAN framing).
    Works identically on Linux (/dev/ttyUSB0) and Windows (COMx).
    """

    def __init__(self, channel: str, baudrate: int = AT_SERIAL_BAUDRATE) -> None:
        if serial is None:
            raise RuntimeError("未安装 pyserial，请先执行: pip install pyserial")
        self.channel = channel
        self.baudrate = int(baudrate)
        self._tx_lock = threading.Lock()
        self._rx_buf = bytearray()
        self._ser = serial.Serial(
            port=self.channel,
            baudrate=self.baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.02,
            write_timeout=0.2,
        )
        # Wake adapter into AT transparent CAN mode
        time.sleep(0.05)
        self._ser.reset_input_buffer()
        self._ser.write(b"AT+AT\r\n")
        self._ser.flush()
        time.sleep(0.18)
        self._ser.reset_input_buffer()

    def send(self, msg: can.Message, timeout: Optional[float] = None) -> None:
        frame = encode_at_can_frame(msg)
        with self._tx_lock:
            self._ser.write(frame)
            self._ser.flush()

    def recv(self, timeout: Optional[float] = 0.05) -> Optional[can.Message]:
        deadline = time.time() + (timeout if timeout is not None else 0.05)
        while True:
            msg = pop_at_can_frame(self._rx_buf)
            if msg is not None:
                return msg

            now = time.time()
            rem = deadline - now
            if rem <= 0:
                return None

            n_wait = self._ser.in_waiting
            if n_wait > 0:
                chunk = self._ser.read(n_wait)
            else:
                self._ser.timeout = min(rem, 0.02)
                chunk = self._ser.read(1)
            if chunk:
                self._rx_buf.extend(chunk)

    def shutdown(self) -> None:
        try:
            if self._ser and self._ser.is_open:
                self._ser.close()
        except Exception:
            pass


# =============================================================================
# RobStride RS-Series Physical & Protocol Constants (RS00 ~ RS06, CAN 2.0)
# =============================================================================

@dataclass(frozen=True)
class MotorModelSpec:
    name: str
    p_min: float
    p_max: float
    v_min: float
    v_max: float
    t_min: float
    t_max: float
    kp_min: float
    kp_max: float
    kd_min: float
    kd_max: float
    desc: str


MOTOR_MODEL_SPECS: Dict[str, MotorModelSpec] = {
    "RS00": MotorModelSpec("RS00", -12.57, 12.57, -33.0, 33.0, -14.0, 14.0, 0.0, 500.0, 0.0, 5.0, "RS00 (14 N·m / 33 rad/s)"),
    "RS01": MotorModelSpec("RS01", -12.57, 12.57, -44.0, 44.0, -17.0, 17.0, 0.0, 500.0, 0.0, 5.0, "RS01 (17 N·m / 44 rad/s)"),
    "RS02": MotorModelSpec("RS02", -12.57, 12.57, -44.0, 44.0, -17.0, 17.0, 0.0, 500.0, 0.0, 5.0, "RS02 (17 N·m / 44 rad/s)"),
    "RS03": MotorModelSpec("RS03", -12.57, 12.57, -20.0, 20.0, -60.0, 60.0, 0.0, 5000.0, 0.0, 100.0, "RS03 (60 N·m / 20 rad/s)"),
    "RS04": MotorModelSpec("RS04", -12.57, 12.57, -15.0, 15.0, -120.0, 120.0, 0.0, 5000.0, 0.0, 100.0, "RS04 (120 N·m / 15 rad/s)"),
    "RS05": MotorModelSpec("RS05", -12.57, 12.57, -50.0, 50.0, -5.5, 5.5, 0.0, 500.0, 0.0, 5.0, "RS05 (5.5 N·m / 50 rad/s)"),
    "RS06": MotorModelSpec("RS06", -12.57, 12.57, -50.0, 50.0, -36.0, 36.0, 0.0, 5000.0, 0.0, 100.0, "RS06 (36 N·m / 50 rad/s)"),
}

RS00_P_MIN, RS00_P_MAX = -12.57, 12.57   # rad (~ +/-4*pi)
RS00_V_MIN, RS00_V_MAX = -33.0, 33.0     # rad/s (~ +/-315 rpm at 48V)
RS00_T_MIN, RS00_T_MAX = -14.0, 14.0     # N*m
RS00_KP_MIN, RS00_KP_MAX = 0.0, 500.0
RS00_KD_MIN, RS00_KD_MAX = 0.0, 5.0
RS00_KT = 1.48                           # N*m / A (approx)
RS00_GEAR_RATIO = 10.0

# 24V / 6.25A (150W) Safe Guardrails
SAFE_24V_MAX_CURRENT_A = 3.5             # Conservative cap for 6.25A PSU (leaves headroom for transients)
SAFE_24V_DEFAULT_CURRENT_A = 2.5         # Initial safe current limit
SAFE_24V_MAX_TORQUE_NM = 5.0             # Conservative torque cap in 24V mode
SAFE_24V_DEFAULT_TORQUE_NM = 3.5         # Initial safe torque limit
SAFE_24V_MAX_VEL_RAD_S = 12.5            # ~120 rpm (below ~155 rpm 24V back-EMF ceiling)
SAFE_24V_DEFAULT_VEL_RAD_S = 6.0         # ~57 rpm
SAFE_24V_VBUS_WARN_LOW = 21.5            # V: PSU sagging warning
SAFE_24V_VBUS_TRIP_LOW = 19.0            # V: Auto-disable trip
SAFE_24V_VBUS_WARN_HIGH = 28.5           # V: Regen spike warning
SAFE_24V_VBUS_TRIP_HIGH = 34.0           # V: Auto-disable trip (well below 60V driver limit, protects 24V PSU)


class CommType(IntEnum):
    """RobStride Private Protocol 5-bit communication types (CAN ID bits 28..24)."""
    GET_ID = 0
    MOTION_CONTROL = 1
    FEEDBACK = 2
    ENABLE = 3
    DISABLE = 4
    SET_ZERO = 6
    SET_CAN_ID = 7
    READ_PARAM = 17
    WRITE_PARAM = 18
    FAULT_FEEDBACK = 21
    SAVE_DATA = 22
    SET_BAUDRATE = 23
    ACTIVE_REPORT = 24
    SET_PROTOCOL = 25


class RunMode(IntEnum):
    """Parameter 0x7005 (run_mode) values in Private Protocol."""
    MIT_MOTION = 0      # 运控模式 (Type 1)
    POSITION_PP = 1     # 位置模式 (PP)
    VELOCITY = 2        # 速度模式
    CURRENT = 3         # 电流模式
    POSITION_CSP = 5    # 位置模式 (CSP)


RUN_MODE_NAMES: Dict[int, str] = {
    0: "0 - 运控模式 (MIT/Motion)",
    1: "1 - 位置模式 (PP)",
    2: "2 - 速度模式 (Velocity)",
    3: "3 - 电流模式 (Current)",
    5: "5 - 位置模式 (CSP)",
}

MODE_STATE_NAMES: Dict[int, str] = {
    0: "Reset (失能)",
    1: "Cali (标定中)",
    2: "Motor (使能运行)",
    3: "Unknown",
}

FAULT_BIT_NAMES: List[Tuple[int, str]] = [
    (0, "欠压故障 (Undervoltage)"),
    (1, "驱动过流/芯片故障 (Driver/OC)"),
    (2, "过温故障 (Overtemp)"),
    (3, "磁编码器故障 (Encoder)"),
    (4, "堵转/过载故障 (Stall/Overload)"),
    (5, "未标定 (Uncalibrated)"),
]


@dataclass(frozen=True)
class ParamSpec:
    index: int
    name: str
    dtype: str      # 'u8', 'u16', 'i16', 'u32', 'f32'
    unit: str
    access: str     # 'R', 'W', 'R/W'
    desc: str


PARAM_TABLE: Dict[int, ParamSpec] = {
    0x7005: ParamSpec(0x7005, "run_mode", "u8", "-", "R/W", "运行模式 (0:运控 1:PP 2:速度 3:电流 5:CSP)"),
    0x7006: ParamSpec(0x7006, "iq_ref", "f32", "A", "R/W", "电流模式 Iq 指令"),
    0x700A: ParamSpec(0x700A, "spd_ref", "f32", "rad/s", "R/W", "速度模式转速指令"),
    0x700B: ParamSpec(0x700B, "limit_torque", "f32", "N·m", "R/W", "转矩限制"),
    0x7010: ParamSpec(0x7010, "cur_kp", "f32", "-", "R/W", "电流环 Kp"),
    0x7011: ParamSpec(0x7011, "cur_ki", "f32", "-", "R/W", "电流环 Ki"),
    0x7014: ParamSpec(0x7014, "cur_filt_gain", "f32", "-", "R/W", "电流滤波系数"),
    0x7016: ParamSpec(0x7016, "loc_ref", "f32", "rad", "R/W", "位置模式角度指令"),
    0x7017: ParamSpec(0x7017, "limit_spd", "f32", "rad/s", "R/W", "位置模式速度限制"),
    0x7018: ParamSpec(0x7018, "limit_cur", "f32", "A", "R/W", "速度/位置模式电流限制"),
    0x7019: ParamSpec(0x7019, "mechPos", "f32", "rad", "R", "负载端计圈机械角度"),
    0x701A: ParamSpec(0x701A, "iqf", "f32", "A", "R", "Iq 滤波电流反馈"),
    0x701B: ParamSpec(0x701B, "mechVel", "f32", "rad/s", "R", "负载端转速反馈"),
    0x701C: ParamSpec(0x701C, "VBUS", "f32", "V", "R", "母线电压"),
    0x701E: ParamSpec(0x701E, "loc_kp", "f32", "-", "R/W", "位置环 Kp"),
    0x701F: ParamSpec(0x701F, "spd_kp", "f32", "-", "R/W", "速度环 Kp"),
    0x7020: ParamSpec(0x7020, "spd_ki", "f32", "-", "R/W", "速度环 Ki"),
    0x7022: ParamSpec(0x7022, "acc_rad", "f32", "rad/s²", "R/W", "速度模式加速度"),
    0x7024: ParamSpec(0x7024, "vel_max", "f32", "rad/s", "R/W", "PP模式最大速度"),
    0x7025: ParamSpec(0x7025, "acc_set", "f32", "rad/s²", "R/W", "PP模式加速度"),
}


# =============================================================================
# Math / Bit-Packing Helpers
# =============================================================================

def clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, float(val)))


def float_to_uint(val: float, v_min: float, v_max: float, bits: int) -> int:
    val = clamp(val, v_min, v_max)
    span = v_max - v_min
    return int(round((val - v_min) * ((1 << bits) - 1) / span))


def uint_to_float(raw: int, v_min: float, v_max: float, bits: int) -> float:
    span = v_max - v_min
    return float(raw) * span / ((1 << bits) - 1) + v_min


def decode_fault_bits(fault_bits: int) -> List[str]:
    if fault_bits == 0:
        return []
    msgs = []
    for bit, label in FAULT_BIT_NAMES:
        if fault_bits & (1 << bit):
            msgs.append(label)
    if not msgs:
        msgs.append(f"未知故障位 (0x{fault_bits:02X})")
    return msgs


# =============================================================================
# Telemetry & Discovery Dataclasses
# =============================================================================

@dataclass
class MotorTelemetry:
    timestamp: float = 0.0
    protocol: str = "Unknown"       # "Private", "MIT", "CANopen"
    motor_id: int = 127
    position_rad: float = 0.0
    velocity_rad_s: float = 0.0
    torque_nm: float = 0.0
    temp_c: float = 0.0
    vbus_v: Optional[float] = None
    iqf_a: Optional[float] = None
    mech_pos_rad: Optional[float] = None
    mech_vel_rad_s: Optional[float] = None
    run_mode: Optional[int] = None
    mode_state: int = 0             # 0=Reset, 1=Cali, 2=Motor(Enabled)
    fault_bits: int = 0
    fault_32: int = 0
    mcu_uid: Optional[str] = None
    rx_count: int = 0

    @property
    def position_deg(self) -> float:
        return math.degrees(self.position_rad)

    @property
    def velocity_rpm(self) -> float:
        return self.velocity_rad_s * 60.0 / (2.0 * math.pi)

    @property
    def fault_list(self) -> List[str]:
        return decode_fault_bits(self.fault_bits)


@dataclass
class DiscoveredMotor:
    protocol: str                   # "Private", "MIT", "CANopen"
    motor_id: int
    detail: str = ""
    mcu_uid: Optional[str] = None
    vbus_v: Optional[float] = None
    run_mode: Optional[int] = None


@dataclass
class SafeLimits:
    enabled_24v_guard: bool = True
    max_current_a: float = SAFE_24V_DEFAULT_CURRENT_A
    max_torque_nm: float = SAFE_24V_DEFAULT_TORQUE_NM
    max_vel_rad_s: float = SAFE_24V_DEFAULT_VEL_RAD_S
    vbus_trip_low: float = SAFE_24V_VBUS_TRIP_LOW
    vbus_trip_high: float = SAFE_24V_VBUS_TRIP_HIGH


# =============================================================================
# Frame Encoding & Decoding
# =============================================================================

def build_private_id(comm_type: int, extra_data: int, target_id: int) -> int:
    return ((comm_type & 0x1F) << 24) | ((extra_data & 0xFFFF) << 8) | (target_id & 0xFF)


def encode_private_motion(
    motor_id: int,
    pos_rad: float,
    vel_rad_s: float,
    kp: float,
    kd: float,
    torque_nm: float,
    spec: Optional[MotorModelSpec] = None,
) -> can.Message:
    s = spec or MOTOR_MODEL_SPECS["RS00"]
    t_u16 = float_to_uint(torque_nm, s.t_min, s.t_max, 16)
    p_u16 = float_to_uint(pos_rad, s.p_min, s.p_max, 16)
    v_u16 = float_to_uint(vel_rad_s, s.v_min, s.v_max, 16)
    kp_u16 = float_to_uint(kp, s.kp_min, s.kp_max, 16)
    kd_u16 = float_to_uint(kd, s.kd_min, s.kd_max, 16)
    arb_id = build_private_id(CommType.MOTION_CONTROL, t_u16, motor_id)
    data = struct.pack(">HHHH", p_u16, v_u16, kp_u16, kd_u16)
    return can.Message(arbitration_id=arb_id, data=data, is_extended_id=True)


def decode_private_feedback(msg: can.Message, spec: Optional[MotorModelSpec] = None) -> Optional[Dict[str, Any]]:
    if not msg.is_extended_id or len(msg.data) < 8:
        return None
    comm_type = (msg.arbitration_id >> 24) & 0x1F
    if comm_type != CommType.FEEDBACK:
        return None
    s = spec or MOTOR_MODEL_SPECS["RS00"]
    motor_id = (msg.arbitration_id >> 8) & 0xFF
    fault_bits = (msg.arbitration_id >> 16) & 0x3F
    mode_state = (msg.arbitration_id >> 22) & 0x03
    host_id = msg.arbitration_id & 0xFF
    p_raw, v_raw, t_raw, temp_raw = struct.unpack(">HHHH", bytes(msg.data[:8]))
    return {
        "motor_id": motor_id,
        "host_id": host_id,
        "fault_bits": fault_bits,
        "mode_state": mode_state,
        "position_rad": uint_to_float(p_raw, s.p_min, s.p_max, 16),
        "velocity_rad_s": uint_to_float(v_raw, s.v_min, s.v_max, 16),
        "torque_nm": uint_to_float(t_raw, s.t_min, s.t_max, 16),
        "temp_c": temp_raw * 0.1,
    }


def encode_mit_command(
    motor_id: int,
    pos_rad: float,
    vel_rad_s: float,
    kp: float,
    kd: float,
    torque_nm: float,
    spec: Optional[MotorModelSpec] = None,
) -> can.Message:
    s = spec or MOTOR_MODEL_SPECS["RS00"]
    p_int = float_to_uint(pos_rad, s.p_min, s.p_max, 16)
    v_int = float_to_uint(vel_rad_s, s.v_min, s.v_max, 12)
    kp_int = float_to_uint(kp, s.kp_min, s.kp_max, 12)
    kd_int = float_to_uint(kd, s.kd_min, s.kd_max, 12)
    t_int = float_to_uint(torque_nm, s.t_min, s.t_max, 12)
    data = bytes([
        (p_int >> 8) & 0xFF,
        p_int & 0xFF,
        (v_int >> 4) & 0xFF,
        ((v_int & 0x0F) << 4) | ((kp_int >> 8) & 0x0F),
        kp_int & 0xFF,
        (kd_int >> 4) & 0xFF,
        ((kd_int & 0x0F) << 4) | ((t_int >> 8) & 0x0F),
        t_int & 0xFF,
    ])
    return can.Message(arbitration_id=motor_id & 0x7FF, data=data, is_extended_id=False)


def decode_mit_feedback(msg: can.Message, spec: Optional[MotorModelSpec] = None) -> Optional[Dict[str, Any]]:
    if msg.is_extended_id or len(msg.data) < 6:
        return None
    s = spec or MOTOR_MODEL_SPECS["RS00"]
    d = bytes(msg.data)
    motor_id = d[0] & 0xFF
    p_raw = (d[1] << 8) | d[2]
    v_raw = (d[3] << 4) | (d[4] >> 4)
    t_raw = ((d[4] & 0x0F) << 8) | d[5]
    temp_c = 0.0
    if len(d) >= 8:
        # RobStride MIT mode puts temp in bytes 6-7 (either uint16*0.1 or single byte C)
        raw_t = (d[6] << 8) | d[7]
        temp_c = raw_t * 0.1 if raw_t > 150 else float(d[6])
    return {
        "motor_id": motor_id,
        "position_rad": uint_to_float(p_raw, s.p_min, s.p_max, 16),
        "velocity_rad_s": uint_to_float(v_raw, s.v_min, s.v_max, 12),
        "torque_nm": uint_to_float(t_raw, s.t_min, s.t_max, 12),
        "temp_c": temp_c,
    }


def decode_param_value(index: int, raw4: bytes) -> Any:
    spec = PARAM_TABLE.get(index)
    dtype = spec.dtype if spec else "f32"
    if dtype == "u8":
        return raw4[0]
    if dtype == "u16":
        return struct.unpack("<H", raw4[:2])[0]
    if dtype == "i16":
        return struct.unpack("<h", raw4[:2])[0]
    if dtype == "u32":
        return struct.unpack("<I", raw4[:4])[0]
    return struct.unpack("<f", raw4[:4])[0]


def encode_param_payload(index: int, value: Any) -> bytes:
    spec = PARAM_TABLE.get(index)
    dtype = spec.dtype if spec else "f32"
    if dtype == "u8":
        return struct.pack("<H2xB3x", index, int(value) & 0xFF)
    if dtype == "u16":
        return struct.pack("<H2xH2x", index, int(value) & 0xFFFF)
    if dtype == "i16":
        return struct.pack("<H2xh2x", index, int(value))
    if dtype == "u32":
        return struct.pack("<H2xI", index, int(value) & 0xFFFFFFFF)
    return struct.pack("<H2xf", index, float(value))


# =============================================================================
# RobStride 00 Client (Thread-Safe SocketCAN Manager)
# =============================================================================

class RobStride00Client:
    """Thread-safe CAN client for RobStride 00 supporting Private & MIT protocols."""

    def __init__(
        self,
        channel: Optional[str] = None,
        bustype: Optional[str] = None,
        bitrate: int = 1000000,
        host_id: int = 0xFD,
        safe_limits: Optional[SafeLimits] = None,
    ) -> None:
        def_bustype, def_channel = detect_can_defaults()
        self.bustype = bustype or def_bustype
        self.channel = channel or def_channel
        self.bitrate = int(bitrate)
        self.host_id = host_id & 0xFF
        self.safe_limits = safe_limits or SafeLimits()

        self.bus: Optional[can.BusABC] = None
        self.motor_id: int = 127
        self.protocol: str = "Private"  # "Private" or "MIT"
        self.model: str = "RS00"
        self.model_spec: MotorModelSpec = MOTOR_MODEL_SPECS["RS00"]
        self.telemetry = MotorTelemetry(motor_id=self.motor_id, protocol=self.protocol)
        self.params: Dict[int, Any] = {}

        self._lock = threading.RLock()
        self._rx_thread: Optional[threading.Thread] = None
        self._running = False

        # Synchronous reply waiters: list of (predicate, event, holder_dict)
        self._waiters: List[Tuple[Callable[[can.Message], bool], threading.Event, Dict[str, Any]]] = []
        self._frame_listeners: List[Callable[[str, can.Message], None]] = []
        self._watchdog_callback: Optional[Callable[[str], None]] = None
        self._last_vbus_trip_ts: float = 0.0

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    @property
    def is_connected(self) -> bool:
        return self.bus is not None and self._running

    def add_frame_listener(self, cb: Callable[[str, can.Message], None]) -> None:
        with self._lock:
            self._frame_listeners.append(cb)

    def set_watchdog_callback(self, cb: Callable[[str], None]) -> None:
        self._watchdog_callback = cb

    def connect(self) -> None:
        if self.is_connected:
            return
        if self.bustype == "damiao":
            self.bus = DamiaoSerialBus(channel=str(self.channel), bitrate=self.bitrate)  # type: ignore
        elif self.bustype == "robstride_at":
            self.bus = RobStrideATSerialBus(channel=str(self.channel), baudrate=AT_SERIAL_BAUDRATE)  # type: ignore
        else:
            ch: Any = self.channel
            if self.bustype == "gs_usb" and isinstance(ch, str) and ch.isdigit():
                ch = int(ch)
            kwargs: Dict[str, Any] = {"channel": ch}
            if self.bustype != "socketcan":
                kwargs["bitrate"] = self.bitrate
            # python-can 3.x uses bustype=; 4.x prefers interface=
            try:
                self.bus = can.interface.Bus(interface=self.bustype, **kwargs)
            except TypeError:
                self.bus = can.interface.Bus(bustype=self.bustype, **kwargs)
        self._running = True
        self._rx_thread = threading.Thread(target=self._rx_loop, name="RS00-CAN-RX", daemon=True)
        self._rx_thread.start()

    def disconnect(self, safe_disable: bool = True) -> None:
        if safe_disable and self.is_connected:
            try:
                self.emergency_stop()
                time.sleep(0.03)
            except Exception:
                pass
        self._running = False
        if self._rx_thread and self._rx_thread.is_alive():
            self._rx_thread.join(timeout=0.5)
        self._rx_thread = None
        if self.bus is not None:
            try:
                self.bus.shutdown()
            except Exception:
                pass
            self.bus = None

    def _send(self, msg: can.Message) -> None:
        if self.bus is None:
            raise RuntimeError("CAN 总线未连接")
        self.bus.send(msg)
        for cb in list(self._frame_listeners):
            try:
                cb("TX", msg)
            except Exception:
                pass

    def _send_and_wait(
        self,
        msg: can.Message,
        predicate: Callable[[can.Message], bool],
        timeout: float = 0.15,
    ) -> Optional[can.Message]:
        evt = threading.Event()
        holder: Dict[str, Any] = {}
        entry = (predicate, evt, holder)
        with self._lock:
            self._waiters.append(entry)
        try:
            self._send(msg)
            if evt.wait(timeout):
                return holder.get("msg")
            return None
        finally:
            with self._lock:
                if entry in self._waiters:
                    self._waiters.remove(entry)

    # ------------------------------------------------------------------
    # Background RX Loop
    # ------------------------------------------------------------------

    def _rx_loop(self) -> None:
        while self._running and self.bus is not None:
            try:
                msg = self.bus.recv(timeout=0.05)
            except Exception:
                time.sleep(0.05)
                continue
            if msg is None:
                continue

            for cb in list(self._frame_listeners):
                try:
                    cb("RX", msg)
                except Exception:
                    pass

            self._process_rx_message(msg)

            with self._lock:
                for pred, evt, holder in list(self._waiters):
                    try:
                        if pred(msg):
                            holder["msg"] = msg
                            evt.set()
                    except Exception:
                        pass

    def _process_rx_message(self, msg: can.Message) -> None:
        now = time.time()
        with self._lock:
            if msg.is_extended_id:
                comm_type = (msg.arbitration_id >> 24) & 0x1F
                src_id = (msg.arbitration_id >> 8) & 0xFF

                if comm_type == CommType.FEEDBACK:
                    fb = decode_private_feedback(msg, spec=self.model_spec)
                    if fb and (fb["motor_id"] == self.motor_id or self.telemetry.rx_count == 0):
                        self.telemetry.timestamp = now
                        self.telemetry.protocol = "Private"
                        self.telemetry.motor_id = fb["motor_id"]
                        self.telemetry.position_rad = fb["position_rad"]
                        self.telemetry.velocity_rad_s = fb["velocity_rad_s"]
                        self.telemetry.torque_nm = fb["torque_nm"]
                        self.telemetry.temp_c = fb["temp_c"]
                        self.telemetry.fault_bits = fb["fault_bits"]
                        self.telemetry.mode_state = fb["mode_state"]
                        self.telemetry.rx_count += 1

                elif comm_type == CommType.READ_PARAM and len(msg.data) >= 8:
                    if src_id == self.motor_id:
                        idx = struct.unpack("<H", bytes(msg.data[:2]))[0]
                        val = decode_param_value(idx, bytes(msg.data[4:8]))
                        self.params[idx] = val
                        self.telemetry.timestamp = now
                        self.telemetry.rx_count += 1
                        if idx == 0x7005:
                            self.telemetry.run_mode = int(val)
                        elif idx == 0x7019:
                            self.telemetry.mech_pos_rad = float(val)
                            self.telemetry.position_rad = float(val)
                        elif idx == 0x701A:
                            self.telemetry.iqf_a = float(val)
                        elif idx == 0x701B:
                            self.telemetry.mech_vel_rad_s = float(val)
                            self.telemetry.velocity_rad_s = float(val)
                        elif idx == 0x701C:
                            self.telemetry.vbus_v = float(val)
                            self._check_vbus_watchdog(float(val))

                elif comm_type == CommType.GET_ID and len(msg.data) >= 8:
                    if src_id == self.motor_id:
                        self.telemetry.mcu_uid = bytes(msg.data[:8]).hex().upper()
                        self.telemetry.rx_count += 1

                elif comm_type == CommType.FAULT_FEEDBACK and len(msg.data) >= 4:
                    if src_id == self.motor_id:
                        self.telemetry.fault_32 = struct.unpack("<I", bytes(msg.data[:4]))[0]
                        self.telemetry.rx_count += 1

            else:
                # 11-bit standard CAN frame (MIT feedback or CANopen heartbeat)
                if self.protocol == "MIT" and len(msg.data) >= 6:
                    fb = decode_mit_feedback(msg, spec=self.model_spec)
                    if fb and (fb["motor_id"] == self.motor_id or msg.arbitration_id in (self.host_id, self.motor_id, 0x00)):
                        self.telemetry.timestamp = now
                        self.telemetry.protocol = "MIT"
                        self.telemetry.motor_id = fb["motor_id"]
                        self.telemetry.position_rad = fb["position_rad"]
                        self.telemetry.velocity_rad_s = fb["velocity_rad_s"]
                        self.telemetry.torque_nm = fb["torque_nm"]
                        self.telemetry.temp_c = fb["temp_c"]
                        self.telemetry.rx_count += 1

    def _check_vbus_watchdog(self, vbus: float) -> None:
        if not self.safe_limits.enabled_24v_guard:
            return
        now = time.time()
        if now - self._last_vbus_trip_ts < 1.0:
            return
        if vbus < self.safe_limits.vbus_trip_low:
            self._last_vbus_trip_ts = now
            threading.Thread(target=self.emergency_stop, daemon=True).start()
            if self._watchdog_callback:
                self._watchdog_callback(
                    f"24V 欠压保护触发！VBUS={vbus:.2f}V < {self.safe_limits.vbus_trip_low:.1f}V，已自动急停失能"
                )
        elif vbus > self.safe_limits.vbus_trip_high:
            self._last_vbus_trip_ts = now
            threading.Thread(target=self.emergency_stop, daemon=True).start()
            if self._watchdog_callback:
                self._watchdog_callback(
                    f"24V 过压/回生保护触发！VBUS={vbus:.2f}V > {self.safe_limits.vbus_trip_high:.1f}V，已自动急停失能"
                )

    # ------------------------------------------------------------------
    # Safe Auto-Scan (Zero-Motion Protocol & ID Detection)
    # ------------------------------------------------------------------

    def scan_bus(
        self,
        ids: Optional[List[int]] = None,
        progress_cb: Optional[Callable[[str], None]] = None,
    ) -> List[DiscoveredMotor]:
        """
        Safely discover motors on the CAN bus WITHOUT energizing any motor.
        Checks:
          1. Passive sniff (0.35s) for active reporting / CANopen heartbeats
          2. Private Protocol Type 0 (GET_ID)
          3. MIT Protocol safe probe (11-bit Disable frame 0xFF..FD -> read-only state reply)
          4. CANopen SDO read of 0x1000:00
        """
        if not self.is_connected:
            raise RuntimeError("请先连接 CAN 接口")

        found: Dict[Tuple[str, int], DiscoveredMotor] = {}
        scan_ids = ids if ids is not None else ([127] + list(range(1, 33)))

        def log(text: str) -> None:
            if progress_cb:
                progress_cb(text)

        # 1. Passive listen first
        log("步骤 1/4: 被动监听总线 0.35s...")
        passive_msgs: List[can.Message] = []

        def _cap(direction: str, m: can.Message) -> None:
            if direction == "RX":
                passive_msgs.append(m)

        with self._lock:
            self._frame_listeners.append(_cap)
        time.sleep(0.35)
        with self._lock:
            if _cap in self._frame_listeners:
                self._frame_listeners.remove(_cap)

        for m in passive_msgs:
            if m.is_extended_id:
                ct = (m.arbitration_id >> 24) & 0x1F
                mid = (m.arbitration_id >> 8) & 0xFF
                if ct in (CommType.FEEDBACK, CommType.GET_ID, CommType.FAULT_FEEDBACK) and 1 <= mid <= 127:
                    found[("Private", mid)] = DiscoveredMotor(
                        protocol="Private", motor_id=mid, detail=f"被动监听到私有协议帧 (Type {ct})"
                    )
            else:
                if 0x701 <= m.arbitration_id <= 0x77F:
                    mid = m.arbitration_id - 0x700
                    found[("CANopen", mid)] = DiscoveredMotor(
                        protocol="CANopen", motor_id=mid, detail=f"被动监听到 CANopen 心跳 0x{m.arbitration_id:03X}"
                    )

        # 2. Private Protocol Type 0 (GET_ID)
        log(f"步骤 2/4: 扫描 RobStride 私有协议 (扩展帧 Type 0, IDs: 127, 1..32)...")
        for mid in scan_ids:
            req = can.Message(
                arbitration_id=build_private_id(CommType.GET_ID, self.host_id, mid),
                data=bytes(8),
                is_extended_id=True,
            )
            resp = self._send_and_wait(
                req,
                lambda m, target=mid: (
                    m.is_extended_id
                    and ((m.arbitration_id >> 24) & 0x1F) == CommType.GET_ID
                    and ((m.arbitration_id >> 8) & 0xFF) == target
                ),
                timeout=0.025,
            )
            if resp is not None:
                uid = bytes(resp.data[:8]).hex().upper()
                item = DiscoveredMotor(
                    protocol="Private",
                    motor_id=mid,
                    detail=f"MCU UID: {uid}",
                    mcu_uid=uid,
                )
                # Read VBUS & run_mode immediately (read-only)
                old_id = self.motor_id
                self.motor_id = mid
                vbus = self.read_param(0x701C, timeout=0.08)
                rmode = self.read_param(0x7005, timeout=0.08)
                self.motor_id = old_id
                item.vbus_v = float(vbus) if vbus is not None else None
                item.run_mode = int(rmode) if rmode is not None else None
                found[("Private", mid)] = item
                log(f"  -> 发现私有协议电机 ID={mid} (UID={uid}, VBUS={item.vbus_v}V, run_mode={item.run_mode})")

        # If not found in common IDs, scan 33..126 quickly for Private Protocol
        if not any(k[0] == "Private" for k in found) and ids is None:
            log("步骤 2b/4: 扩展扫描私有协议 ID 33..126...")
            for mid in range(33, 127):
                req = can.Message(
                    arbitration_id=build_private_id(CommType.GET_ID, self.host_id, mid),
                    data=bytes(8),
                    is_extended_id=True,
                )
                resp = self._send_and_wait(
                    req,
                    lambda m, target=mid: (
                        m.is_extended_id
                        and ((m.arbitration_id >> 24) & 0x1F) == CommType.GET_ID
                        and ((m.arbitration_id >> 8) & 0xFF) == target
                    ),
                    timeout=0.012,
                )
                if resp is not None:
                    uid = bytes(resp.data[:8]).hex().upper()
                    found[("Private", mid)] = DiscoveredMotor(
                        protocol="Private", motor_id=mid, detail=f"MCU UID: {uid}", mcu_uid=uid
                    )
                    log(f"  -> 发现私有协议电机 ID={mid} (UID={uid})")

        # 3. MIT Protocol safe probe (send Disable 0xFF..FD -> never energizes motor)
        if not found:
            log("步骤 3/4: 探测 MIT 协议 (标准 11-bit 安全失能探针 0xFF..FD, ID 127 & 1..126)...")
            mit_ids = [127] + list(range(1, 33))
            for mid in mit_ids:
                req = can.Message(
                    arbitration_id=mid,
                    data=bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD]),
                    is_extended_id=False,
                )
                resp = self._send_and_wait(
                    req,
                    lambda m, target=mid: (
                        (not m.is_extended_id)
                        and len(m.data) >= 6
                        and ((m.data[0] & 0xFF) == target or m.arbitration_id in (self.host_id, target, 0x00))
                    ),
                    timeout=0.025,
                )
                if resp is not None:
                    fb = decode_mit_feedback(resp, spec=self.model_spec)
                    det_id = fb["motor_id"] if fb else mid
                    found[("MIT", det_id)] = DiscoveredMotor(
                        protocol="MIT",
                        motor_id=det_id,
                        detail=f"响应 ID=0x{resp.arbitration_id:03X}, pos={fb['position_rad']:.3f} rad" if fb else "MIT 响应",
                    )
                    log(f"  -> 发现 MIT 协议电机 ID={det_id}")
            if not found and ids is None:
                for mid in range(33, 127):
                    req = can.Message(
                        arbitration_id=mid,
                        data=bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD]),
                        is_extended_id=False,
                    )
                    resp = self._send_and_wait(
                        req,
                        lambda m, target=mid: (
                            (not m.is_extended_id)
                            and len(m.data) >= 6
                            and ((m.data[0] & 0xFF) == target or m.arbitration_id in (self.host_id, target, 0x00))
                        ),
                        timeout=0.012,
                    )
                    if resp is not None:
                        fb = decode_mit_feedback(resp, spec=self.model_spec)
                        det_id = fb["motor_id"] if fb else mid
                        found[("MIT", det_id)] = DiscoveredMotor(
                            protocol="MIT",
                            motor_id=det_id,
                            detail=f"响应 ID=0x{resp.arbitration_id:03X}",
                        )
                        log(f"  -> 发现 MIT 协议电机 ID={det_id}")

        # 4. CANopen SDO Read 0x1000:00 (read-only)
        if not found:
            log("步骤 4/4: 探测 CANopen 协议 (SDO 读 0x1000:00)...")
            for mid in [127] + list(range(1, 17)):
                req = can.Message(
                    arbitration_id=0x600 + mid,
                    data=bytes([0x40, 0x00, 0x10, 0x00, 0, 0, 0, 0]),
                    is_extended_id=False,
                )
                resp = self._send_and_wait(
                    req,
                    lambda m, target=mid: (not m.is_extended_id) and m.arbitration_id == (0x580 + target),
                    timeout=0.03,
                )
                if resp is not None:
                    found[("CANopen", mid)] = DiscoveredMotor(
                        protocol="CANopen",
                        motor_id=mid,
                        detail=f"SDO 响应: {bytes(resp.data).hex(' ').upper()}",
                    )
                    log(f"  -> 发现 CANopen 电机 ID={mid}")

        results = list(found.values())
        if results:
            first = results[0]
            self.select_motor(first.motor_id, first.protocol)
        else:
            log("未发现响应电机。请检查: 1) 24V 电源是否已打开  2) CAN_H/CAN_L 接线是否反接  3) 终端电阻 120R")
        return results

    def select_motor(self, motor_id: int, protocol: str = "Private") -> None:
        with self._lock:
            self.motor_id = int(motor_id)
            self.protocol = protocol
            self.telemetry.motor_id = self.motor_id
            self.telemetry.protocol = protocol

    def set_motor_model(self, model: str) -> MotorModelSpec:
        key = model.upper().strip()
        spec = MOTOR_MODEL_SPECS.get(key, MOTOR_MODEL_SPECS["RS00"])
        with self._lock:
            self.model = spec.name
            self.model_spec = spec
        return spec

    def set_power_profile(self, profile: str) -> None:
        """Switch between '24V' (safe current/speed/VBUS guard) and '48V' (standard wide range)."""
        with self._lock:
            if profile.upper().startswith("24"):
                self.safe_limits.enabled_24v_guard = True
                self.safe_limits.max_current_a = SAFE_24V_DEFAULT_CURRENT_A
                self.safe_limits.max_torque_nm = SAFE_24V_DEFAULT_TORQUE_NM
                self.safe_limits.max_vel_rad_s = SAFE_24V_MAX_VEL_RAD_S
                self.safe_limits.vbus_trip_low = SAFE_24V_VBUS_TRIP_LOW
                self.safe_limits.vbus_trip_high = SAFE_24V_VBUS_TRIP_HIGH
            else:
                self.safe_limits.enabled_24v_guard = False
                self.safe_limits.vbus_trip_low = 18.0
                self.safe_limits.vbus_trip_high = 62.0

    # ------------------------------------------------------------------
    # Private Protocol Commands
    # ------------------------------------------------------------------

    def get_device_id(self, timeout: float = 0.15) -> Optional[str]:
        msg = can.Message(
            arbitration_id=build_private_id(CommType.GET_ID, self.host_id, self.motor_id),
            data=bytes(8),
            is_extended_id=True,
        )
        resp = self._send_and_wait(
            msg,
            lambda m: (
                m.is_extended_id
                and ((m.arbitration_id >> 24) & 0x1F) == CommType.GET_ID
                and ((m.arbitration_id >> 8) & 0xFF) == self.motor_id
            ),
            timeout=timeout,
        )
        if resp and len(resp.data) >= 8:
            uid = bytes(resp.data[:8]).hex().upper()
            with self._lock:
                self.telemetry.mcu_uid = uid
            return uid
        return None

    def read_param(self, index: int, timeout: float = 0.15) -> Optional[Any]:
        msg = can.Message(
            arbitration_id=build_private_id(CommType.READ_PARAM, self.host_id, self.motor_id),
            data=struct.pack("<H6x", index & 0xFFFF),
            is_extended_id=True,
        )
        resp = self._send_and_wait(
            msg,
            lambda m: (
                m.is_extended_id
                and ((m.arbitration_id >> 24) & 0x1F) == CommType.READ_PARAM
                and ((m.arbitration_id >> 8) & 0xFF) == self.motor_id
                and len(m.data) >= 8
                and struct.unpack("<H", bytes(m.data[:2]))[0] == (index & 0xFFFF)
            ),
            timeout=timeout,
        )
        if resp is None:
            return None
        val = decode_param_value(index, bytes(resp.data[4:8]))
        with self._lock:
            self.params[index] = val
        return val

    def write_param(self, index: int, value: Any, timeout: float = 0.15) -> bool:
        # Enforce 24V safety caps on sensitive parameters
        if self.safe_limits.enabled_24v_guard:
            if index == 0x7018:  # limit_cur
                value = clamp(float(value), 0.1, self.safe_limits.max_current_a)
            elif index == 0x7006:  # iq_ref
                value = clamp(float(value), -self.safe_limits.max_current_a, self.safe_limits.max_current_a)
            elif index == 0x700B:  # limit_torque
                value = clamp(float(value), 0.1, self.safe_limits.max_torque_nm)
            elif index in (0x7017, 0x7024):  # limit_spd, vel_max
                value = clamp(float(value), 0.1, self.safe_limits.max_vel_rad_s)
            elif index == 0x700A:  # spd_ref
                value = clamp(float(value), -self.safe_limits.max_vel_rad_s, self.safe_limits.max_vel_rad_s)

        msg = can.Message(
            arbitration_id=build_private_id(CommType.WRITE_PARAM, self.host_id, self.motor_id),
            data=encode_param_payload(index, value),
            is_extended_id=True,
        )
        resp = self._send_and_wait(
            msg,
            lambda m: (
                m.is_extended_id
                and ((m.arbitration_id >> 24) & 0x1F) == CommType.FEEDBACK
                and ((m.arbitration_id >> 8) & 0xFF) == self.motor_id
            ),
            timeout=timeout,
        )
        with self._lock:
            self.params[index] = value
        return resp is not None

    def apply_24v_safe_limits(self) -> Dict[str, bool]:
        """Push conservative 24V/6.25A limits to motor registers (Private Protocol)."""
        if self.protocol != "Private":
            return {}
        results = {}
        results["limit_cur"] = self.write_param(0x7018, self.safe_limits.max_current_a)
        results["limit_torque"] = self.write_param(0x700B, self.safe_limits.max_torque_nm)
        results["limit_spd"] = self.write_param(0x7017, self.safe_limits.max_vel_rad_s)
        results["vel_max"] = self.write_param(0x7024, self.safe_limits.max_vel_rad_s)
        results["acc_rad"] = self.write_param(0x7022, 10.0)
        results["acc_set"] = self.write_param(0x7025, 10.0)
        return results

    def set_run_mode(self, mode: int, disable_first: bool = True) -> bool:
        if self.protocol != "Private":
            raise RuntimeError("仅私有协议支持切换 run_mode (0x7005)")
        if disable_first:
            self.disable(clear_fault=False)
            time.sleep(0.03)
        ok = self.write_param(0x7005, int(mode))
        if ok:
            with self._lock:
                self.telemetry.run_mode = int(mode)
        if self.safe_limits.enabled_24v_guard:
            self.apply_24v_safe_limits()
        return ok

    def enable(self, timeout: float = 0.15) -> bool:
        if self.protocol == "MIT":
            msg = can.Message(
                arbitration_id=self.motor_id & 0x7FF,
                data=bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC]),
                is_extended_id=False,
            )
            self._send(msg)
            return True

        if self.safe_limits.enabled_24v_guard:
            self.apply_24v_safe_limits()

        msg = can.Message(
            arbitration_id=build_private_id(CommType.ENABLE, self.host_id, self.motor_id),
            data=bytes(8),
            is_extended_id=True,
        )
        resp = self._send_and_wait(
            msg,
            lambda m: (
                m.is_extended_id
                and ((m.arbitration_id >> 24) & 0x1F) == CommType.FEEDBACK
                and ((m.arbitration_id >> 8) & 0xFF) == self.motor_id
            ),
            timeout=timeout,
        )
        return resp is not None

    def disable(self, clear_fault: bool = False, timeout: float = 0.15) -> bool:
        if self.protocol == "MIT":
            msg = can.Message(
                arbitration_id=self.motor_id & 0x7FF,
                data=bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD]),
                is_extended_id=False,
            )
            self._send(msg)
            return True

        data = bytes([1 if clear_fault else 0, 0, 0, 0, 0, 0, 0, 0])
        msg = can.Message(
            arbitration_id=build_private_id(CommType.DISABLE, self.host_id, self.motor_id),
            data=data,
            is_extended_id=True,
        )
        resp = self._send_and_wait(
            msg,
            lambda m: (
                m.is_extended_id
                and ((m.arbitration_id >> 24) & 0x1F) == CommType.FEEDBACK
                and ((m.arbitration_id >> 8) & 0xFF) == self.motor_id
            ),
            timeout=timeout,
        )
        return resp is not None

    def emergency_stop(self) -> None:
        """Send disable frames immediately in current protocol (and safe fallback)."""
        if not self.is_connected:
            return
        try:
            if self.protocol == "Private":
                msg = can.Message(
                    arbitration_id=build_private_id(CommType.DISABLE, self.host_id, self.motor_id),
                    data=bytes(8),
                    is_extended_id=True,
                )
                self._send(msg)
            elif self.protocol == "MIT":
                msg = can.Message(
                    arbitration_id=self.motor_id & 0x7FF,
                    data=bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD]),
                    is_extended_id=False,
                )
                self._send(msg)
        except Exception:
            pass

    def set_zero(self, timeout: float = 0.15) -> bool:
        if self.protocol == "MIT":
            msg = can.Message(
                arbitration_id=self.motor_id & 0x7FF,
                data=bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE]),
                is_extended_id=False,
            )
            self._send(msg)
            return True

        msg = can.Message(
            arbitration_id=build_private_id(CommType.SET_ZERO, self.host_id, self.motor_id),
            data=bytes([1, 0, 0, 0, 0, 0, 0, 0]),
            is_extended_id=True,
        )
        resp = self._send_and_wait(
            msg,
            lambda m: (
                m.is_extended_id
                and ((m.arbitration_id >> 24) & 0x1F) == CommType.FEEDBACK
                and ((m.arbitration_id >> 8) & 0xFF) == self.motor_id
            ),
            timeout=timeout,
        )
        return resp is not None

    def send_motion_control(
        self,
        pos_rad: float,
        vel_rad_s: float,
        kp: float,
        kd: float,
        torque_nm: float,
    ) -> None:
        if self.safe_limits.enabled_24v_guard:
            vel_rad_s = clamp(vel_rad_s, -self.safe_limits.max_vel_rad_s, self.safe_limits.max_vel_rad_s)
            torque_nm = clamp(torque_nm, -self.safe_limits.max_torque_nm, self.safe_limits.max_torque_nm)
            kp = clamp(kp, 0.0, 120.0)
            kd = clamp(kd, 0.0, 4.0)

        if self.protocol == "MIT":
            msg = encode_mit_command(self.motor_id, pos_rad, vel_rad_s, kp, kd, torque_nm, spec=self.model_spec)
        else:
            msg = encode_private_motion(self.motor_id, pos_rad, vel_rad_s, kp, kd, torque_nm, spec=self.model_spec)
        self._send(msg)

    def poll_telemetry(self) -> MotorTelemetry:
        """Poll key telemetry registers in Private Protocol."""
        if self.protocol == "Private":
            for idx in (0x701C, 0x7019, 0x701B, 0x701A, 0x7005):
                self.read_param(idx, timeout=0.06)
        with self._lock:
            return MotorTelemetry(**self.telemetry.__dict__)

    def read_all_params(self) -> Dict[int, Any]:
        if self.protocol != "Private":
            return {}
        out: Dict[int, Any] = {}
        for idx in PARAM_TABLE:
            val = self.read_param(idx, timeout=0.08)
            if val is not None:
                out[idx] = val
        return out

    # ------------------------------------------------------------------
    # Automated 24V / 6.25A Health & Gentle Motion Self-Test
    # ------------------------------------------------------------------

    def run_24v_health_check(
        self,
        include_gentle_motion: bool = False,
        log_cb: Optional[Callable[[str], None]] = None,
    ) -> Tuple[bool, List[str]]:
        """
        Verify RobStride 00 health on a 24V / 6.25A power supply.
        If include_gentle_motion=False: strictly read-only (zero motion).
        If include_gentle_motion=True: enables motor with low 24V limits and jogs +/-0.5 rad (~28.6 deg)
        while recording VBUS sag, regen peak, and current draw.
        """
        lines: List[str] = []

        def report(s: str) -> None:
            lines.append(s)
            if log_cb:
                log_cb(s)

        report(f"=== RobStride 00 (ID={self.motor_id}, 协议={self.protocol}) 24V/6.25A 体检开始 ===")
        if self.protocol != "Private":
            report("[提示] 当前不是私有协议，无法读取 VBUS (0x701C) 寄存器。")
            report("  如需完整体检，请确认电机通信协议，或在 MIT 模式下直接发安全失能/使能观察反馈帧。")
            return False, lines

        # 1. Device ID check
        uid = self.get_device_id(timeout=0.15)
        if not uid:
            report("[FAIL] 无法读取设备 UID (Type 0)，通信未建立！")
            return False, lines
        report(f"[PASS] CAN 通信正常，MCU UID = {uid}")

        # 2. Static VBUS & Telemetry check
        vbus = self.read_param(0x701C)
        rmode = self.read_param(0x7005)
        mpos = self.read_param(0x7019)
        mvel = self.read_param(0x701B)
        iqf = self.read_param(0x701A)

        if vbus is None:
            report("[FAIL] 读取母线电压 VBUS (0x701C) 超时！")
            return False, lines

        report(
            f"[INFO] 静态遥测: VBUS={vbus:.2f} V | run_mode={RUN_MODE_NAMES.get(int(rmode) if rmode is not None else -1, str(rmode))} "
            f"| mechPos={mpos if mpos is not None else 'N/A'} rad | iqf={iqf if iqf is not None else 'N/A'} A"
        )

        if vbus < 20.0:
            report(f"[FAIL] 母线电压过低 ({vbus:.2f} V < 20.0 V)，可能已触发欠压保护或电源未开！")
            return False, lines
        elif vbus < SAFE_24V_VBUS_WARN_LOW:
            report(f"[WARN] 母线电压偏低 ({vbus:.2f} V)，建议将 24V 电源微调至 24.5~25.5 V。")
        elif vbus > 28.0:
            report(f"[INFO] 当前供电电压 {vbus:.2f} V（高于标称 24V，在 RS00 24~60V 允许范围内）。")
        else:
            report(f"[PASS] 24V 静态供电正常 ({vbus:.2f} V)，无欠压风险。")

        # Query fault bits via safe disable(clear=False)
        self.disable(clear_fault=False)
        time.sleep(0.05)
        fb_faults = self.telemetry.fault_list
        if fb_faults:
            report(f"[WARN] 检测到历史/当前故障位: {', '.join(fb_faults)} (尝试清错中...)")
            self.disable(clear_fault=True)
            time.sleep(0.08)
            if self.telemetry.fault_bits != 0:
                report(f"[FAIL] 清错后仍有故障: {', '.join(self.telemetry.fault_list)}")
                return False, lines
            report("[PASS] 故障位已清除。")
        else:
            report(f"[PASS] 无故障位，当前温度 {self.telemetry.temp_c:.1f} °C。")

        if not include_gentle_motion:
            report("=== 静态体检完成：24V 供电与 CAN 通信均正常！ ===")
            return True, lines

        # 3. Gentle Motion Test (+/- 0.5 rad at 2.0 rad/s, limit_cur=2.0A)
        report("--- 开始 24V 低速微动测试 (±0.5 rad ≈ ±28.6°, 限速 2.0 rad/s, 限流 2.0 A) ---")
        vbus_min = vbus
        vbus_max = vbus
        max_iq = 0.0
        ok = True
        try:
            self.set_run_mode(RunMode.POSITION_PP, disable_first=True)
            self.write_param(0x7018, min(2.0, self.safe_limits.max_current_a))  # limit_cur
            self.write_param(0x7017, 2.0)  # limit_spd
            self.write_param(0x7024, 2.0)  # vel_max
            self.write_param(0x7025, 5.0)  # acc_set

            start_pos = self.read_param(0x7019)
            if start_pos is None:
                start_pos = self.telemetry.position_rad
            report(f"[INFO] 起始机械角 = {start_pos:.3f} rad ({math.degrees(start_pos):.1f}°)")

            if not self.enable():
                report("[FAIL] 电机使能失败！")
                return False, lines
            time.sleep(0.1)

            targets = [start_pos + 0.5, start_pos - 0.5, start_pos]
            for idx_t, tgt in enumerate(targets, 1):
                report(f"[INFO] 微动阶段 {idx_t}/3 -> 目标 {tgt:.3f} rad")
                self.write_param(0x7016, tgt)
                t0 = time.time()
                while time.time() - t0 < 1.2:
                    v = self.read_param(0x701C, timeout=0.05)
                    iq = self.read_param(0x701A, timeout=0.05)
                    p = self.read_param(0x7019, timeout=0.05)
                    if v is not None:
                        vbus_min = min(vbus_min, float(v))
                        vbus_max = max(vbus_max, float(v))
                    if iq is not None:
                        max_iq = max(max_iq, abs(float(iq)))
                    if self.telemetry.fault_bits != 0:
                        report(f"[FAIL] 运动中触发故障: {', '.join(self.telemetry.fault_list)}")
                        ok = False
                        break
                    if p is not None and abs(float(p) - tgt) < 0.03:
                        time.sleep(0.15)
                        break
                    time.sleep(0.03)
                if not ok:
                    break

            end_pos = self.read_param(0x7019)
            if end_pos is not None:
                err = abs(float(end_pos) - start_pos)
                report(f"[INFO] 回位位置 = {end_pos:.3f} rad，回位误差 = {err:.4f} rad ({math.degrees(err):.2f}°)")
        finally:
            self.disable(clear_fault=False)
            report("[INFO] 测试结束，已自动失能电机。")

        vbus_drop = vbus - vbus_min
        vbus_rise = vbus_max - vbus
        report(
            f"[统计] 运动过程 VBUS 范围: {vbus_min:.2f} V ~ {vbus_max:.2f} V "
            f"(最大压降 {vbus_drop:.2f} V，最大反灌抬升 {vbus_rise:.2f} V) | 峰值 |Iq| = {max_iq:.2f} A"
        )
        if ok and vbus_min >= SAFE_24V_VBUS_WARN_LOW and vbus_max <= SAFE_24V_VBUS_WARN_HIGH:
            report("=== [PASS] 24V/6.25A 供电带载微动测试完全通过，电源压降与反灌均在安全区间！ ===")
        elif ok:
            report("=== [WARN] 电机运动正常，但母线电压波动偏大，建议适当降低加速度或限流值。 ===")
        return ok, lines
