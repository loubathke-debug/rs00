#!/usr/bin/env python3
"""
RobStride 00 (RS00) 命令行快速 24V 零运动探测与体检脚本。

用法:
  python3 scan_24v.py                  # 只读扫描协议/ID 并读取 24V 母线电压、模式、故障
  python3 scan_24v.py --motion         # 在 24V/6.25A 限幅下做 ±28.6° 低速微动压降测试
  python3 scan_24v.py --channel can0   # 指定 SocketCAN 通道
"""

from __future__ import annotations

import argparse
import sys

from rs00_protocol import RUN_MODE_NAMES, RobStride00Client, SafeLimits, detect_can_defaults


def main() -> int:
    def_bustype, def_channel = detect_can_defaults()
    parser = argparse.ArgumentParser(description="RobStride 00 24V/6.25A 快速探测与体检工具")
    parser.add_argument("--bustype", default=def_bustype, help=f"CAN 后端: pcan / gs_usb (Win) 或 socketcan (Ubuntu) (默认 {def_bustype})")
    parser.add_argument("--channel", default=def_channel, help=f"接口名，如 PCAN_USBBUS1、0、can0 (默认 {def_channel})")
    parser.add_argument("--motion", action="store_true", help="包含 ±0.5rad 低速微动压降测试（会短暂使能电机）")
    args = parser.parse_args()

    client = RobStride00Client(channel=args.channel, bustype=args.bustype, safe_limits=SafeLimits())
    try:
        print(f"[1] 正在连接 {args.bustype} 接口: {args.channel} (1 Mbps) ...")
        client.connect()
        print("[2] 开始零运动总线扫描（自动识别 Private / MIT / CANopen 与电机 ID）...")
        motors = client.scan_bus(progress_cb=print)

        if not motors:
            print("\n未扫描到任何响应电机。请检查：")
            print("  1. 24V 电源是否已通电，电机指示灯是否亮起")
            print("  2. 隔离PCAN 接线：丝印 H(灰线)->CAN_H，L(白线)->CAN_L，且未反接")
            print("  3. 波特率是否为 1000000 (1 Mbps)")
            return 1

        print("\n=== 发现电机列表 ===")
        for m in motors:
            vstr = f"{m.vbus_v:.2f} V" if m.vbus_v is not None else "N/A"
            mstr = RUN_MODE_NAMES.get(m.run_mode, str(m.run_mode)) if m.run_mode is not None else "N/A"
            print(f"  - 协议: {m.protocol:7s} | ID: {m.motor_id:3d} | VBUS: {vstr:8s} | run_mode: {mstr} | {m.detail}")

        print("\n[3] 执行 24V 供电体检...")
        ok, _ = client.run_24v_health_check(include_gentle_motion=args.motion, log_cb=print)
        return 0 if ok else 2
    except KeyboardInterrupt:
        print("\n收到 Ctrl+C，立即发送急停失能！")
        client.emergency_stop()
        return 130
    finally:
        client.disconnect(safe_disable=True)


if __name__ == "__main__":
    sys.exit(main())
