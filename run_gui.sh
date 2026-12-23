#!/usr/bin/env bash
set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export DISPLAY="${DISPLAY:-:1}"

# Priority 1: SocketCAN (PCAN-USB / gs_usb)
IFACE="${1:-}"
if [[ -z "${IFACE}" ]]; then
    for c in can0 can1; do
        if ip link show "$c" >/dev/null 2>&1; then
            IFACE="$c"
            break
        fi
    done
fi

if [[ -n "${IFACE}" ]] && ip link show "${IFACE}" >/dev/null 2>&1; then
    STATE="$(ip -brief link show "${IFACE}" | awk '{print $2}')"
    if [[ "${STATE}" != "UP" ]]; then
        echo "[INFO] 检测到 SocketCAN 接口 ${IFACE} (${STATE})，正在拉起至 1 Mbps..."
        sudo ip link set "${IFACE}" down 2>/dev/null || true
        sudo ip link set "${IFACE}" type can bitrate 1000000 restart-ms 100
        sudo ip link set "${IFACE}" up
    fi
    ip -details link show "${IFACE}" | grep -E "${IFACE}|bitrate|state" || true
elif ls /dev/ttyACM* >/dev/null 2>&1; then
    echo "[INFO] 检测到 USB CDC 串口 (达妙 USB-CAN): $(ls /dev/ttyACM* | tr '\n' ' ')，免 sudo 直接启动..."
elif ls /dev/ttyUSB* >/dev/null 2>&1; then
    echo "[INFO] 检测到 USB 串口: $(ls /dev/ttyUSB* | tr '\n' ' ')，免 sudo 直接启动..."
fi

exec python3 "$DIR/rs00_gui.py"
