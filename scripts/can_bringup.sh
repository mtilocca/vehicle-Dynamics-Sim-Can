#!/usr/bin/env bash
# scripts/can_bringup.sh — bring-up helper for the physical CAN rig (see docs/zephyr/CAN_RIG.md)
#
# This script runs NO privileged command. Anything that needs root (ip link set ...)
# is only PRINTED for you to run with sudo. Unprivileged steps (reading link state,
# candump, cansend) are run only when the interface is already up.
#
# Usage:
#   bash scripts/can_bringup.sh [-i can0] [-b 500000] [-t 5] [--send] [--seq N]
#
#   -i IFACE   SocketCAN interface (default can0)
#   -b BITRATE bit rate (default 500000)
#   -t SEC     candump listen time (default 5)
#   --send     also transmit one ACTUATOR_CMD_1 frame (steer 0, torque 0, brake 0, enable=1)
#   --seq N    16-bit anti-replay sequence number for bytes 6-7 (default: seconds since
#              epoch modulo 65536, so a repeated run is accepted by the firmware)
#
# The ID and signal layout of ACTUATOR_CMD_1 are read from config/can_map.csv.
# NOTE: bytes 6-7 (sequence number) are NOT described in can_map.csv; the firmware
# (zephyr/src/can/can_rx.cpp) drops a frame whose seq <= last accepted seq.
set -uo pipefail

IFACE=can0; BITRATE=500000; LISTEN=5; SEND=0; SEQ=""
while [ $# -gt 0 ]; do
  case "$1" in
    -i) IFACE="$2"; shift 2;;
    -b) BITRATE="$2"; shift 2;;
    -t) LISTEN="$2"; shift 2;;
    --send) SEND=1; shift;;
    --seq) SEQ="$2"; shift 2;;
    -h|--help) sed -n 2,22p "$0"; exit 0;;
    *) echo "unknown option $1" >&2; exit 2;;
  esac
done

REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
MAP="$REPO_ROOT/config/can_map.csv"

echo "== 1. tools =="
for t in ip candump cansend python3; do
  if command -v "$t" >/dev/null 2>&1; then echo "  ok      $t"; else echo "  MISSING $t"; fi
done
command -v candump >/dev/null 2>&1 || echo "  (can-utils missing: sudo apt install can-utils)"

echo
echo "== 2. frame to send (from $MAP) =="
FRAME=$(python3 - "$MAP" "${SEQ}" <<'PY'
import csv, sys, time
path, seq = sys.argv[1], sys.argv[2]
seq = int(seq) if seq != "" else int(time.time()) % 65536
rows = [r for r in csv.DictReader(open(path)) if r["frame_name"] == "ACTUATOR_CMD_1"]
if not rows:
    sys.exit("ACTUATOR_CMD_1 not found in " + path)
r0 = rows[0]
prio, pgn, sa, da = int(r0["priority"]), int(r0["pgn"], 0), int(r0["sa"], 0), int(r0["da"], 0)
pf = (pgn >> 8) & 0xFF
ps = da if pf < 240 else pgn & 0xFF          # PDU1: PS = destination address
can_id = (prio << 26) | (pf << 16) | (ps << 8) | sa
vals = {"system_enable": 1, "gear_position": 1, "mode": 0,
        "steer_cmd_deg": 0.0, "drive_torque_cmd_nm": 0.0, "brake_cmd_pct": 0.0}
word = 0
for r in rows:
    raw = round((vals[r["signal_name"]] - float(r["offset"])) / float(r["factor"]))
    n, s = int(r["bit_length"]), int(r["start_bit"])
    raw &= (1 << n) - 1                      # two's complement for signed
    word |= raw << s                         # little-endian (Intel) layout
word |= (seq & 0xFFFF) << 48                 # bytes 6-7: firmware anti-replay counter
data = word.to_bytes(8, "little")
print(f"{can_id:08X}#{data.hex().upper()}  seq={seq}", file=sys.stderr)
print(f"{can_id:08X}#{data.hex().upper()}")
PY
)
[ -n "$FRAME" ] || { echo "could not build frame"; exit 1; }
echo "  cansend $IFACE $FRAME"

echo
echo "== 3. interface state =="
if ! ip link show "$IFACE" >/dev/null 2>&1; then
  echo "  $IFACE does not exist. Candidates:"; ip -br link show type can 2>/dev/null | sed 's/^/    /'
  echo "  If the USB-CAN adapter is plugged in and no can* device appears, the driver is missing"
  echo "  (check: dmesg | tail; lsusb)."
  UP=0
else
  ip -details link show "$IFACE" | sed 's/^/  /'
  if ip -br link show "$IFACE" | grep -q "UP"; then UP=1; else UP=0; fi
fi

echo
echo "== 4. commands that need root (NOT executed by this script) =="
cat <<CMDS
  sudo ip link set $IFACE down
  sudo ip link set $IFACE type can bitrate $BITRATE restart-ms 100
  sudo ip link set $IFACE up
  # optional, for MCU bus-off recovery diagnosis:
  ip -details -statistics link show $IFACE
CMDS
echo "  (for a USB-serial slcan adapter instead:  sudo slcan_attach / slcand -o -s6 -S 3000000 /dev/ttyUSBx $IFACE )"

echo
if [ "$UP" = "1" ] && command -v candump >/dev/null 2>&1; then
  echo "== 5. candump $IFACE for ${LISTEN}s =="
  timeout "$LISTEN" candump -ta "$IFACE" || true
  echo "  (a running board with loopback OFF transmits the tx frames of zephyr/src/can/can_map_static.hpp, e.g. VEHICLE_STATE_1 = 18FF50F0)"
  if [ "$SEND" = "1" ] && command -v cansend >/dev/null 2>&1; then
    echo "== 6. sending one ACTUATOR_CMD_1 =="
    cansend "$IFACE" "$FRAME" && echo "  sent"
    echo "  verify on the board shell:  can stats   (rx counter must increase)"
  fi
else
  echo "== 5. skipped candump: $IFACE is not up (run the sudo commands above, then re-run) =="
fi
