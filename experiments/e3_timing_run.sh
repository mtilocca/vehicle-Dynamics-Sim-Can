#!/usr/bin/env bash
# experiments/e3_timing_run.sh
# E3 evidence run on the board (needs the E2/E3 firmware: CONFIG_HDV_PLANT_TIMING=y).
# Two phases, each DUR seconds:
#   idle  - no web traffic (MQTT retries still run in the background)
#   http  - continuous requests to /api/state and /api/system (about 10 Hz)
# After each phase it reads the board's `timing` and `timing hist` output over the
# UART shell and stores them in experiments/out/e3/<timestamp>/.
#
# Usage:  bash experiments/e3_timing_run.sh
# Env:    TTY=/dev/ttyACM1  DUR=600  HDV_HOST=192.168.1.80
set -euo pipefail

TTY="${TTY:-/dev/ttyACM1}"
DUR="${DUR:-600}"
HOST="${HDV_HOST:-192.168.1.80}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$ROOT/experiments/out/e3/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$OUT"

stty -F "$TTY" 115200 raw -echo
send() { printf '%s\r\n' "$1" > "$TTY"; }

clean() {  # strip NULs and ANSI escapes from a raw UART capture
    tr -d '\000' < "$1" | sed 's/\x1b\[[0-9;]*[A-Za-z]//g' | tr -d '\r'
}

load_loop() {
    while true; do
        curl -s -m 2 -o /dev/null "http://$HOST/api/state" || true
        curl -s -m 2 -o /dev/null "http://$HOST/api/system" || true
        sleep 0.1
    done
}

phase() {
    local name="$1" load="$2"
    echo "[$(date +%T)] phase '$name' for ${DUR}s"
    cat "$TTY" > "$OUT/$name.raw" &
    local cat_pid=$!
    sleep 1
    send "timing reset"; sleep 1
    local load_pid=""
    if [ "$load" = "yes" ]; then load_loop & load_pid=$!; fi
    sleep "$DUR"
    if [ -n "$load_pid" ]; then kill "$load_pid" 2>/dev/null || true; wait "$load_pid" 2>/dev/null || true; fi
    send "timing"; sleep 2
    send "timing hist"; sleep 3
    kill "$cat_pid" 2>/dev/null || true; wait "$cat_pid" 2>/dev/null || true
    clean "$OUT/$name.raw" > "$OUT/$name.log"
    # keep only the last timing block for quick reading
    awk '/--- Plant timing/{buf=""} {buf=buf $0 "\n"} END{printf "%s", buf}' "$OUT/$name.log" > "$OUT/$name.txt"
    echo "[$(date +%T)] phase '$name' done -> $OUT/$name.txt"
}

if ! curl -s -m 5 -o /dev/null "http://$HOST/api/state"; then
    echo "warning: board did not answer HTTP before the run" >&2
fi

phase idle no
phase http yes
echo "done: $OUT"
