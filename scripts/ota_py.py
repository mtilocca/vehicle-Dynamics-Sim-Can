#!/usr/bin/env python3
"""
scripts/ota_py.py — OTA firmware upload over plain HTTP (no TLS, no auth).

The board's web server is intended for a trusted LAN only. MCUboot still
verifies the image signature before booting it, so an unsigned or tampered
binary is rejected even if the upload succeeds.

Usage:
    python3 scripts/ota_py.py [path/to/zephyr.signed.bin]

Environment:
    HDV_HOST  — board address (default 192.168.1.80)
    HDV_PORT  — HTTP port     (default 80)
"""

import http.client
import os
import re
import sys
import time

HOST = os.environ.get("HDV_HOST", "192.168.1.80")
PORT = int(os.environ.get("HDV_PORT", "80"))
DEFAULT_BIN = os.path.expanduser("~/zephyr-3.7/build/zephyr/zephyr/zephyr.signed.bin")
CHUNK = 4096


def request(method, path, body=None, timeout=60):
    """Return (status, body_text) or raise OSError."""
    conn = http.client.HTTPConnection(HOST, PORT, timeout=timeout)
    try:
        conn.request(method, path, body=body,
                     headers={"Content-Type": "application/octet-stream"} if body else {})
        resp = conn.getresponse()
        return resp.status, resp.read().decode(errors="replace")
    finally:
        conn.close()


def chunks(data):
    """Yield the body in small pieces so progress can be printed."""
    total = len(data)
    sent, prev = 0, -1
    for off in range(0, total, CHUNK):
        piece = data[off:off + CHUNK]
        yield piece
        sent += len(piece)
        pct = sent * 100 // total
        if pct != prev:
            bar = "#" * (pct // 5) + "-" * (20 - pct // 5)
            print(f"\r  [{bar}] {pct:3d}%  {sent}/{total} B ", end="", flush=True)
            prev = pct
    print()


def alive(timeout=15):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            status, _ = request("GET", "/api/state", timeout=3)
            if status == 200:
                return True
        except OSError:
            time.sleep(1)
    return False


def upload(firmware):
    conn = http.client.HTTPConnection(HOST, PORT, timeout=120)
    try:
        conn.putrequest("POST", "/api/firmware")
        conn.putheader("Content-Type", "application/octet-stream")
        conn.putheader("Content-Length", str(len(firmware)))
        conn.endheaders()
        for piece in chunks(firmware):
            conn.send(piece)
        resp = conn.getresponse()
        return resp.status, resp.read().decode(errors="replace")
    finally:
        conn.close()


def main():
    bin_path = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_BIN
    if not os.path.exists(bin_path):
        sys.exit(f"[error] Binary not found: {bin_path}")
    with open(bin_path, "rb") as f:
        firmware = f.read()

    print("=====================================================")
    print("  HDV-Sim OTA Firmware Update (plain HTTP)")
    print("=====================================================")
    print(f"  Target : http://{HOST}:{PORT}")
    print(f"  Binary : {bin_path}")
    print(f"  Size   : {(len(firmware) + 1023) // 1024} KB ({len(firmware)} bytes)")
    print("=====================================================")

    print("\n[1/3] Checking board is reachable…")
    if not alive():
        sys.exit(f"[error] Board not responding at http://{HOST}:{PORT}\n"
                 "        Check cable, IP route, and that the board has booted.")
    print("      OK — board is up.")

    print("\n[2/3] Uploading firmware…")
    status, body = upload(firmware)
    if status == 200:
        m = re.search(r'"bytes":(\d+)', body)
        print(f"      Upload OK — {m.group(1) if m else '?'} bytes written to slot1.")
    elif status == 503:
        sys.exit("[error] Another upload already in progress (HTTP 503).")
    else:
        sys.exit(f"[error] Upload failed (HTTP {status}): {body}")

    print("\n[3/3] Triggering reboot…")
    try:
        request("POST", "/api/reboot", timeout=5)
    except OSError:
        pass  # the board resets, so the connection drops
    print("      Reboot command sent. MCUboot swaps slot1 -> slot0 on next boot.")

    print("\n  Waiting for board to come back online…")
    time.sleep(5)
    if alive(timeout=40):
        print("  Board is back up. OTA complete.")
        return
    print("  Board did not respond within 45 s.")
    print("  Check UART (ST-Link VCP, 115200 baud), or reflash with pyocd.")
    sys.exit(1)


if __name__ == "__main__":
    main()
