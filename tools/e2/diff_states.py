#!/usr/bin/env python3
"""E2: compare a host (SIL) state log against a board (HIL) state log.

Both inputs are CSV files with a time column `t_s` and state columns (see
docs/zephyr/E2_REPLAY.md, "State log format"). The host log is linearly
interpolated onto the board time stamps (board = reference grid, 10 ms), so the
host log may be written at a different rate; for a clean comparison run the
host at log_hz = 100.

Per state it reports RMS difference, max absolute difference (and the time it
occurs), the signal range, and RMS as a percentage of range. An optional lag
search estimates a constant time shift between the two logs.

Usage:
  diff_states.py host.csv board.csv [--states v_mps,yaw_rate_radps,...]
                 [--lag-search-ms 100] [--plot out.png] [--csv-out summary.csv]
                 [--tmax 30]

Exit status 0 always (this is a measurement tool, it does not judge pass/fail);
use --fail-rms-pct to make it return 1 when any state exceeds a threshold.
"""
import argparse
import csv
import math
import sys

import numpy as np

# canonical name -> (aliases with unit conversion factor to canonical)
ALIASES = {
    "yaw_rad": [("yaw_rad", 1.0), ("yaw_deg", math.pi / 180.0)],
    "steer_virtual_rad": [("steer_virtual_rad", 1.0), ("steer_deg", math.pi / 180.0)],
    "batt_soc_pct": [("batt_soc_pct", 1.0), ("batt_soc_truth", 1.0)],
}
DEFAULT_STATES = ["x_m", "y_m", "yaw_rad", "v_mps", "vy_mps", "yaw_rate_radps",
                  "a_long_mps2", "a_lat_mps2", "steer_virtual_rad", "batt_soc_pct"]
ANGLE_STATES = {"yaw_rad"}


def load(path):
    with open(path, newline="") as f:
        lines = [ln for ln in f if ln.strip() and not ln.startswith("#")]
    rd = csv.DictReader(lines)
    cols = {k: [] for k in rd.fieldnames}
    for row in rd:
        for k, v in row.items():
            try:
                cols[k].append(float(v))
            except (TypeError, ValueError):
                cols[k].append(float("nan"))
    return {k: np.asarray(v) for k, v in cols.items()}


def get(table, name):
    """Return column `name` in canonical units, or None if absent."""
    for alias, factor in ALIASES.get(name, [(name, 1.0)]):
        if alias in table:
            if alias != name:
                print(f"note: using column '{alias}' as '{name}' (x{factor:g}); verify it is the same quantity",
                      file=sys.stderr)
            return table[alias] * factor
    return None


def interp(t_src, y_src, t_dst, angle=False):
    if angle:
        y_src = np.unwrap(y_src)
    return np.interp(t_dst, t_src, y_src)


def estimate_lag(t, a, b, max_lag_s, dt):
    """Lag (s) to apply to b so that it best matches a; positive = b is late."""
    best, best_l = None, 0.0
    n = int(round(max_lag_s / dt))
    for k in range(-n, n + 1):
        if k >= 0:
            x, y = a[k:], b[:len(b) - k]
        else:
            x, y = a[:len(a) + k], b[-k:]
        if len(x) < 10:
            continue
        e = float(np.sqrt(np.mean((x - y) ** 2)))
        if best is None or e < best:
            best, best_l = e, k * dt
    return best_l


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("host_csv")
    ap.add_argument("board_csv")
    ap.add_argument("--states", default=",".join(DEFAULT_STATES),
                    help="comma list of canonical state names (default: %(default)s)")
    ap.add_argument("--tmax", type=float, default=None, help="ignore samples after this time (s)")
    ap.add_argument("--host-time-offset", type=float, default=0.0,
                    help="seconds added to the host t_s before alignment (manual alignment)")
    ap.add_argument("--lag-search-ms", type=float, default=0.0,
                    help="if >0, report the best-matching constant time shift within +/- this many ms")
    ap.add_argument("--plot", metavar="PNG", help="write overlay + difference plots")
    ap.add_argument("--csv-out", metavar="CSV", help="write the per-state summary table")
    ap.add_argument("--fail-rms-pct", type=float, default=None,
                    help="exit 1 if any state's RMS exceeds this percent of its range")
    a = ap.parse_args()

    host, board = load(a.host_csv), load(a.board_csv)
    for nm, t in (("host", host), ("board", board)):
        if "t_s" not in t:
            sys.exit(f"{nm} log has no t_s column")
    th = host["t_s"] + a.host_time_offset
    tb = board["t_s"]
    lo, hi = max(th.min(), tb.min()), min(th.max(), tb.max())
    if a.tmax is not None:
        hi = min(hi, a.tmax)
    m = (tb >= lo) & (tb <= hi)
    if m.sum() < 10:
        sys.exit(f"time overlap too small: host [{th.min():.3f},{th.max():.3f}] board [{tb.min():.3f},{tb.max():.3f}]")
    t = tb[m]
    dt = float(np.median(np.diff(t)))
    print(f"overlap {lo:.3f}..{hi:.3f} s, {m.sum()} board samples, dt={dt*1e3:.2f} ms")
    print(f"host rows={len(th)} (median dt {np.median(np.diff(th))*1e3:.2f} ms), board rows={len(tb)}")

    rows, series = [], {}
    for name in [s.strip() for s in a.states.split(",") if s.strip()]:
        hv, bv = get(host, name), get(board, name)
        if hv is None or bv is None:
            print(f"skip {name}: missing in {'host' if hv is None else 'board'} log", file=sys.stderr)
            continue
        ang = name in ANGLE_STATES
        h = interp(th, hv, t, angle=ang)
        b = bv[m]
        if ang:
            b = np.unwrap(b)
            # remove whole-turn offset only
            h = h - 2 * math.pi * round(float(np.mean(h - b)) / (2 * math.pi))
        d = h - b
        rng = float(np.nanmax(b) - np.nanmin(b))
        rms = float(np.sqrt(np.nanmean(d ** 2)))
        imax = int(np.nanargmax(np.abs(d)))
        row = dict(state=name, rms=rms, max_abs=float(abs(d[imax])), t_at_max=float(t[imax]),
                   range=rng, rms_pct_range=(100.0 * rms / rng) if rng > 0 else float("nan"),
                   lag_ms=float("nan"))
        if a.lag_search_ms > 0:
            row["lag_ms"] = 1e3 * estimate_lag(t, h, b, a.lag_search_ms / 1e3, dt)
        rows.append(row)
        series[name] = (h, b, d)

    hdr = f"{'state':<20}{'RMS':>12}{'max|d|':>12}{'t@max[s]':>10}{'range':>12}{'RMS/range%':>12}"
    if a.lag_search_ms > 0:
        hdr += f"{'lag[ms]':>9}"
    print(hdr)
    for r in rows:
        ln = (f"{r['state']:<20}{r['rms']:>12.5g}{r['max_abs']:>12.5g}{r['t_at_max']:>10.2f}"
              f"{r['range']:>12.5g}{r['rms_pct_range']:>12.4f}")
        if a.lag_search_ms > 0:
            ln += f"{r['lag_ms']:>9.1f}"
        print(ln)
    print("difference = host - board; angles unwrapped; board logs carry float32 precision "
          "(~1e-7 relative) for all fields except x_m, y_m.")

    if a.csv_out:
        with open(a.csv_out, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
    if a.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        n = len(series)
        fig, ax = plt.subplots(n, 2, figsize=(12, 2.2 * n), sharex=True, squeeze=False)
        for i, (name, (h, b, d)) in enumerate(series.items()):
            ax[i][0].plot(t, h, label="host (SIL)", lw=1.2)
            ax[i][0].plot(t, b, "--", label="board", lw=1.2)
            ax[i][0].set_ylabel(name, fontsize=8)
            ax[i][1].plot(t, d, color="tab:red", lw=1)
            ax[i][1].set_ylabel("host-board", fontsize=8)
        ax[0][0].legend(fontsize=7)
        ax[-1][0].set_xlabel("t [s]")
        ax[-1][1].set_xlabel("t [s]")
        fig.tight_layout()
        fig.savefig(a.plot, dpi=130)
        print(f"wrote {a.plot}")
    if a.fail_rms_pct is not None and any(r["rms_pct_range"] > a.fail_rms_pct for r in rows):
        sys.exit(1)


if __name__ == "__main__":
    main()
