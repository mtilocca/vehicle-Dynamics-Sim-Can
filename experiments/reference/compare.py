#!/usr/bin/env python3
"""Compare e1_runner CSV output with the independent reference (hdv_ref.py).

Usage: compare.py --csv run.csv --vehicle config/vehicles/heavy_truck.yaml --tag NAME
                  --out-dir experiments/out [--vmin 1.5] [--variant sigma_denominator=code ...]
Writes <out-dir>/<tag>_errors.csv (appended row to summary via --summary) and <tag>.png.
"""
import argparse
import csv
import os
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import hdv_ref  # noqa: E402


def load_csv(path):
    meta, rows, hdr = {}, [], None
    with open(path) as f:
        for ln in f:
            if ln.startswith("#"):
                for tok in ln[1:].split():
                    if "=" in tok:
                        k, v = tok.split("=", 1)
                        meta[k] = v
                continue
            if hdr is None:
                hdr = ln.strip().split(",")
                continue
            rows.append([float(x) for x in ln.split(",")])
    a = np.array(rows)
    return meta, {h: a[:, i] for i, h in enumerate(hdr)}


STATES = [("x_m", 0, 1.0), ("y_m", 1, 1.0), ("yaw_rad", 2, 1.0), ("vx_mps", 3, 1.0),
          ("vy_mps", 4, 1.0), ("r_radps", 5, 1.0),
          ("om_fl", 6, 1.0), ("om_fr", 7, 1.0), ("om_rl", 8, 1.0), ("om_rr", 9, 1.0)]


def run_compare(csv_path, vehicle, tag, out_dir, vmin=1.5, variant=None, scheme="rk4", n_sub=2):
    meta, d = load_csv(csv_path)
    cg = float(meta.get("cg_scale", 1)); mu = float(meta.get("mu_scale", 1)); iz = float(meta.get("iz_scale", 1))
    p = hdv_ref.load_params(vehicle, cg, mu, iz)
    dt = float(meta["dt"]); v0 = float(meta["v0"])
    veh = hdv_ref.Vehicle(p, variant)
    s0 = [0, 0, 0, v0, 0, 0] + [v0 / p.R] * 4
    ref = veh.replay(s0, d["motor_cmd_nm"], d["brake_pct"], d["delta_fl_rad"], d["delta_fr_rad"], dt, scheme, n_sub)
    sim = np.column_stack([d["x_m"], d["y_m"], d["yaw_rad"], d["vx_mps"], d["vy_mps"], d["r_radps"],
                           d["om_fl"], d["om_fr"], d["om_rl"], d["om_rr"]])
    mask = d["vx_mps"] > vmin
    # truncate at first sample where the speed drops under vmin (braking runs)
    if not mask.all():
        first_bad = int(np.argmax(~mask))
        mask[first_bad:] = False
    rows = []
    for name, idx, _ in STATES:
        e = ref[:, idx] - sim[:, idx]
        if name == "yaw_rad":  # the plant wraps yaw to [-pi, pi]; compare modulo 2*pi
            e = (e + np.pi) % (2 * np.pi) - np.pi
        e = e[mask]
        scale = float(np.max(np.abs(sim[mask, idx])) + 1e-12)
        if name == "yaw_rad":  # scale by unwrapped excursion
            scale = float(np.max(np.abs(np.unwrap(sim[mask, idx]))) + 1e-12)
        rows.append(dict(tag=tag, vehicle=os.path.basename(vehicle), state=name,
                         rms=float(np.sqrt(np.mean(e ** 2))), max_abs=float(np.max(np.abs(e))),
                         sim_peak=scale, rms_rel_peak=float(np.sqrt(np.mean(e ** 2)) / scale),
                         max_rel_peak=float(np.max(np.abs(e)) / scale), n=int(mask.sum()),
                         scheme=scheme, variant=";".join(f"{k}={v}" for k, v in (variant or {}).items())))
    # figure
    t = d["t"]
    fig, ax = plt.subplots(2, 3, figsize=(13, 7))
    for a, (nm, idx, lab) in zip(ax.flat, [("vx_mps", 3, "vx [m/s]"), ("vy_mps", 4, "vy [m/s]"),
                                           ("r_radps", 5, "yaw rate [rad/s]"), ("om_rl", 8, "omega RL [rad/s]")] ):
        a.plot(t[mask], sim[mask, idx], label="C++ plant", lw=1.6)
        a.plot(t[mask], ref[mask, idx], "--", label="Python reference", lw=1.2)
        a.set_xlabel("t [s]"); a.set_ylabel(lab); a.grid(alpha=.3)
    ax[0, 0].legend()
    ax[1, 1].plot(sim[mask, 0], sim[mask, 1], label="C++ plant"); ax[1, 1].plot(ref[mask, 0], ref[mask, 1], "--", label="reference")
    ax[1, 1].set_xlabel("x [m]"); ax[1, 1].set_ylabel("y [m]"); ax[1, 1].axis("equal"); ax[1, 1].grid(alpha=.3)
    ax[1, 2].plot(t[mask], (ref[:, 5] - sim[:, 5])[mask], label="yaw rate")
    ax[1, 2].plot(t[mask], (ref[:, 4] - sim[:, 4])[mask], label="vy")
    ax[1, 2].set_xlabel("t [s]"); ax[1, 2].set_ylabel("reference - plant"); ax[1, 2].legend(); ax[1, 2].grid(alpha=.3)
    fig.suptitle(f"{tag}  ({os.path.basename(vehicle)}, scheme={scheme})")
    fig.tight_layout()
    os.makedirs(out_dir, exist_ok=True)
    fig.savefig(os.path.join(out_dir, f"{tag}.png"), dpi=110)
    plt.close(fig)
    return rows


def ackermann_check(csv_path, vehicle):
    """Compare logged wheel angles with the documented Ackermann mapping."""
    meta, d = load_csv(csv_path)
    p = hdv_ref.load_params(vehicle)
    i = int(np.argmax(np.abs(d["steer_virtual_rad"])))
    delta = d["steer_virtual_rad"][i]
    fl, fr = hdv_ref.ackermann_docs(delta, p.L, p.track)
    return dict(delta_virtual=delta, doc_fl=fl, doc_fr=fr, plant_fl=d["delta_fl_rad"][i], plant_fr=d["delta_fr_rad"][i])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", required=True); ap.add_argument("--vehicle", required=True)
    ap.add_argument("--tag", required=True); ap.add_argument("--out-dir", required=True)
    ap.add_argument("--summary", help="append rows to this CSV")
    ap.add_argument("--vmin", type=float, default=1.5)
    ap.add_argument("--scheme", default="rk4", choices=["rk4", "euler"])
    ap.add_argument("--variant", nargs="*", default=[])
    a = ap.parse_args()
    variant = dict(kv.split("=", 1) for kv in a.variant)
    rows = run_compare(a.csv, a.vehicle, a.tag, a.out_dir, a.vmin, variant, a.scheme)
    for r in rows:
        print(f"{r['tag']:28s} {r['state']:8s} rms={r['rms']:.4g} max={r['max_abs']:.4g} "
              f"rms/peak={r['rms_rel_peak']:.3g} max/peak={r['max_rel_peak']:.3g}")
    if a.summary:
        new = not os.path.exists(a.summary)
        with open(a.summary, "a", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            if new:
                w.writeheader()
            w.writerows(rows)


if __name__ == "__main__":
    main()
