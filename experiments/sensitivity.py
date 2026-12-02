#!/usr/bin/env python3
"""Task 5: +-10 % / +-20 % sensitivity of CG height, tyre friction mu and yaw inertia on ONE
manoeuvre (heavy_truck, 10 deg step steer at 7 m/s, PI speed hold).  Uses the C++ plant only.

Reported per case: steady yaw rate, peak yaw rate (overshoot), 63 % rise time, steady lateral
acceleration (sum Fy / m), steady sideslip velocity vy, minimum wheel load, peak tyre force
utilisation Fy/(mu*Fz).
"""
import argparse
import csv
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import e1_common as C

SCALES = [0.8, 0.9, 1.0, 1.1, 1.2]
PARAMS = [("cg_scale", "CG height"), ("mu_scale", "tyre mu"), ("iz_scale", "yaw inertia Iz")]


def metrics(path, mass, mu):
    meta, d = C.load_csv(path)
    t, r = d["t"], d["r_radps"]
    t_step = float(meta["t_step"])
    n_avg = 200
    r_ss = float(np.mean(r[-n_avg:]))
    vy_ss = float(np.mean(d["vy_mps"][-n_avg:]))
    v = float(np.mean(d["vx_mps"][-n_avg:]))
    fy = sum(d[k] for k in ("Fy_fl", "Fy_fr", "Fy_rl", "Fy_rr")) / mass
    ay_ss = float(np.mean(fy[-n_avg:]))
    i63 = int(np.argmax(r >= 0.632 * r_ss))
    mu_eff = float(meta["mu"])
    util = max(np.max(np.abs(d["Fy_" + w]) / (mu_eff * d["Fz_" + w])) for w in ("fl", "fr", "rl", "rr"))
    fzmin = min(np.min(d["Fz_" + w]) for w in ("fl", "fr", "rl", "rr"))
    return dict(r_ss=r_ss, r_peak=float(np.max(r)), overshoot_pct=100 * (float(np.max(r)) / r_ss - 1),
                t63_s=float(t[i63] - t_step), ay_ss=ay_ss, vy_ss=vy_ss, v=v, fz_min_kN=fzmin / 1e3,
                fy_util=float(util), vy_peak_abs=float(np.max(np.abs(d["vy_mps"]))))


def run(build_dir, out_dir, vehicle=C.TRUCK, v=7.0, steer=10.0, duration=60.0):
    os.makedirs(out_dir, exist_ok=True)
    import yaml
    mass = float(yaml.safe_load(open(vehicle))["vehicle"]["geometry"]["mass_kg"])
    rows = []
    for pname, plabel in PARAMS:
        for sc in SCALES:
            tag = f"sens_{pname}_{sc:.1f}"
            path = os.path.join(out_dir, "raw", tag + ".csv")
            os.makedirs(os.path.dirname(path), exist_ok=True)
            kw = dict(v=v, steer_deg=steer, duration=duration)
            kw[pname] = sc
            C.run_runner(build_dir, vehicle, "step_steer", path, **kw)
            m = metrics(path, mass, None)
            m.update(param=plabel, scale=sc)
            rows.append(m)
    base = [r for r in rows if r["scale"] == 1.0][0]
    for r in rows:
        r["d_r_ss_pct"] = 100 * (r["r_ss"] / base["r_ss"] - 1)
        r["d_ay_ss_pct"] = 100 * (r["ay_ss"] / base["ay_ss"] - 1)
        r["d_r_peak_pct"] = 100 * (r["r_peak"] / base["r_peak"] - 1)
        r["d_t63_pct"] = 100 * (r["t63_s"] / base["t63_s"] - 1)
    keys = ["param", "scale", "r_ss", "d_r_ss_pct", "r_peak", "d_r_peak_pct", "overshoot_pct", "t63_s", "d_t63_pct",
            "ay_ss", "d_ay_ss_pct", "vy_ss", "vy_peak_abs", "fz_min_kN", "fy_util", "v"]
    with open(os.path.join(out_dir, "sensitivity.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        for r in rows:
            w.writerow({k: r[k] for k in keys})
    fig, ax = plt.subplots(1, 3, figsize=(13, 4), sharex=True)
    for pname, plabel in PARAMS:
        rr = [r for r in rows if r["param"] == plabel]
        ax[0].plot([100 * (r["scale"] - 1) for r in rr], [r["d_r_ss_pct"] for r in rr], "o-", label=plabel)
        ax[1].plot([100 * (r["scale"] - 1) for r in rr], [r["d_ay_ss_pct"] for r in rr], "o-", label=plabel)
        ax[2].plot([100 * (r["scale"] - 1) for r in rr], [r["d_t63_pct"] for r in rr], "o-", label=plabel)
    for a, tl in zip(ax, ["steady yaw rate", "steady lateral accel", "63 % rise time"]):
        a.set_title(tl); a.set_xlabel("parameter change [%]"); a.set_ylabel("change in metric [%]"); a.grid(alpha=.3)
    ax[0].legend()
    fig.suptitle(f"Sensitivity, {os.path.basename(vehicle)}: {steer:g} deg step steer at {v:g} m/s")
    fig.tight_layout(); fig.savefig(os.path.join(out_dir, "sensitivity.png"), dpi=110); plt.close(fig)
    return rows


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--build-dir", required=True); ap.add_argument("--out-dir", required=True)
    a = ap.parse_args()
    for r in run(a.build_dir, a.out_dir):
        print({k: (round(v, 5) if isinstance(v, float) else v) for k, v in r.items()})
