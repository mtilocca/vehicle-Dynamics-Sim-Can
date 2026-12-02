#!/usr/bin/env python3
"""Attribution check for finding F3: is the EV's disagreement with the linear bicycle model caused by
the hard-coded wheel inertia (Iw = 1000 kg m^2 for every vehicle)?

Replays the logged EV step-steer inputs through the INDEPENDENT reference with Iw in {1000,100,10,1}
and compares the yaw rate with the linearised single-track model (same criterion as the C++ test:
RMS and peak error relative to the steady-state yaw rate).  The C++ plant cannot be run with another Iw
without editing src/ (the value is hard-coded in plant_model.cpp).
"""
import argparse
import csv
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "reference"))
import e1_common as C  # noqa: E402
import hdv_ref  # noqa: E402


def linear_r(p, v, delta_hist, dt):
    W = p.m * 9.81
    Ff, Fr = 0.5 * W * p.b / p.L, 0.5 * W * p.a / p.L
    Cf = 2 * p.Cy * (Ff / p.Fz_ref) ** p.expo
    Cr = 2 * p.Cy * (Fr / p.Fz_ref) ** p.expo

    def f(vy, r, d):
        Fyf = Cf * (d - (vy + p.a * r) / v)
        Fyr = -Cr * (vy - p.b * r) / v
        return (Fyf + Fyr) / p.m - v * r, (p.a * Fyf - p.b * Fyr) / p.Iz

    vy = r = 0.0
    out = []
    h = dt / 10
    for d in delta_hist:
        for _ in range(10):
            k1 = f(vy, r, d); k2 = f(vy + .5 * h * k1[0], r + .5 * h * k1[1], d)
            k3 = f(vy + .5 * h * k2[0], r + .5 * h * k2[1], d); k4 = f(vy + h * k3[0], r + h * k3[1], d)
            vy += h / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]); r += h / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])
        out.append(r)
    return np.array(out), Cf, Cr


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--csv", required=True); ap.add_argument("--out-dir", required=True)
    a = ap.parse_args()
    meta, d = C.load_csv(a.csv)
    dt, v0 = float(meta["dt"]), float(meta["v0"])
    rows = []
    for Iw in (1000.0, 100.0, 10.0, 1.0):
        p = hdv_ref.load_params(C.EV)
        p.Iw = Iw
        veh = hdv_ref.Vehicle(p)
        s0 = [0, 0, 0, v0, 0, 0] + [v0 / p.R] * 4
        ref = veh.replay(s0, d["motor_cmd_nm"], d["brake_pct"], d["delta_fl_rad"], d["delta_fr_rad"], dt)
        r_ref = ref[:, 5]
        v = float(np.mean(ref[:, 3]))
        rl, Cf, Cr = linear_r(p, v, d["steer_virtual_rad"], dt)
        r_ss = v * 0.0349066 / (p.L + (p.m / p.L * (p.b / Cf - p.a / Cr)) * v * v)
        e = r_ref - rl
        rows.append(dict(Iw_kgm2=Iw, rms_over_rss=float(np.sqrt(np.mean(e ** 2)) / r_ss), peak_over_rss=float(np.max(np.abs(e)) / r_ss)))
        print(rows[-1])
    with open(os.path.join(a.out_dir, "ev_inertia_attribution.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)


if __name__ == "__main__":
    main()
