#!/usr/bin/env python3
"""Task 6: tyre relaxation / time constants and fixed-step (dt = 10 ms) stability and accuracy.

(1) The plant's tyre model has NO relaxation dynamics (forces are algebraic in slip), so the
    tyre relaxation time constant is 0 by construction.  What does have a time constant is the
    wheel-slip loop  tau_w = Iw*v / (Cx(Fz)*R^2)  (forward-Euler stable iff dt < 2*tau_w) and
    the bicycle yaw/sway modes.  Both are computed analytically here from the YAML + the
    plant's hard-coded tyre constants.
(2) Accuracy: the same step-steer manoeuvre at dt = 10, 5, 2, 1, 0.5 ms; error of the 10 ms run
    against the 0.5 ms run (sampled on the common 10 ms grid).
(3) Stability sweep: constant-torque straight-line run at several speeds, dt = 10 ms vs 1 ms;
    chatter metric = max second difference of the rear-left tyre force.
"""
import argparse
import csv
import math
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import yaml

import e1_common as C

G = 9.81
CX, CY, FZREF, EXPO, IW = 280000.0, 220000.0, 800000.0, 0.5, 1000.0  # plant hard-codes


def time_constants(vehicle, v):
    y = yaml.safe_load(open(vehicle))["vehicle"]["geometry"]
    m, L, R = y["mass_kg"], y["wheelbase_m"], y["wheel_radius_m"]
    a = y.get("cg_to_front_axle_m", 1.4)
    Iz = y.get("yaw_inertia_kgm2", 5000.0)
    b = L - a
    Ff, Fr = 0.5 * m * G * b / L, 0.5 * m * G * a / L
    out = {}
    for name, Fz in (("front", Ff), ("rear", Fr)):
        Cx = CX * (Fz / FZREF) ** EXPO
        out[f"tau_wheel_{name}_s"] = IW * v / (Cx * R * R)
        out[f"v_crit_dt10ms_{name}_mps"] = 0.010 * Cx * R * R / (2 * IW)
    Cf = 2 * CY * (Ff / FZREF) ** EXPO
    Cr = 2 * CY * (Fr / FZREF) ** EXPO
    a11 = -(Cf + Cr) / (m * v); a12 = -(a * Cf - b * Cr) / (m * v) - v
    a21 = -(a * Cf - b * Cr) / (Iz * v); a22 = -(a * a * Cf + b * b * Cr) / (Iz * v)
    ev = np.linalg.eigvals(np.array([[a11, a12], [a21, a22]]))
    out["bicycle_eig_re_1ps"] = ";".join(f"{e.real:.4g}{'+' if e.imag >= 0 else '-'}{abs(e.imag):.3g}j" for e in ev)
    out["bicycle_fastest_tau_s"] = float(1.0 / max(abs(e.real) for e in ev)) if max(abs(e.real) for e in ev) > 0 else float("inf")
    out["bicycle_slowest_tau_s"] = float(1.0 / min(abs(e.real) for e in ev))
    return out


def accuracy(build_dir, out_dir, vehicle, v, steer, duration):
    dts = [0.01, 0.005, 0.002, 0.001, 0.0005]
    data = {}
    for dt in dts:
        path = os.path.join(out_dir, "raw", f"dt_{dt*1e3:g}ms_{os.path.basename(vehicle)}.csv")
        os.makedirs(os.path.dirname(path), exist_ok=True)
        every = int(round(0.01 / dt))
        C.run_runner(build_dir, vehicle, "step_steer", path, v=v, steer_deg=steer, duration=duration,
                     dt=dt, log_every=every)
        data[dt] = C.load_csv(path)[1]
    ref = data[dts[-1]]
    rows = []
    for dt in dts[:-1]:
        d = data[dt]
        n = min(len(d["t"]), len(ref["t"]))
        for name in ("r_radps", "vy_mps", "vx_mps", "y_m", "yaw_rad"):
            e = d[name][:n] - ref[name][:n]
            scale = np.max(np.abs(ref[name][:n])) + 1e-12
            rows.append(dict(vehicle=os.path.basename(vehicle), dt_ms=dt * 1e3, state=name,
                             rms=float(np.sqrt(np.mean(e ** 2))), max_abs=float(np.max(np.abs(e))),
                             rms_rel_peak=float(np.sqrt(np.mean(e ** 2)) / scale),
                             max_rel_peak=float(np.max(np.abs(e)) / scale)))
    return rows, data


def stability(build_dir, out_dir, vehicle, speeds, accel, duration=4.0):
    rows = []
    for v in speeds:
        for dt in (0.01, 0.001):
            path = os.path.join(out_dir, "raw", f"stab_v{v:g}_dt{dt*1e3:g}_{os.path.basename(vehicle)}.csv")
            C.run_runner(build_dir, vehicle, "accel", path, v=v, accel=accel, duration=duration, dt=dt,
                         log_every=int(round(0.01 / dt)))
            d = C.load_csv(path)[1]
            fx = d["Fx_rl"]; fxf = d["Fx_fl"]
            sd = np.abs(fx[2:] - 2 * fx[1:-1] + fx[:-2])
            sdf = np.abs(fxf[2:] - 2 * fxf[1:-1] + fxf[:-2])
            fz = d["Fz_rl"][-1]
            rows.append(dict(vehicle=os.path.basename(vehicle), v0=v, dt_ms=dt * 1e3,
                             chatter_rear_kN=float(np.max(sd) / 1e3), chatter_front_kN=float(np.max(sdf) / 1e3),
                             Fx_rear_absmax_kN=float(np.max(np.abs(fx)) / 1e3),
                             Fx_front_absmax_kN=float(np.max(np.abs(fxf)) / 1e3)))
    return rows


def run(build_dir, out_dir):
    os.makedirs(out_dir, exist_ok=True)
    res = {}
    tc_rows = []
    for veh, v in ((C.TRUCK, 7.0), (C.EV, 12.0)):
        tc = time_constants(veh, v)
        tc.update(vehicle=os.path.basename(veh), v_mps=v)
        tc_rows.append(tc)
    res["time_constants"] = tc_rows
    acc, data = accuracy(build_dir, out_dir, C.TRUCK, 7.0, 2.0, 40.0)
    acc_ev, _ = accuracy(build_dir, out_dir, C.EV, 12.0, 2.0, 15.0)
    res["accuracy"] = acc + acc_ev
    speeds = [1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 5.0, 5.5, 6.0, 8.0]
    res["stability"] = stability(build_dir, out_dir, C.TRUCK, speeds, 0.0)
    for name, rows in res.items():
        with open(os.path.join(out_dir, f"integrator_{name}.csv"), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader(); w.writerows(rows)
    # figures
    fig, ax = plt.subplots(1, 2, figsize=(12, 4))
    t = data[0.0005]["t"]
    for dt, d in data.items():
        ax[0].plot(d["t"], d["r_radps"], label=f"dt={dt*1e3:g} ms", lw=1.2)
    ax[0].set_xlabel("t [s]"); ax[0].set_ylabel("yaw rate [rad/s]"); ax[0].legend(); ax[0].grid(alpha=.3)
    ax[0].set_title("truck step steer, dt convergence")
    st = res["stability"]
    for dt in (10.0, 1.0):
        rr = [r for r in st if r["dt_ms"] == dt]
        ax[1].semilogy([r["v0"] for r in rr], [max(r["chatter_rear_kN"], r["chatter_front_kN"]) + 1e-6 for r in rr], "o-",
                       label=f"dt={dt:g} ms")
    tcT = tc_rows[0]
    ax[1].axvline(tcT["v_crit_dt10ms_rear_mps"], ls=":", c="k"); ax[1].axvline(tcT["v_crit_dt10ms_front_mps"], ls=":", c="gray")
    ax[1].set_xlabel("initial speed [m/s]"); ax[1].set_ylabel("max tyre-force chatter [kN]"); ax[1].legend(); ax[1].grid(alpha=.3)
    ax[1].set_title("wheel-slip loop stability (dotted: dt = 2*tau_w limit, rear / front)")
    fig.tight_layout(); fig.savefig(os.path.join(out_dir, "integrator.png"), dpi=110); plt.close(fig)
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--build-dir", required=True); ap.add_argument("--out-dir", required=True)
    a = ap.parse_args()
    r = run(a.build_dir, a.out_dir)
    for k, rows in r.items():
        print("==", k)
        for row in rows:
            print({kk: (round(vv, 5) if isinstance(vv, float) else vv) for kk, vv in row.items()})
