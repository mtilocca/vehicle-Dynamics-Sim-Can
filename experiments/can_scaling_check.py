#!/usr/bin/env python3
"""Task 7 (read-only): compare config/can_map.csv (and can_map.dbc) signal ranges / scaling with the
vehicle YAML limits.  Does NOT modify the CAN map.

Checks per signal
  1. representable physical range of the bit field (length, signedness, factor, offset) must contain
     the declared [min, max]
  2. the physical limit implied by the vehicle YAML (when one exists) must fit inside the declared range
  3. oversize warning: declared range > 10x the YAML-implied limit (wastes resolution)
  4. fixed 'default' values of static drivetrain/geometry signals vs the YAML
  5. CSV vs DBC agreement (the simulator loads the DBC, the CSV is the source it is generated from)
"""
import argparse
import csv
import math
import os
import re

import yaml

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))


def load_csv(path):
    with open(path) as f:
        return {r["signal_name"]: r for r in csv.DictReader(f)}


def load_dbc(path):
    sig = {}
    rx = re.compile(r"SG_\s+(\w+)\s*:\s*(\d+)\|(\d+)@(\d)([+-])\s*\(([^,]+),([^)]+)\)\s*\[([^|]+)\|([^\]]+)\]")
    for ln in open(path):
        m = rx.search(ln)
        if m:
            n, start, ln_, endian, sign, fac, off, mn, mx = m.groups()
            sig[n] = dict(start=int(start), length=int(ln_), signed=(sign == "-"), factor=float(fac),
                          offset=float(off), min=float(mn), max=float(mx))
    return sig


def representable(length, signed, factor, offset):
    if signed:
        lo, hi = -(2 ** (length - 1)), 2 ** (length - 1) - 1
    else:
        lo, hi = 0, 2 ** length - 1
    a, b = lo * factor + offset, hi * factor + offset
    return min(a, b), max(a, b)


def yaml_limits(path):
    y = yaml.safe_load(open(path))["vehicle"]
    g, d, b, bat, lim = y["geometry"], y["drivetrain"], y["brakes"], y["battery"], y["limits"]
    R, N = g["wheel_radius_m"], d["gear_ratio"]
    L = {}
    L["drive_torque_cmd_nm"] = (-d["motor_torque_max_nm"], d["motor_torque_max_nm"], "motor_torque_max_nm")
    L["motor_torque_nm"] = L["drive_torque_cmd_nm"]
    L["steer_cmd_deg"] = (-35.0, 35.0, "SteerParams.delta_max_deg default (not in YAML)")
    L["steer_deg"] = L["steer_cmd_deg"]
    L["brake_force_kn"] = (0.0, b["brake_torque_max_nm"] / R / 1000.0, "brake_torque_max_nm / wheel_radius")
    L["batt_v"] = (0.0, bat["nominal_voltage_v"] * 1.15, "nominal * (0.85 + 0.30*SOC) at SOC=1 (plant model)")
    vmin = bat["nominal_voltage_v"] * 0.85
    L["batt_i"] = (-bat["max_charge_power_kw"] * 1000 / vmin, bat["max_discharge_power_kw"] * 1000 / vmin,
                   "max (dis)charge power / (0.85*nominal V)")
    L["batt_power_kw"] = (-bat["max_charge_power_kw"], bat["max_discharge_power_kw"], "battery (dis)charge power limits")
    L["motor_power_kw"] = (-d["motor_power_max_w"] / 1000, d["motor_power_max_w"] / 1000, "motor_power_max_w")
    L["regen_power_kw"] = (0.0, bat["max_charge_power_kw"], "battery max_charge_power_kw")
    L["motor_speed_rpm"] = (0.0, lim["v_max_mps"] / R * N * 60 / (2 * math.pi), "v_max / R * gear_ratio")
    L["vehicle_speed_mps"] = (-lim["v_max_mps"], lim["v_max_mps"], "v_max_mps")
    for w in ("fl", "fr", "rl", "rr"):
        L[f"wheel_{w}_rps"] = (-lim["v_max_mps"] / R, lim["v_max_mps"] / R, "v_max / R  [rad/s]")
    defaults = {
        "gear_ratio": (N, "gear_ratio"),
        "drivetrain_eff_pct": (d["efficiency"] * 100, "efficiency*100"),
        "wheel_radius_mm": (R * 1000, "wheel_radius_m*1000"),
        "wheelbase_mm": (g["wheelbase_m"] * 1000, "wheelbase_m*1000"),
        "track_width_mm": (g["track_width_m"] * 1000, "track_width_m*1000"),
    }
    return L, defaults, y


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out-dir", required=True)
    a = ap.parse_args()
    os.makedirs(a.out_dir, exist_ok=True)
    csv_sig = load_csv(os.path.join(REPO, "config", "can_map.csv"))
    dbc_sig = load_dbc(os.path.join(REPO, "config", "can_map.dbc"))
    findings = []

    def add(sev, sig, vehicle, text):
        findings.append(dict(severity=sev, signal=sig, vehicle=vehicle, finding=text))

    # 1) bit-field representability and CSV <-> DBC agreement (vehicle independent)
    for n, r in csv_sig.items():
        length, signed = int(r["bit_length"]), r["signed"].upper() == "TRUE"
        fac, off = float(r["factor"]), float(r["offset"])
        lo, hi = representable(length, signed, fac, off)
        mn, mx = float(r["min"]), float(r["max"])
        if mn < lo - 1e-9 or mx > hi + 1e-9:
            add("MISMATCH", n, "-", f"declared range [{mn:g}, {mx:g}] {r['unit']} not representable: "
                f"{length}-bit {'signed' if signed else 'unsigned'} factor {fac:g} offset {off:g} covers [{lo:g}, {hi:g}]")
        if n in dbc_sig:
            d = dbc_sig[n]
            if (abs(d["factor"] - fac) > 1e-12 or abs(d["offset"] - off) > 1e-9 or d["length"] != length
                    or d["signed"] != signed or d["start"] != int(r["start_bit"])
                    or abs(d["min"] - mn) > 1e-9 or abs(d["max"] - mx) > 1e-9):
                add("MISMATCH", n, "-", f"CSV and DBC differ: csv={fac,off,length,signed,mn,mx} dbc={d}")
        else:
            add("MISMATCH", n, "-", "signal present in CSV but not in DBC")
    for n in dbc_sig:
        if n not in csv_sig:
            add("MISMATCH", n, "-", "signal present in DBC but not in CSV")

    # 2-4) vs YAML
    rows = []
    for veh in ("heavy_truck", "performance_ev"):
        L, defaults, y = yaml_limits(os.path.join(REPO, "config", "vehicles", veh + ".yaml"))
        for n, (lo, hi, src) in L.items():
            r = csv_sig.get(n)
            if r is None:
                continue
            mn, mx = float(r["min"]), float(r["max"])
            fac = float(r["factor"])
            fits = (lo >= mn - 1e-9) and (hi <= mx + 1e-9)
            span_can, span_y = mx - mn, hi - lo
            ratio = span_can / span_y if span_y > 0 else float("inf")
            rows.append(dict(vehicle=veh, signal=n, can_min=mn, can_max=mx, factor=fac, yaml_min=lo, yaml_max=hi,
                             yaml_source=src, yaml_fits_in_can_range=fits, can_range_over_yaml_range=ratio,
                             resolution_over_yaml_range=fac / span_y if span_y > 0 else float("nan")))
            if not fits:
                add("MISMATCH", n, veh, f"YAML-implied range [{lo:g}, {hi:g}] ({src}) exceeds CAN range [{mn:g}, {mx:g}]")
            elif ratio > 10:
                add("WARN", n, veh, f"CAN range {mn:g}..{mx:g} is {ratio:.0f}x the YAML-implied span "
                    f"[{lo:g}, {hi:g}] ({src}); resolution {fac:g} = {100*fac/span_y:.3g} % of that span")
        for n, (val, src) in defaults.items():
            r = csv_sig.get(n)
            if r and abs(float(r["default"]) - val) > 1e-6 * max(1.0, abs(val)):
                add("MISMATCH", n, veh, f"CAN default {r['default']} {r['unit']} != YAML {src} = {val:g}")
        # raw count of the static-signal encodings
        r = csv_sig.get("track_width_mm")
        if r and abs((y["geometry"]["track_width_m"] * 1000) / float(r["factor"]) - round(y["geometry"]["track_width_m"] * 10)) > 1e-9:
            add("WARN", "track_width_mm", veh, f"factor 100 mm cannot represent track {y['geometry']['track_width_m']*1000:g} mm exactly")
        # drive torque scenario: controller commanding +-4000 Nm
        d = y["drivetrain"]; g = y["geometry"]; res = y["resistance"]
        T = 4000.0
        F = T * d["gear_ratio"] * d["efficiency"] / g["wheel_radius_m"]
        a_max = (F - res["rolling_resistance"]) / g["mass_kg"]
        add("INFO", "drive_torque_cmd_nm", veh,
            f"a controller limited to +-4000 Nm reaches only {100*T/d['motor_torque_max_nm']:.1f} % of the "
            f"{d['motor_torque_max_nm']:g} Nm motor limit: wheel force {F/1000:.1f} kN, net of rolling resistance "
            f"a = {a_max:.3f} m/s^2 (zero-speed, before drag)")

    # 5) static code-level observations that the CAN map cannot show (documented, not computed)
    with open(os.path.join(a.out_dir, "can_scaling_table.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
    with open(os.path.join(a.out_dir, "can_scaling_findings.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["severity", "vehicle", "signal", "finding"]); w.writeheader(); w.writerows(findings)
    for fnd in findings:
        print(f"[{fnd['severity']}] {fnd['vehicle']:15s} {fnd['signal']:22s} {fnd['finding']}")


if __name__ == "__main__":
    main()
