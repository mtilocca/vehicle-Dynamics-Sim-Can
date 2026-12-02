#!/usr/bin/env python3
"""E1 orchestrator (called by run_e1.sh).  Deterministic: no random numbers are used anywhere in
the plant, runner or reference (the seeds below are only recorded for completeness).

Stages: unit/analytical tests -> scenarios -> independent reference comparison (+ variants for
the documented-vs-code discrepancies) -> Ackermann check -> sensitivity -> integrator -> CAN
scaling.  Everything lands in experiments/out/.
"""
import argparse
import csv
import hashlib
import os
import re
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "reference"))

import e1_common as C  # noqa: E402
import compare  # noqa: E402
import sensitivity  # noqa: E402
import integrator_check  # noqa: E402

SEED = 0  # plant/runner/reference are fully deterministic; kept for the record in the summary

SCENARIOS = [
    # tag, vehicle, manoeuvre, runner kwargs, compare vmin
    ("truck_step_steer_2deg", C.TRUCK, "step_steer", dict(v=7, steer_deg=2, duration=40), 1.5),
    ("truck_step_steer_10deg", C.TRUCK, "step_steer", dict(v=7, steer_deg=10, duration=40), 1.5),
    ("truck_const_radius_60m", C.TRUCK, "const_radius", dict(v=6, radius=60, duration=30), 1.5),
    ("truck_brake_100pct", C.TRUCK, "brake", dict(v=8, t_brake=4, brake_pct=100, duration=20), 4.0),
    ("truck_accel_0p5", C.TRUCK, "accel", dict(v=6, accel=0.5, duration=10), 1.5),
    ("ev_step_steer_2deg", C.EV, "step_steer", dict(v=12, steer_deg=2, duration=15), 1.5),
    ("ev_const_radius_60m", C.EV, "const_radius", dict(v=10, radius=60, duration=15), 1.5),
    ("ev_brake_60pct", C.EV, "brake", dict(v=14, t_brake=3, brake_pct=60, duration=8), 1.5),
]

# (scenario tag, variant dict, label): explain documented-vs-code discrepancies with the reference
VARIANTS = [
    ("truck_accel_0p5", dict(sigma_denominator="code"), "D2 code sigma_x denominator"),
    ("truck_step_steer_10deg", dict(tyre_scaling="tex"), "D3 tex: linear Cy*Fz/100kN"),
    ("truck_step_steer_10deg", dict(load_transfer="tex"), "D4 tex: lateral transfer on every wheel"),
]


def sh(cmd, **kw):
    return subprocess.run(cmd, check=False, capture_output=True, text=True, **kw)


def sha(path):
    return hashlib.sha256(open(path, "rb").read()).hexdigest()


def stage_tests(build_dir, out_dir):
    exe = os.path.join(build_dir, "test", "test_plant_analytical")
    r1 = sh([exe, "--gtest_color=no"])
    r2 = sh([exe, "--gtest_color=no", "--gtest_also_run_disabled_tests", "--gtest_filter=*KnownFail*"])
    open(os.path.join(out_dir, "tests_analytical.txt"), "w").write(r1.stdout + r1.stderr)
    open(os.path.join(out_dir, "tests_known_fail.txt"), "w").write(r2.stdout + r2.stderr)
    rows = []
    for txt, src in ((r1.stdout, "enabled"), (r2.stdout, "known_fail")):
        for m in re.finditer(r"\[METRIC\] (\w+)\.(\S+) = (\S+)", txt):
            rows.append(dict(source=src, config=m.group(1), metric=m.group(2), value=m.group(3)))
    with open(os.path.join(out_dir, "test_metrics.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["source", "config", "metric", "value"]); w.writeheader(); w.writerows(rows)
    passed = re.search(r"\[  PASSED  \] (\d+) tests?", r1.stdout)
    return dict(enabled_returncode=r1.returncode, known_fail_returncode=r2.returncode,
                enabled_passed=int(passed.group(1)) if passed else 0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--build-dir", required=True)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--quick", action="store_true", help="skip the slow reference replays (C++ stages only)")
    a = ap.parse_args()
    out = a.out_dir
    os.makedirs(os.path.join(out, "raw"), exist_ok=True)
    t0 = time.time()
    summary = {"seed": SEED}

    summary.update(stage_tests(a.build_dir, out))

    # scenarios (C++ plant)
    csvs = {}
    for tag, veh, man, kw, vmin in SCENARIOS:
        path = os.path.join(out, "raw", tag + ".csv")
        C.run_runner(a.build_dir, veh, man, path, **kw)
        csvs[tag] = (path, veh, vmin)
    # determinism: rerun one scenario and compare hashes
    tag0 = SCENARIOS[0][0]
    p2 = os.path.join(out, "raw", tag0 + "_rerun.csv")
    C.run_runner(a.build_dir, SCENARIOS[0][1], SCENARIOS[0][2], p2, **SCENARIOS[0][3])
    summary["deterministic_rerun_identical"] = sha(p2) == sha(csvs[tag0][0])

    if not a.quick:
        rows = []
        for tag, (path, veh, vmin) in csvs.items():
            print(f"[reference] {tag}", flush=True)
            rows += compare.run_compare(path, veh, tag, out, vmin=vmin)
        for tag, variant, label in VARIANTS:
            path, veh, vmin = csvs[tag]
            vtag = tag + "__" + "_".join(f"{k}-{v}" for k, v in variant.items())
            print(f"[reference variant] {vtag}", flush=True)
            for r in compare.run_compare(path, veh, vtag, out, vmin=vmin, variant=variant):
                r["variant_label"] = label
                rows.append(r)
        keys = sorted({k for r in rows for k in r.keys()}, key=lambda k: (k != "tag", k))
        with open(os.path.join(out, "reference_errors.csv"), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(rows)
        ack = []
        for tag in ("truck_step_steer_10deg", "ev_step_steer_2deg"):
            path, veh, _ = csvs[tag]
            d = compare.ackermann_check(path, veh)
            d["scenario"] = tag
            ack.append(d)
        with open(os.path.join(out, "ackermann_check.csv"), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(ack[0].keys())); w.writeheader(); w.writerows(ack)

        print("[EV wheel-inertia attribution]", flush=True)
        sh([sys.executable, os.path.join(HERE, "ev_inertia_attribution.py"),
            "--csv", csvs["ev_step_steer_2deg"][0], "--out-dir", out])

    print("[sensitivity]", flush=True)
    sensitivity.run(a.build_dir, out)
    print("[integrator]", flush=True)
    integrator_check.run(a.build_dir, out)
    print("[can scaling]", flush=True)
    sh([sys.executable, os.path.join(HERE, "can_scaling_check.py"), "--out-dir", out])
    summary["wall_time_s"] = round(time.time() - t0, 1)
    with open(os.path.join(out, "summary.csv"), "w", newline="") as f:
        w = csv.writer(f); w.writerow(["key", "value"])
        for k, v in summary.items():
            w.writerow([k, v])
    print("done:", summary)


if __name__ == "__main__":
    main()
