"""Shared helpers for the E1 experiment scripts (runner invocation, CSV loading)."""
import os
import subprocess
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(REPO, "experiments", "reference"))
from compare import load_csv  # noqa: E402,F401

TRUCK = os.path.join(REPO, "config", "vehicles", "heavy_truck.yaml")
EV = os.path.join(REPO, "config", "vehicles", "performance_ev.yaml")


def runner_path(build_dir):
    return os.path.join(build_dir, "test", "e1_runner")


def run_runner(build_dir, vehicle, manoeuvre, out, **kw):
    """kw keys are runner option names with '_' for '-' (e.g. steer_deg=2)."""
    cmd = [runner_path(build_dir), "--vehicle", vehicle, "--manoeuvre", manoeuvre, "--out", out]
    for k, v in kw.items():
        cmd += ["--" + k.replace("_", "-"), str(v)]
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return out
