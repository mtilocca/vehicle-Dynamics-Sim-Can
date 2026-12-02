#!/usr/bin/env bash
# E1 one-command harness: build if needed -> analytical tests -> scenarios -> independent
# reference -> sensitivity -> integrator -> CAN scaling.  Outputs in experiments/out/.
#
#   bash experiments/run_e1.sh            # full run (~5 min, dominated by the Python reference)
#   bash experiments/run_e1.sh --quick    # skip the Python reference replays
#
# Env: BUILD_DIR (default <repo>/build-agentA).  Requires: cmake, a C++17 compiler, python3 with
# numpy, scipy, matplotlib, pyyaml (nothing is installed by this script).
#
# Reproducibility: no randomness is used (plant, runner and reference are deterministic; the
# stage "deterministic_rerun_identical" in out/summary.csv checks a bit-identical rerun).
# NOTE: -DLOG_DBG=LOG_DEBUG works around a host-build break in src/plant/tyre_models/tyre_dugoff.cpp
# (LOG_DBG is only defined for Zephyr) without touching model code; see REPORT_E1.md finding F0.
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${BUILD_DIR:-$REPO/build-agentA}"
OUT_DIR="$REPO/experiments/out"
export LC_ALL=C PYTHONHASHSEED=0

python3 - <<'PY'
import importlib, sys
missing = [m for m in ("numpy", "scipy", "matplotlib", "yaml") if importlib.util.find_spec(m) is None]
if missing:
    sys.exit("missing python modules: " + ", ".join(missing) + " (not installing; see script header)")
PY

if [ ! -f "$BUILD_DIR/CMakeCache.txt" ]; then
  cmake -S "$REPO" -B "$BUILD_DIR" -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS="-DLOG_DBG=LOG_DEBUG"
fi
cmake --build "$BUILD_DIR" -j"$(nproc)" --target test_plant_analytical e1_runner

mkdir -p "$OUT_DIR"
python3 "$REPO/experiments/run_e1.py" --build-dir "$BUILD_DIR" --out-dir "$OUT_DIR" "$@"
echo "results in $OUT_DIR"
