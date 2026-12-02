#!/usr/bin/env python3
"""Parse the raw E3 shell captures in paper/data/ and produce
paper/figures/e3_step_hist.pdf (+ .png) and paper/generated/e3_summary.tex.

Usage: python3 paper/scripts/plot_e3.py   (needs matplotlib)
Nothing is invented here: every number comes from `timing` / `timing hist`
output captured on the board (idle.txt, http.txt).
"""
import re, sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DATA, FIG, GEN = ROOT / "data", ROOT / "figures", ROOT / "generated"
FIG.mkdir(exist_ok=True); GEN.mkdir(exist_ok=True)

def parse(path):
    t = path.read_text()
    d = {}
    m = re.search(r"samples=(\d+)\s+periods=(\d+)", t); d["samples"], d["periods"] = map(int, m.groups())
    for key in ("step_us", "iter_us"):
        m = re.search(key + r"\s+min=([\d.]+)\s+mean=([\d.]+)\s+max=([\d.]+)", t)
        d[key] = tuple(map(float, m.groups()))
    m = re.search(r"jitter_us min=(-?[\d.]+)\s+mean_abs=([\d.]+)\s+max=([\d.]+)", t); d["jitter"] = tuple(map(float, m.groups()))
    m = re.search(r"phase_us\s+min=([\d.]+)\s+max=([\d.]+)", t); d["phase"] = tuple(map(float, m.groups()))
    m = re.search(r"deadline_miss=(\d+).*iter_over=(\d+).*missed_release=(\d+)", t); d["counts"] = tuple(map(int, m.groups()))
    m = re.search(r"calib_cyc_per_10ms=(\d+)", t); d["calib"] = int(m.group(1))
    bins = re.findall(r"\[\s*(\d+),\s*(\d+|inf)\)\s*:\s*(\d+)", t)
    d["bins"] = [(int(a), (float("inf") if b == "inf" else int(b)), int(c)) for a, b, c in bins]
    m = re.search(r"histogram \(samples=(\d+)\)", t); d["hist_samples"] = int(m.group(1))
    assert sum(c for _, _, c in d["bins"]) == d["hist_samples"], "histogram does not sum"
    return d

def main():
    phases = {"idle": parse(DATA / "idle.txt"), "http": parse(DATA / "http.txt")}
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    labels = [f"{a}-{b}" if b != float("inf") else f">={a}" for a, b, _ in phases["idle"]["bins"]]
    fig, ax = plt.subplots(figsize=(3.4, 2.6))
    w = 0.4
    for i, (name, col) in enumerate((("idle", "#4477aa"), ("http", "#cc6677"))):
        d = phases[name]
        frac = [c / d["hist_samples"] for _, _, c in d["bins"]]
        xs = [k + (i - 0.5) * w for k in range(len(frac))]
        ax.bar(xs, frac, w, label=f"{name} (n={d['hist_samples']})", color=col)
    ax.set_yscale("log"); ax.set_ylabel("fraction of samples")
    ax.set_xticks(range(len(labels))); ax.set_xticklabels(labels, rotation=70, ha="right", fontsize=6)
    ax.set_xlabel(r"model step time bin [$\mu$s] (10 ms period = last bin edge)")
    ax.legend(fontsize=7); fig.tight_layout()
    fig.savefig(FIG / "e3_step_hist.pdf"); fig.savefig(FIG / "e3_step_hist.png", dpi=200)

    # derived numbers used in the text
    out = []
    for name, d in phases.items():
        over500 = sum(c for a, _, c in d["bins"] if a >= 500)
        under100 = d["bins"][0][2]
        out.append(f"% {name}: samples={d['samples']} hist_samples={d['hist_samples']}")
        out.append(f"\\newcommand{{\\Ethree{name.capitalize()}UnderHundred}}{{{100*under100/d['hist_samples']:.2f}}}")
        out.append(f"\\newcommand{{\\Ethree{name.capitalize()}OverFiveHundred}}{{{100*over500/d['hist_samples']:.2f}}}")
        out.append(f"\\newcommand{{\\Ethree{name.capitalize()}IterUtil}}{{{100*d['iter_us'][2]/10000:.1f}}}")
        out.append(f"\\newcommand{{\\Ethree{name.capitalize()}MeanUtil}}{{{100*d['iter_us'][1]/10000:.1f}}}")
    (GEN / "e3_summary.tex").write_text("\n".join(out) + "\n")
    print("\n".join(out))

if __name__ == "__main__":
    sys.exit(main())
