"""
reproduce_thesis.py - Re-run the thesis' own GA (exact Simulink-equivalent set-up,
see gapid/thesis_repro.py) over many random seeds, to test whether the
differences reported between GA settings exceed run-to-run variability.

  python reproduce_thesis.py --seeds 20
Writes results/thesis_ga_seeds.json and results/thesis_ga_seeds_summary.csv
"""
import argparse, csv, json, os
import numpy as np
from gapid import ROOT
from gapid import thesis_repro as tr

if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--procs", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    a = ap.parse_args()
    res = tr.seed_study(a.seeds, a.procs)
    os.makedirs(os.path.join(ROOT, "results"), exist_ok=True)
    json.dump(res, open(os.path.join(ROOT, "results", "thesis_ga_seeds.json"), "w"))
    with open(os.path.join(ROOT, "results", "thesis_ga_seeds_summary.csv"), "w", newline="") as f:
        w = csv.writer(f); w.writerow(["config", "n", "fitness_mean", "fitness_sd", "fitness_min", "fitness_max"])
        for tag in list(tr.SENSITIVITY) + ["single"]:
            fit = np.array([1 / (r[3] + 1e-5) for r in res if r[0] == tag])
            w.writerow([tag, len(fit), fit.mean(), fit.std(ddof=1), fit.min(), fit.max()])
            print(f"{tag:7s} fitness {fit.mean():.4f} +/- {fit.std(ddof=1):.4f}  [{fit.min():.4f}, {fit.max():.4f}]")
