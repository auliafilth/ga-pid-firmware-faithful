"""
evaluate.py - Turn hardware logs into the paper's tables and figures.

  python evaluate.py data/pid_*.csv

* metrics per run (rise time 10-90 %, 2 % settling time, overshoot, ess, ITAE)
  with exactly the same definitions as the simulator (gapid.fwsim.step_metrics);
* mean +/- SD over repeated runs of the same (load, gain id);
* results/hardware_metrics.csv and paper/tables/tab_hardware.tex;
* figures/step_<load>.png: all gain sets on one axis, mean trace with min-max band;
* figures/sim_vs_hw_<load>_<gainid>.png: hardware vs firmware-faithful prediction
  (needs an identified model for that load in config/plant_config.yaml).
"""
import argparse
import csv
import glob
import os
from collections import defaultdict

import numpy as np

from gapid import ROOT, load_config
from gapid.fwsim import Firmware, plant_from_dict, simulate, step_metrics, load_change_metrics
from gapid.io import read_log
from gapid.plotting import OKABE, plot_step_compare

LOADS = ["no_load", "light_100g", "heavy_300g", "change"]
COLORS = [OKABE["blue"], OKABE["vermillion"], OKABE["green"], OKABE["purple"], OKABE["orange"]]
STYLES = ["-", "--", "-.", ":", "-"]


def parse_name(fname):
    # pid_<load>_<gainid>_r<k>_<stamp>.csv
    base = os.path.basename(fname)[4:]
    load = next((l for l in LOADS if base.startswith(l + "_")), "unknown")
    rest = base[len(load) + 1:]
    gid = rest.rsplit("_r", 1)[0]
    return load, gid


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="+")
    ap.add_argument("--window", type=float, default=None, help="seconds used for step metrics (default config)")
    args = ap.parse_args()
    cfg = load_config()
    fw = Firmware.from_dict(cfg["firmware"])
    T = args.window or cfg["experiment"]["duration_s"]
    models = {m["name"]: m for m in (cfg.get("identified_models") or [])}
    groups = defaultdict(list)
    rows = []
    for f in [x for p in args.files for x in glob.glob(p)]:
        meta, d = read_log(f)
        load, gid = parse_name(f)
        gid = meta.get("ID", gid)
        sp = float(np.median(d["setpoint"]))
        t, y = d["t_s"], d["rpm_filt"]
        if load == "change":
            marks = t[d["mark"] > 0] if "mark" in d else []
            m = load_change_metrics(t, y, sp, marks)
        else:
            sel = t <= T + 1e-9
            m = step_metrics(t[sel], y[sel], sp)
        rows.append({"file": os.path.basename(f), "load": load, "gain_id": gid, **m})
        groups[(load, gid)].append((t, y, sp, meta))
    os.makedirs(os.path.join(ROOT, "results"), exist_ok=True)
    keys = sorted({k for r in rows for k in r})
    with open(os.path.join(ROOT, "results", "hardware_metrics.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=keys); w.writeheader(); w.writerows(rows)

    # summary table (mean +/- SD over repeats)
    summ = []
    for (load, gid), runs in sorted(groups.items()):
        rs = [r for r in rows if r["load"] == load and r["gain_id"] == gid]
        def ms(k):
            v = np.array([r[k] for r in rs if k in r], float)
            return (np.nanmean(v), np.nanstd(v, ddof=1) if len(v) > 1 else 0.0, len(v))
        summ.append((load, gid, {k: ms(k) for k in ("rise_time", "settling_time", "overshoot", "ess", "itae")
                                 if k in rs[0]}))
    tex = [r"\begin{tabular}{llccccc}", r"\toprule",
           r"Load & Gains & $n$ & $t_r$ (s) & $t_s$ (s) & OS (\%) & ITAE \\", r"\midrule"]
    for load, gid, s in summ:
        f = lambda k, p=3: (f"{s[k][0]:.{p}f}$\\pm${s[k][1]:.{p}f}" if k in s else "--")
        n = next(iter(s.values()))[2]
        tex.append(f"{load.replace('_', ' ')} & {gid} & {n} & {f('rise_time')} & {f('settling_time')} & "
                   f"{f('overshoot', 2)} & {f('itae', 2)} \\\\")
    tex += [r"\bottomrule", r"\end{tabular}"]
    os.makedirs(os.path.join(ROOT, "paper", "tables"), exist_ok=True)
    open(os.path.join(ROOT, "paper", "tables", "tab_hardware.tex"), "w").write("\n".join(tex))
    print("\n".join(tex))

    # figures per load
    for load in LOADS:
        gids = [g for (l, g) in groups if l == load]
        if not gids:
            continue
        series = []
        for i, gid in enumerate(gids):
            runs = groups[(load, gid)]
            n = min(len(r[0]) for r in runs)
            Y = np.array([r[1][:n] for r in runs]); tt = runs[0][0][:n]
            series.append({"t": tt, "y": Y.mean(0), "band": (tt, Y.min(0), Y.max(0)), "label": f"{gid} (n={len(runs)})",
                           "color": COLORS[i % 5], "ls": STYLES[i % 5]})
            # simulation vs hardware
            if load in models and runs[0][3].get("gains"):
                r = simulate(plant_from_dict(models[load]), runs[0][3]["gains"], fw, T=float(tt[-1]), setpoint=runs[0][2])
                plot_step_compare([{"t": tt, "y": Y.mean(0), "band": (tt, Y.min(0), Y.max(0)), "label": "Hardware",
                                    "color": OKABE["grey"]},
                                   {"t": r.t, "y": r.y, "label": "Firmware-faithful simulation", "color": OKABE["blue"],
                                    "ls": "--"}], runs[0][2],
                                  os.path.join(ROOT, "figures", f"sim_vs_hw_{load}_{gid}.png"))
        plot_step_compare(series, groups[(load, gids[0])][0][2],
                          os.path.join(ROOT, "figures", f"step_{load}.png"))


if __name__ == "__main__":
    main()
