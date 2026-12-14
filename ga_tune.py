"""
ga_tune.py - Tune PID gains with the thesis GA on the firmware-faithful simulator.

  # 1) main comparison: single-model vs multi-model, 20 seeds each
  python ga_tune.py --mode single --seeds 20
  python ga_tune.py --mode multi  --seeds 20

  # 2) GA sensitivity study (one factor at a time, like thesis Table 4.4)
  python ga_tune.py --mode multi --sensitivity --seeds 20

  # 3) reproduce the thesis set-up (physical model, gains then CONVERTED to firmware units)
  python ga_tune.py --mode multi --plant physics --seeds 20

Results: results/ga_runs.csv (one row per run), results/gain_registry.json
(one entry per run + a '<tag>-best' entry = best run, ready for log_serial.py),
results/convergence_<tag>.csv.

Uses all CPU cores (multiprocessing) - 20 seeds x 3 models x 30 x 100 takes a
few minutes on a desktop PC.
"""
import argparse
import csv
import json
import os
import time
from multiprocessing import Pool

import numpy as np

from gapid import ROOT, load_config
from gapid.fwsim import Firmware, plant_from_dict
from gapid.ga import GAConfig, append_registry, run_ga
from gapid import physics as ph


def build_plants(cfg, which: str):
    if which == "identified":
        ms = cfg.get("identified_models") or []
        if not ms:
            raise SystemExit("no identified_models in config - run identify_plant.py first")
        return [plant_from_dict(m) for m in ms]
    p = ph.MotorParams(**cfg["physics"], V_supply=cfg["hardware"]["supply_voltage"])
    out = []
    for ld in cfg["loads"]:
        Jx = ph.load_inertia(ld["mass_kg"], ld["radius_m"], ld.get("shape", "disc")) if ld["mass_kg"] > 0 else 0.0
        out.append(plant_from_dict(ph.to_pwm_rpm_fopdt(p, Jx, name=ld["name"])))
    return out


def _job(args):
    plants, fw_d, gcfg, seed, T, sp = args
    return run_ga(plants, Firmware.from_dict(fw_d), gcfg, seed, T=T, sp=sp)


def run_batch(tag, plants_for_cost, fw_d, gcfg, seeds, T, sp, procs):
    jobs = [(plants_for_cost, fw_d, gcfg, s, T, sp) for s in range(seeds)]
    t0 = time.time()
    with Pool(processes=procs) as pool:
        res = pool.map(_job, jobs)
    print(f"[{tag}] {seeds} runs in {time.time()-t0:.0f} s")
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", choices=["single", "multi"], required=True)
    ap.add_argument("--plant", choices=["identified", "physics"], default="identified")
    ap.add_argument("--seeds", type=int, default=None)
    ap.add_argument("--sensitivity", action="store_true")
    ap.add_argument("--overshoot-limit", type=float, default=None)
    ap.add_argument("--procs", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    args = ap.parse_args()
    cfg = load_config()
    fw_d = cfg["firmware"]
    T, sp = cfg["experiment"]["duration_s"], cfg["experiment"]["setpoint_rpm"]
    g = cfg["ga"]
    seeds = args.seeds or g["seeds"]
    plants = build_plants(cfg, args.plant)
    if args.mode == "single":
        plants = [p for p in plants if p.name == "no_load"] or plants[:1]
    print("models used in the cost:", [(p.name, round(p.K, 3), round(getattr(p, 'tau', 0), 4)) for p in plants])

    base = dict(population=g["population"], generations=g["generations"], crossover_prob=g["crossover_prob"],
                mutation_prob=g["mutation_prob"], lb=g["bounds_lower"], ub=g["bounds_upper"],
                multi_alpha=g["multi_alpha"], overshoot_limit=args.overshoot_limit)
    configs = [("base", base)]
    if args.sensitivity:
        s = g["sensitivity"]
        configs = [(f"gen{v}", {**base, "generations": v}) for v in s["generations"]] + \
                  [(f"pc{v}", {**base, "crossover_prob": v}) for v in s["crossover_prob"] if v != base["crossover_prob"]] + \
                  [(f"pm{v}", {**base, "mutation_prob": v}) for v in s["mutation_prob"] if v != base["mutation_prob"]]

    os.makedirs(os.path.join(ROOT, "results"), exist_ok=True)
    runs_csv = os.path.join(ROOT, "results", "ga_runs.csv")
    new_file = not os.path.exists(runs_csv)
    reg = os.path.join(ROOT, "results", "gain_registry.json")
    with open(runs_csv, "a", newline="") as f:
        w = csv.writer(f)
        if new_file:
            w.writerow(["tag", "mode", "plant", "config", "seed", "Kp", "Ki", "Kd", "cost", "fitness",
                        "generations", "pc", "pm", "wall_s"])
        for cname, c in configs:
            tag = f"GA-{args.mode.upper()}-{args.plant[:2].upper()}-{cname}"
            res = run_batch(tag, plants, fw_d, GAConfig(**c), seeds, T, sp, args.procs)
            hist = np.array([r.history_cost for r in res])
            np.savetxt(os.path.join(ROOT, "results", f"convergence_{tag}.csv"), hist.T, delimiter=",",
                       header=",".join(f"seed{r.seed}" for r in res), comments="")
            for r in res:
                w.writerow([tag, args.mode, args.plant, cname, r.seed, *[f"{x:.6f}" for x in r.gains],
                            f"{r.cost:.6f}", f"{r.fitness:.6f}", c["generations"], c["crossover_prob"],
                            c["mutation_prob"], f"{r.wall_time_s:.1f}"])
                append_registry(reg, {"id": f"{tag}-s{r.seed:02d}", "gains": r.gains, "cost": r.cost,
                                      "fitness": r.fitness, "seed": r.seed, "models": r.models,
                                      "config": r.config, "plant": args.plant,
                                      "created": time.strftime("%Y-%m-%d %H:%M:%S")})
            best = min(res, key=lambda r: r.cost)
            append_registry(reg, {"id": f"{tag}-best", "gains": best.gains, "cost": best.cost,
                                  "fitness": best.fitness, "seed": best.seed, "models": best.models,
                                  "config": best.config, "plant": args.plant,
                                  "created": time.strftime("%Y-%m-%d %H:%M:%S")})
            costs = np.array([r.cost for r in res]); K = np.array([r.gains for r in res])
            print(f"[{tag}] cost mean={costs.mean():.4f} sd={costs.std(ddof=1):.4f} best={costs.min():.4f}  "
                  f"Kp={K[:,0].mean():.3f}+/-{K[:,0].std(ddof=1):.3f} Ki={K[:,1].mean():.3f}+/-{K[:,1].std(ddof=1):.3f} "
                  f"Kd={K[:,2].mean():.4f}+/-{K[:,2].std(ddof=1):.4f}  best id: {tag}-best")


if __name__ == "__main__":
    main()
