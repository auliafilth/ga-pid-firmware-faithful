"""
ga.py - Genetic algorithm for PID tuning, operator-for-operator identical to the
thesis MATLAB code (Lampiran A):

  * real-coded chromosome [Kp, Ki, Kd], uniform initialisation inside bounds
  * cost J: ITAE of one model (single) or mean(ITAE) + alpha*std(ITAE) over
    several models (multi), each ITAE from the firmware-faithful simulator
  * roulette-wheel selection with probability proportional to 1/J
  * arithmetic crossover on consecutive pairs with probability Pc
  * per-gene random-reset mutation with probability Pm
  * elitism: the best individual of the generation replaces slot 0
  * reported fitness = 1/(J + 1e-5), best-so-far curve is monotone

What is new compared with the thesis (fix for problem 3 and reviewer point 4):
  * every run has an explicit random seed and writes a JSON record (gains,
    cost, settings, seed, git-free timestamp) to results/gain_registry.json,
  * runs are repeated over many seeds, so results are reported as mean +/- SD,
  * an optional overshoot penalty can be switched on (off by default).
"""
from __future__ import annotations

import json
import math
import os
import time
from dataclasses import dataclass, asdict, field
from typing import Callable, List, Optional, Sequence

import numpy as np

from .fwsim import Firmware, simulate, step_metrics


@dataclass
class GAConfig:
    population: int = 30
    generations: int = 100
    crossover_prob: float = 0.8
    mutation_prob: float = 0.2
    lb: Sequence[float] = (0.0, 0.0, 0.0)
    ub: Sequence[float] = (2.0, 2.0, 1.0)
    multi_alpha: float = 0.5
    overshoot_limit: Optional[float] = None   # e.g. 15.0 (%) -> penalised if exceeded
    penalty: float = 1e3


def itae_cost(gains, plants, fw: Firmware, T: float, sp: float, alpha: float,
              overshoot_limit=None, penalty=1e3):
    vals = []
    for pl in plants:
        r = simulate(pl, gains, fw, T=T, setpoint=sp)
        m = step_metrics(r.t, r.y, sp)
        J = m["itae"]
        if overshoot_limit is not None and m["overshoot"] > overshoot_limit:
            J += penalty * (m["overshoot"] - overshoot_limit)
        if not np.isfinite(J):
            J = 1e10
        vals.append(J)
    vals = np.asarray(vals)
    if len(vals) == 1:
        return float(vals[0])
    return float(vals.mean() + alpha * vals.std(ddof=1))   # MATLAB std() is the sample SD


@dataclass
class GAResult:
    gains: List[float]
    cost: float
    fitness: float
    history_fitness: List[float]
    history_cost: List[float]
    seed: int
    config: dict
    models: List[str]
    wall_time_s: float


def run_ga(plants, fw: Firmware, cfg: GAConfig, seed: int, T: float = 2.0, sp: float = 500.0,
           verbose: bool = False) -> GAResult:
    rng = np.random.default_rng(seed)
    lb = np.asarray(cfg.lb, float); ub = np.asarray(cfg.ub, float)
    n, g = cfg.population, 3
    pop = rng.random((n, g)) * (ub - lb) + lb
    best_hist, cost_hist = [], []
    best_ind, best_J = None, math.inf
    t0 = time.time()
    cost = lambda x: itae_cost(x, plants, fw, T, sp, cfg.multi_alpha, cfg.overshoot_limit, cfg.penalty)
    for gen in range(cfg.generations):
        J = np.array([cost(ind) for ind in pop])
        i = int(np.argmin(J))
        gen_best, gen_J = pop[i].copy(), float(J[i])
        if gen_J < best_J:
            best_J, best_ind = gen_J, gen_best
        fit_plot = 1.0 / (best_J + 1e-5)
        best_hist.append(fit_plot); cost_hist.append(best_J)
        if verbose:
            print(f"gen {gen+1:3d}  J={best_J:.4f}  fitness={fit_plot:.4f}  K={np.round(best_ind,4)}")
        # roulette wheel on 1/J
        inv = 1.0 / (J + 1e-10)
        cum = np.cumsum(inv / inv.sum())
        new = pop[np.searchsorted(cum, rng.random(n), side="left").clip(0, n - 1)].copy()
        # arithmetic crossover on pairs (0,1), (2,3), ...
        for a in range(0, n - 1, 2):
            if rng.random() < cfg.crossover_prob:
                al = rng.random()
                p1, p2 = new[a].copy(), new[a + 1].copy()
                new[a] = al * p1 + (1 - al) * p2
                new[a + 1] = al * p2 + (1 - al) * p1
        # random-reset mutation
        mask = rng.random((n, g)) < cfg.mutation_prob
        new[mask] = (lb + rng.random((n, g)) * (ub - lb))[mask]
        # elitism (as in the thesis code: generation best into slot 0)
        new[0] = gen_best
        pop = new
    return GAResult(gains=[float(x) for x in best_ind], cost=best_J, fitness=1.0 / (best_J + 1e-5),
                    history_fitness=best_hist, history_cost=cost_hist, seed=seed,
                    config={k: (list(v) if isinstance(v, (tuple, np.ndarray)) else v) for k, v in asdict(cfg).items()},
                    models=[getattr(p, "name", "plant") for p in plants], wall_time_s=time.time() - t0)


def append_registry(path: str, entry: dict):
    """Append one tuning result to a JSON list - the provenance record that the
    thesis lacked.  Each entry gets an id like GA-MULTI-g100-pc0.8-pm0.2-s07."""
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    data = []
    if os.path.exists(path):
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)
    data = [d for d in data if d.get("id") != entry["id"]]
    data.append(entry)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=1)


def seed_job(args):
    """Picklable worker for multiprocessing on Windows: (plant dicts, firmware dict, GAConfig kwargs, seed, T, sp)."""
    from .fwsim import plant_from_dict
    plants_d, fw_d, cfg_kw, seed, T, sp = args
    plants = [plant_from_dict(p) for p in plants_d]
    return run_ga(plants, Firmware.from_dict(fw_d), GAConfig(**cfg_kw), seed, T=T, sp=sp)
