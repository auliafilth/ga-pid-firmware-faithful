"""
thesis_repro.py - Exact reproduction of the thesis' Simulink optimisation.

Reverse-engineered from the thesis code (Lampiran A) and checked against its
published numbers:
  * plant  G(s) = K / ((J s + B)(L s + R))   (the code's form: NO back-EMF term)
  * loads  J = Jm, Jm + 3e-4, Jm + 6e-4      (the code's inertias, not the text's)
  * Simulink PID block, parallel form, derivative filter N = 100 (block default)
  * step reference of 500 (units of the plant output), StopTime = 5 s
  * cost  = ITAE (single) or mean(ITAE) + 0.5 * std(ITAE) (multi), fitness = 1/(J + 1e-5)

With the gains recovered from the thesis figures this gives fitness 17.326
(single; thesis Fig. 4.1: 17.3241) and 1.1663 (multi; thesis Fig. 4.7: 1.1663),
and reproduces thesis Table 4.2 rise/settling/overshoot to the 4th decimal.

The step response is evaluated analytically (partial fractions), so one
evaluation costs ~0.2 ms and multi-seed GA studies take minutes.
"""
import numpy as np
from scipy import signal

K, R, L, B, JM = 0.577, 4.98, 0.0038, 0.00171, 0.0019258
J_CODE = (JM, JM + 3e-4, JM + 6e-4)
J_TEXT = (JM, JM + 1e-4, JM + 3e-4)


def closed_loop(gains, J, N=100.0, with_back_emf=False, Kb=0.577, Kt=0.5766):
    Kp, Ki, Kd = gains
    cn = np.polyadd(np.polyadd(np.polymul([Kp], [1, N, 0]), np.polymul([Ki], [1, N])), [Kd * N, 0, 0])
    cd = [1, N, 0]
    if with_back_emf:
        pn, pd = [Kt], [J * L, R * J + B * L, R * B + Kt * Kb]
    else:
        pn, pd = [K], np.polymul([J, B], [L, R])
    on = np.polymul(cn, pn)
    od = np.polyadd(np.polymul(cd, pd), np.concatenate([np.zeros(len(np.polymul(cd, pd)) - len(on)), on]))
    return on, od


_T = np.linspace(0, 5.0, 5001)


def step_response(gains, J, amp=500.0, t=_T, **kw):
    num, den = closed_loop(gains, J, **kw)
    # Y(s) = amp * num / (den * s)
    r, p, k = signal.residue(amp * np.asarray(num), np.polymul(den, [1, 0]))
    y = np.real(np.sum(r[:, None] * np.exp(np.outer(p, t)), axis=0))
    if len(k):
        y = y + 0.0
    # repeated poles are rare here; fall back to lsim if the result is not finite
    if not np.all(np.isfinite(y)):
        _, y, _ = signal.lsim(signal.TransferFunction(amp * np.asarray(num), den), np.ones_like(t), t)
    return t, y


def itae(gains, J, amp=500.0, **kw):
    t, y = step_response(gains, J, amp, **kw)
    if np.max(np.abs(y)) > 1e6:          # unstable
        return 1e10
    return float(np.trapezoid(t * np.abs(amp - y), t))


def cost(gains, Js=J_CODE, alpha=0.5, **kw):
    v = np.array([itae(gains, J, **kw) for J in Js])
    return float(v[0]) if len(v) == 1 else float(v.mean() + alpha * v.std(ddof=1))


def run_ga(Js, seed, population=30, generations=100, pc=0.8, pm=0.2, lb=(0, 0, 0), ub=(2, 2, 1), alpha=0.5):
    """Same operators as gapid.ga.run_ga / thesis Lampiran A."""
    rng = np.random.default_rng(seed)
    lb = np.asarray(lb, float); ub = np.asarray(ub, float)
    pop = rng.random((population, 3)) * (ub - lb) + lb
    best, bestJ, hist = None, np.inf, []
    for _ in range(generations):
        Jv = np.array([cost(x, Js, alpha) for x in pop])
        i = int(np.argmin(Jv)); gb, gJ = pop[i].copy(), Jv[i]
        if gJ < bestJ:
            best, bestJ = gb, gJ
        hist.append(1.0 / (bestJ + 1e-5))
        inv = 1.0 / (Jv + 1e-10); cum = np.cumsum(inv / inv.sum())
        new = pop[np.searchsorted(cum, rng.random(population)).clip(0, population - 1)].copy()
        for a in range(0, population - 1, 2):
            if rng.random() < pc:
                al = rng.random(); p1, p2 = new[a].copy(), new[a + 1].copy()
                new[a] = al * p1 + (1 - al) * p2; new[a + 1] = al * p2 + (1 - al) * p1
        m = rng.random(new.shape) < pm
        new[m] = (lb + rng.random(new.shape) * (ub - lb))[m]
        new[0] = gb
        pop = new
    return best, bestJ, np.array(hist)


def _job(a):
    tag, Js, kw, seed = a
    b, bj, h = run_ga(Js, seed, **kw)
    return tag, seed, [float(x) for x in b], float(bj), [float(x) for x in h]


SENSITIVITY = {"gen60": dict(generations=60), "gen100": dict(generations=100), "gen150": dict(generations=150),
               "pc0.6": dict(pc=0.6), "pc0.7": dict(pc=0.7), "pm0.1": dict(pm=0.1), "pm0.3": dict(pm=0.3)}


def seed_study(seeds=20, procs=2):
    """Repeat the thesis GA sensitivity study over many seeds (multi-model, code plant),
    plus the single-model baseline.  Returns a list of (tag, seed, gains, cost, fitness_history)."""
    from multiprocessing import Pool
    jobs = [(k, J_CODE, v, s) for k, v in SENSITIVITY.items() for s in range(seeds)] + \
           [("single", (JM,), {}, s) for s in range(seeds)]
    with Pool(procs) as p:
        return p.map(_job, jobs, chunksize=2)
