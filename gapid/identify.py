"""
identify.py - Identify the PWM -> RPM plant in the firmware's own units.

Two modes:

1. Open-loop (recommended, needs `motor_ident.ino`):
   The sketch applies a PWM staircase (e.g. 0 -> 80 -> 140 -> 200 -> 255 -> 120)
   and logs t_ms, pwm, rpm_raw, rpm_filt.  We fit K, tau, L (and a PWM
   dead-zone u0) by simulating the *same* encoder quantisation and filter as
   the firmware and minimising the error on the filtered speed.

2. Closed-loop (works on old logs such as thesis Table 4.5):
   Given a closed-loop log and the gains that produced it, fit the plant by
   simulating the whole loop (fwsim.simulate) and matching the logged speed.

Both return a dict that can be stored in config/plant_config.yaml under
`identified_models`, plus goodness-of-fit numbers for the paper:
NRMSE fit [%] = 100 * (1 - ||y - y_hat|| / ||y - mean(y)||)  (MATLAB `compare` convention).
"""
from __future__ import annotations

from typing import Dict, Optional, Sequence

import numpy as np
from scipy.optimize import least_squares

from .fwsim import FOPDT, Firmware, simulate


def nrmse_fit(y, yhat) -> float:
    y = np.asarray(y, float); yhat = np.asarray(yhat, float)
    return float(100.0 * (1.0 - np.linalg.norm(y - yhat) / np.linalg.norm(y - y.mean())))


def _pwm_fun(t_log, pwm_log):
    t_log = np.asarray(t_log, float); pwm_log = np.asarray(pwm_log, float)
    def f(t):
        i = np.searchsorted(t_log, t + 1e-9, side="right") - 1
        return float(pwm_log[max(i, 0)])
    return f


def fit_open_loop(t_s, pwm, y_filt, fw: Firmware, name="plant", fit_deadzone=True,
                  quantize_in_fit=False) -> Dict:
    """Fit FOPDT(+dead-zone) to an open-loop staircase log."""
    t_s = np.asarray(t_s, float); y = np.asarray(y_filt, float)
    T = float(t_s[-1])
    upwm = _pwm_fun(t_s, pwm)

    def model(p):
        K, tau, L, u0 = p
        pl = FOPDT(K=K, tau=tau, L=L, u0=u0 if fit_deadzone else 0.0)
        r = simulate(pl, (0, 0, 0), fw, T=T, setpoint=0.0, open_loop_pwm=upwm, quantize=quantize_in_fit)
        return np.interp(t_s, r.t, r.y)

    best = None
    for K0 in (2.0, 4.0, 6.0):
        for tau0 in (0.02, 0.08, 0.2):
            x0 = [K0, tau0, 0.01, 10.0 if fit_deadzone else 0.0]
            lo = [0.1, 0.002, 0.0, 0.0]; hi = [50, 2.0, 0.2, 120.0 if fit_deadzone else 1e-9]
            r = least_squares(lambda p: model(p) - y, x0, bounds=(lo, hi))
            if best is None or r.cost < best.cost:
                best = r
    K, tau, L, u0 = best.x
    yhat = model(best.x)
    return {"name": name, "type": "FOPDT", "K": float(K), "tau": float(tau), "L": float(L), "u0": float(u0),
            "fit_percent": nrmse_fit(y, yhat), "rmse_rpm": float(np.sqrt(np.mean((y - yhat) ** 2))),
            "source": "open-loop staircase"}, yhat


def fit_closed_loop(t_s, y, gains: Sequence[float], fw: Firmware, sp: float = 500.0, name="plant") -> Dict:
    """Fit FOPDT to a closed-loop log produced by known gains."""
    t_s = np.asarray(t_s, float); y = np.asarray(y, float)
    T = float(t_s[-1])

    def model(p):
        K, tau, L = p
        r = simulate(FOPDT(K=K, tau=tau, L=L), gains, fw, T=T, setpoint=sp, quantize=False)
        return np.interp(t_s, r.t, r.y)

    best = None
    for K0 in (2.0, 4.0, 8.0):
        for tau0 in (0.02, 0.1, 0.3):
            r = least_squares(lambda p: model(p) - y, [K0, tau0, 0.005], bounds=([0.3, 0.003, 0.0], [30, 2.0, 0.15]))
            if best is None or r.cost < best.cost:
                best = r
    K, tau, L = best.x
    yhat = model(best.x)
    return {"name": name, "type": "FOPDT", "K": float(K), "tau": float(tau), "L": float(L), "u0": 0.0,
            "fit_percent": nrmse_fit(y, yhat), "rmse_rpm": float(np.sqrt(np.mean((y - yhat) ** 2))),
            "source": f"closed-loop, gains={list(gains)}"}, yhat
