"""
fwsim.py - Firmware-faithful closed-loop simulation of the Arduino PID speed loop.

Why this file exists (fix for problem 2 in the review):
    The thesis tuned the PID on a continuous-time model whose input is armature
    voltage [V] and whose output is shaft speed [rad/s], with no saturation,
    no sampling, no speed filter and no encoder quantisation.  The same gains
    were then typed into an Arduino loop whose error is in RPM and whose output
    is a PWM duty count 0..255, sampled every 50 ms, filtered by a first-order
    IIR (alpha = 0.2) and clamped.  Those two loops are not the same system, so
    gains that are optimal for one are not optimal (or even comparable) for the
    other.

    This module reproduces, line by line, what `pid_speed.ino` does, and wraps
    it around a plant model expressed in the SAME units the firmware sees
    (input = PWM count, output = output-shaft RPM).  Gains found by the GA on
    this simulator can be pasted into the Arduino without any conversion.

Everything that the firmware does is configurable from config/plant_config.yaml
(section `firmware`), so the simulator and the firmware never drift apart.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Sequence

import numpy as np


# --------------------------------------------------------------------------
# Plant models (input: PWM count 0..255, output: output-shaft speed in RPM)
# --------------------------------------------------------------------------
@dataclass
class FOPDT:
    """First-order plus dead time:  tau * dw/dt = -w + K * u(t - L) - d(t).

    K   : steady-state gain [RPM per PWM count]
    tau : time constant [s]
    L   : input dead time [s]
    u0  : PWM dead-zone (motor does not turn for u < u0); 0 disables it
    name: label used in plots/tables
    """
    K: float
    tau: float
    L: float = 0.0
    u0: float = 0.0
    name: str = "plant"

    def make_stepper(self, h: float, w0: float = 0.0, u0_hist: float = 0.0):
        """Return a closure step(u, d) -> w advancing the plant by h seconds."""
        nd = int(round(self.L / h))
        buf = [u0_hist] * (nd + 1)
        a = math.exp(-h / self.tau)  # exact ZOH discretisation over h
        state = {"w": w0}

        def step(u: float, d: float = 0.0) -> float:
            buf.append(u)
            ud = buf.pop(0)
            ue = 0.0 if ud <= self.u0 else (ud - self.u0) * 255.0 / (255.0 - self.u0) if self.u0 > 0 else ud
            target = self.K * ue - d
            state["w"] = a * state["w"] + (1.0 - a) * target
            if state["w"] < 0.0:      # the driver is unidirectional (PWM 0..255)
                state["w"] = 0.0
            return state["w"]

        return step


@dataclass
class SOPDT:
    """Second-order (two real poles) plus dead time, same units as FOPDT."""
    K: float
    tau1: float
    tau2: float
    L: float = 0.0
    u0: float = 0.0
    name: str = "plant"

    def make_stepper(self, h: float, w0: float = 0.0, u0_hist: float = 0.0):
        nd = int(round(self.L / h))
        buf = [u0_hist] * (nd + 1)
        a1 = math.exp(-h / self.tau1)
        a2 = math.exp(-h / self.tau2)
        st = {"x1": w0, "w": w0}

        def step(u: float, d: float = 0.0) -> float:
            buf.append(u)
            ud = buf.pop(0)
            ue = 0.0 if ud <= self.u0 else (ud - self.u0) * 255.0 / (255.0 - self.u0) if self.u0 > 0 else ud
            st["x1"] = a1 * st["x1"] + (1 - a1) * (self.K * ue - d)
            st["w"] = max(0.0, a2 * st["w"] + (1 - a2) * st["x1"])
            return st["w"]

        return step


def plant_from_dict(d: dict):
    kind = d.get("type", "FOPDT").upper()
    if kind == "FOPDT":
        return FOPDT(K=d["K"], tau=d["tau"], L=d.get("L", 0.0), u0=d.get("u0", 0.0), name=d.get("name", "plant"))
    if kind == "SOPDT":
        return SOPDT(K=d["K"], tau1=d["tau1"], tau2=d["tau2"], L=d.get("L", 0.0), u0=d.get("u0", 0.0),
                     name=d.get("name", "plant"))
    raise ValueError(f"unknown plant type {kind}")


# --------------------------------------------------------------------------
# Firmware settings (mirror of pid_speed.ino)
# --------------------------------------------------------------------------
@dataclass
class Firmware:
    dt: float = 0.05              # DT in the sketch [s]
    ppr: float = 11.0             # encoder pulses per motor revolution (one channel, RISING)
    edges_per_pulse: int = 1      # 1 = RISING on one channel (thesis); 4 = full quadrature
    gear_ratio: float = 4.4       # encoder is on the motor shaft, speed is reported at the output shaft
    filter_alpha: float = 0.2     # filteredSpeed = a*raw + (1-a)*filteredSpeed
    pwm_max: int = 255
    integral_max: float = 1000.0  # anti-windup clamp on the integral state (RPM*s)
    deriv_on_measurement: bool = False  # thesis: derivative on error (False)
    substeps: int = 50            # plant integration steps per control period

    @property
    def counts_per_output_rev(self) -> float:
        return self.ppr * self.edges_per_pulse * self.gear_ratio

    @property
    def rpm_per_count(self) -> float:
        """Speed resolution of one encoder count in one control period."""
        return 60.0 / self.counts_per_output_rev / self.dt

    @staticmethod
    def from_dict(d: dict) -> "Firmware":
        return Firmware(**{k: v for k, v in d.items() if k in Firmware.__dataclass_fields__})


# --------------------------------------------------------------------------
# Closed-loop simulation
# --------------------------------------------------------------------------
@dataclass
class SimResult:
    t: np.ndarray        # control instants [s]
    sp: np.ndarray       # setpoint [RPM]
    y: np.ndarray        # filtered speed, i.e. what the Arduino prints [RPM]
    y_raw: np.ndarray    # unfiltered (quantised) speed [RPM]
    w_true: np.ndarray   # true output-shaft speed at the control instants [RPM]
    pwm: np.ndarray      # applied PWM count


def simulate(plant, gains: Sequence[float], fw: Firmware = Firmware(), T: float = 2.0,
             setpoint: float | Callable[[float], float] = 500.0,
             disturbance: Optional[Callable[[float], float]] = None,
             quantize: bool = True, noise_rpm: float = 0.0, seed: Optional[int] = None,
             open_loop_pwm: Optional[Callable[[float], float]] = None) -> SimResult:
    """Simulate the Arduino loop around `plant`.

    gains        : (Kp, Ki, Kd) exactly as typed into the serial monitor.
    setpoint     : constant RPM or a function of time.
    disturbance  : load torque expressed as an equivalent speed drop [RPM] at
                   steady state, as a function of time (e.g. a step at t=2 s).
    quantize     : reproduce the integer encoder count per period.
    open_loop_pwm: if given, ignore the PID and apply this PWM(t) (used for
                   identification experiments).
    """
    Kp, Ki, Kd = gains
    rng = np.random.default_rng(seed)
    h = fw.dt / fw.substeps
    step = plant.make_stepper(h)
    n = int(round(T / fw.dt)) + 1
    cpr = fw.counts_per_output_rev
    sp_f = setpoint if callable(setpoint) else (lambda _t, s=float(setpoint): s)
    dist = disturbance or (lambda _t: 0.0)

    pos_counts = 0.0   # accumulated encoder counts (real-valued)
    last_cnt = 0.0
    filt = 0.0
    integ = 0.0
    last_e = 0.0
    last_y = 0.0
    w = 0.0
    out = {k: np.zeros(n) for k in ("t", "sp", "y", "y_raw", "w", "pwm")}
    pwm = 0.0
    for k in range(n):
        tk = k * fw.dt
        # --- measurement, exactly as the sketch: delta counts / dt -> RPM ---
        cnt = math.floor(pos_counts) if quantize else pos_counts
        raw = (cnt - last_cnt) * 60.0 / cpr / fw.dt if k > 0 else 0.0
        last_cnt = cnt
        if noise_rpm > 0 and k > 0:
            raw += rng.normal(0.0, noise_rpm)
        filt = fw.filter_alpha * raw + (1.0 - fw.filter_alpha) * filt
        sp = sp_f(tk)
        if open_loop_pwm is not None:
            pwm = float(np.clip(open_loop_pwm(tk), 0, fw.pwm_max))
        else:
            e = sp - filt
            integ = min(max(integ + e * fw.dt, -fw.integral_max), fw.integral_max)
            if fw.deriv_on_measurement:
                der = -(filt - last_y) / fw.dt if k > 0 else 0.0
            else:
                der = (e - last_e) / fw.dt   # first call uses lastError = 0, as in the sketch
            u = Kp * e + Ki * integ + Kd * der
            pwm = float(min(max(int(u), 0), fw.pwm_max))  # (int) truncation then constrain()
            last_e = e
            last_y = filt
        out["t"][k], out["sp"][k], out["y"][k], out["y_raw"][k], out["w"][k], out["pwm"][k] = tk, sp, filt, raw, w, pwm
        # --- plant runs for one control period with the new PWM (zero-order hold) ---
        for _ in range(fw.substeps):
            w = step(pwm, dist(tk))
            pos_counts += w / 60.0 * cpr * h
    return SimResult(out["t"], out["sp"], out["y"], out["y_raw"], out["w"], out["pwm"])


# --------------------------------------------------------------------------
# Performance metrics (identical definitions for simulation and hardware logs)
# --------------------------------------------------------------------------
def step_metrics(t: np.ndarray, y: np.ndarray, sp: float, settle_band: float = 0.02,
                 final_window: float = 0.25) -> Dict[str, float]:
    """Step-response metrics with MATLAB `stepinfo`-style definitions, i.e. relative
    to the final value y_f (here the mean of the last `final_window` seconds,
    which removes most of the encoder-quantisation ripple):

      rise_time     : 10 % -> 90 % of y_f (linear interpolation between samples)
      settling_time : first sample after the last excursion outside +/-2 % of y_f
      overshoot     : (max y - y_f) / y_f * 100
      ess           : |sp - y_f| / sp                      (fraction)
      itae          : trapezoidal integral of t*|sp - y(t)| dt, in RPM s^2

    These reproduce the thesis values for the archived multi-model no-load log
    (overshoot 4.89 %, ITAE 16.4952), so old and new numbers are comparable.
    """
    t = np.asarray(t, float)
    y = np.asarray(y, float)
    itae = float(np.trapezoid(t * np.abs(sp - y), t))
    yf = float(np.mean(y[t >= t[-1] - final_window + 1e-9]))

    def first_cross(level):
        idx = np.nonzero(y >= level)[0]
        if len(idx) == 0:
            return math.nan
        i = idx[0]
        if i == 0:
            return float(t[0])
        return float(t[i - 1] + (level - y[i - 1]) * (t[i] - t[i - 1]) / (y[i] - y[i - 1]))

    tr = first_cross(0.9 * yf) - first_cross(0.1 * yf)
    out_band = np.nonzero(np.abs(y - yf) > settle_band * abs(yf))[0]
    if len(out_band) == 0:
        ts = float(t[0])
    elif out_band[-1] + 1 < len(t):
        ts = float(t[out_band[-1] + 1])
    else:
        ts = math.nan
    os_pct = max(0.0, (float(np.max(y)) - yf) / yf * 100.0) if yf > 0 else math.nan
    ess = abs(sp - yf) / sp
    return {"rise_time": tr, "settling_time": ts, "overshoot": os_pct, "ess": ess, "itae": itae, "y_final": yf}


def load_change_metrics(t, y, sp, t_change: Sequence[float], window: float = 1.0) -> Dict[str, float]:
    """Metrics for the in-operation load change test: speed dip and recovery
    time (back inside +/-2 %) after each change, plus whole-record ITAE."""
    t = np.asarray(t, float); y = np.asarray(y, float)
    res = {"itae": float(np.trapezoid(t * np.abs(sp - y), t)),
           "overshoot": max(0.0, (float(np.max(y)) - sp) / sp * 100.0)}
    for i, tc in enumerate(t_change, 1):
        m = (t >= tc) & (t <= tc + window)
        if not np.any(m):
            continue
        yy, tt = y[m], t[m]
        res[f"dip{i}_pct"] = max(0.0, (sp - float(np.min(yy))) / sp * 100.0)
        out = np.nonzero(np.abs(sp - yy) > 0.02 * sp)[0]
        res[f"recovery{i}_s"] = float(tt[out[-1]] - tc) if len(out) else 0.0
    return res
