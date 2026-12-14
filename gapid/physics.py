"""
physics.py - One consistent physical model of the DC motor (fix for problem 1).

Problem 1 in the review: the thesis text, the thesis equations and the MATLAB
code described three different plants:
  * text/Table 4.3 : load inertia +1e-4 and +3e-4 kg m^2 (J = m r^2)
  * MATLAB code    : load inertia +3e-4 and +6e-4 kg m^2
  * Eq. (3.1)      : G = Kt / (J L s^2 + (R J + B L) s + (R B + Kt Kb))   (with back-EMF)
  * MATLAB code    : G = K / ((J s + B)(L s + R))                         (NO back-EMF)
and the GA search bounds were [0,10]x[0,5]x[0,2] in the text but [0,2]x[0,2]x[0,1]
in the code.

This module is the single source of truth: every number comes from
config/plant_config.yaml, and `report()` prints the transfer functions, the
load inertias and a sanity check (the top speed the model can reach at the
supply voltage), which you can paste into the paper.

Physical-model caveat that the paper now states explicitly:
  With the parameter set used in the thesis (taken from a public repository,
  not measured on this motor), the model's steady-state speed at 12 V is only
  ~194 RPM, yet the real motor reaches 500 RPM with PWM < 255.  The physical
  model is therefore kept only for the *simulation-level* study; the gains that
  go to the hardware are tuned on the identified PWM->RPM model (identify.py).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List

import numpy as np

RPM_PER_RADS = 60.0 / (2.0 * math.pi)


@dataclass
class MotorParams:
    Ra: float      # armature resistance [ohm]
    La: float      # armature inductance [H]
    Kt: float      # torque constant [N m / A]
    Kb: float      # back-EMF constant [V s / rad]
    Jm: float      # rotor (+gearbox) inertia referred to the speed-measurement shaft [kg m^2]
    Bm: float      # viscous friction [N m s / rad]
    V_supply: float = 12.0
    pwm_max: int = 255


def load_inertia(mass_kg: float, radius_m: float, shape: str = "disc", inner_radius_m: float = 0.0) -> float:
    """Inertia of the wheel used as load about its own axis.

    shape = 'disc' : solid uniform disc            J = 1/2 m r^2
            'ring' : thin ring (all mass at r)     J = m r^2       (what the thesis used)
            'annulus': thick ring between r_i and r J = 1/2 m (r^2 + r_i^2)
    Measure the real wheel and pick the matching shape; if unsure, use the
    bifilar-pendulum or run-down test described in README.md.
    """
    if shape == "disc":
        return 0.5 * mass_kg * radius_m ** 2
    if shape == "ring":
        return mass_kg * radius_m ** 2
    if shape == "annulus":
        return 0.5 * mass_kg * (radius_m ** 2 + inner_radius_m ** 2)
    raise ValueError(shape)


def tf_coeffs(p: MotorParams, J_extra: float = 0.0, with_back_emf: bool = True):
    """Voltage [V] -> speed [rad/s] transfer function num/den (highest power first)."""
    J = p.Jm + J_extra
    num = [p.Kt]
    if with_back_emf:
        den = [J * p.La, p.Ra * J + p.Bm * p.La, p.Ra * p.Bm + p.Kt * p.Kb]
    else:  # the (incorrect) form used in the thesis MATLAB code
        den = [J * p.La, p.Ra * J + p.Bm * p.La, p.Ra * p.Bm]
    return num, den


def dc_gain_rpm_per_volt(p: MotorParams, J_extra=0.0, with_back_emf=True) -> float:
    num, den = tf_coeffs(p, J_extra, with_back_emf)
    return num[0] / den[-1] * RPM_PER_RADS


def to_pwm_rpm_fopdt(p: MotorParams, J_extra=0.0, name="physics") -> Dict[str, float]:
    """Approximate the 2nd-order physical model by its dominant (mechanical) pole
    and express it in firmware units (PWM count -> RPM) so it can be fed to
    fwsim.simulate() for a like-for-like comparison with the identified model."""
    num, den = tf_coeffs(p, J_extra, True)
    poles = np.roots(den)
    tau = -1.0 / max(poles.real)              # slowest pole
    K = dc_gain_rpm_per_volt(p, J_extra) * p.V_supply / p.pwm_max
    return {"type": "FOPDT", "K": float(K), "tau": float(tau), "L": 0.0, "name": name}


def gains_sim_to_firmware(Kp: float, Ki: float, Kd: float, p: MotorParams):
    """Convert PID gains designed for (error in rad/s -> voltage) into the
    firmware's (error in RPM -> PWM count) units.  Each gain is multiplied by
    (pwm_max / V_supply) * (2 pi / 60).  For 12 V / 255 this factor is 2.2253:
    the thesis typed the simulation gains directly into the Arduino, i.e. used
    gains 2.2 x smaller than the ones that had been optimised."""
    s = (p.pwm_max / p.V_supply) * (2.0 * math.pi / 60.0)
    return Kp * s, Ki * s, Kd * s, s


def report(p: MotorParams, loads: List[dict]) -> str:
    lines = []
    s = gains_sim_to_firmware(1, 1, 1, p)[3]
    lines.append(f"Unit-conversion factor (V,rad/s) -> (PWM,RPM): {s:.4f}")
    for ld in loads:
        Jx = load_inertia(ld["mass_kg"], ld["radius_m"], ld.get("shape", "disc"), ld.get("inner_radius_m", 0.0)) \
            if ld["mass_kg"] > 0 else 0.0
        num, den = tf_coeffs(p, Jx)
        poles = np.roots(den)
        g = dc_gain_rpm_per_volt(p, Jx)
        lines.append(
            f"[{ld['name']}] J_load={Jx:.3e} kg m^2 | G(s)={num[0]:.4g}/({den[0]:.4e}s^2+{den[1]:.4e}s+{den[2]:.4f}) "
            f"| poles={np.round(poles,2)} | DC gain={g:.2f} RPM/V | top speed at {p.V_supply} V = {g*p.V_supply:.1f} RPM")
    g_noemf = dc_gain_rpm_per_volt(p, 0, with_back_emf=False)
    lines.append(f"(For reference, the thesis code's model without back-EMF gives {g_noemf*p.V_supply:.0f} RPM at "
                 f"{p.V_supply} V - physically impossible for this motor.)")
    return "\n".join(lines)
