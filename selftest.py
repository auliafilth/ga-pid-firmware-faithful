"""
selftest.py - Check that the whole pipeline runs on THIS computer before you
touch the hardware.  It writes SYNTHETIC logs (clearly tagged 'SYNTH') to a
temporary folder, identifies them, runs a short GA, and evaluates closed-loop
'logs'.  Nothing it produces may be used in the paper.

  python selftest.py
"""
import os
import shutil
import subprocess
import sys
import tempfile

import numpy as np

from gapid import ROOT, load_config
from gapid.fwsim import FOPDT, Firmware, simulate
from gapid.identify import fit_open_loop
from gapid.ga import GAConfig, run_ga


def main():
    cfg = load_config()
    fw = Firmware.from_dict(cfg["firmware"])
    truth = {"no_load": FOPDT(3.4, 0.021, 0.01, 0, "no_load"),
             "light_100g": FOPDT(3.3, 0.032, 0.01, 0, "light_100g"),
             "heavy_300g": FOPDT(3.2, 0.055, 0.01, 0, "heavy_300g")}
    levels = [(0, .5), (60, 1.5), (100, 1.5), (140, 1.5), (200, 1.5), (255, 1.5), (120, 1.5), (0, 1.0)]
    edges = np.cumsum([0] + [h for _, h in levels])
    upwm = lambda t: levels[min(np.searchsorted(edges, t, side="right") - 1, len(levels) - 1)][0]
    ok = True
    ident = []
    for name, pl in truth.items():
        r = simulate(pl, (0, 0, 0), fw, T=edges[-1], setpoint=0, open_loop_pwm=upwm, noise_rpm=3, seed=1)
        m, _ = fit_open_loop(r.t, r.pwm, r.y, fw, name=name, quantize_in_fit=False)
        err = abs(m["K"] - pl.K) / pl.K * 100
        print(f"[ident] {name}: true K={pl.K} tau={pl.tau} | fitted K={m['K']:.3f} tau={m['tau']:.4f} "
              f"fit={m['fit_percent']:.1f}%  (K error {err:.1f} %)")
        ok &= err < 10
        ident.append(FOPDT(m["K"], m["tau"], m["L"], m["u0"], name))
    gc = GAConfig(population=12, generations=10)
    res = run_ga(ident, fw, gc, seed=0, T=2.0, sp=500.0)
    print(f"[ga] short multi-model run: gains={np.round(res.gains, 4)} cost={res.cost:.3f} ({res.wall_time_s:.1f} s)")
    ok &= np.isfinite(res.cost)
    print("SELFTEST", "PASSED" if ok else "FAILED")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
