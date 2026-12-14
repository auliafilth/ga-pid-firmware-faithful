"""
identify_plant.py - Fit PWM->RPM models from identification logs and store them
in config/plant_config.yaml (identified_models).

  python identify_plant.py data/ident_no_load_*.csv data/ident_light_100g_*.csv data/ident_heavy_300g_*.csv
  python identify_plant.py --closed-loop data/pid_no_load_THESIS-MULTI_r1_*.csv     # old-style logs

The load name is taken from the #TAG line (or from the file name).  A figure
figures/identification_<load>.png shows measured vs. simulated speed.
"""
import argparse
import glob
import os

import numpy as np

from gapid import ROOT, load_config, save_config
from gapid.fwsim import Firmware
from gapid.identify import fit_closed_loop, fit_open_loop
from gapid.io import read_log
from gapid.plotting import plot_identification


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="+")
    ap.add_argument("--closed-loop", action="store_true", help="logs are closed-loop runs with #GAINS header")
    ap.add_argument("--no-save", action="store_true")
    args = ap.parse_args()
    cfg = load_config()
    fw = Firmware.from_dict(cfg["firmware"])
    files = [f for pat in args.files for f in glob.glob(pat)]
    models = {m["name"]: m for m in cfg.get("identified_models", []) or []}
    for path in files:
        meta, d = read_log(path)
        name = meta.get("TAG") or next((n["name"] for n in cfg["loads"] if n["name"] in os.path.basename(path)), "plant")
        if args.closed_loop:
            gains = meta.get("gains")
            if gains is None:
                raise SystemExit(f"{path}: no #GAINS header; closed-loop identification needs the gains")
            m, yhat = fit_closed_loop(d["t_s"], d["rpm_filt"], gains, fw, sp=float(np.median(d["setpoint"])), name=name)
            u = None
        else:
            m, yhat = fit_open_loop(d["t_s"], d["pwm"], d["rpm_filt"], fw, name=name)
            u = d["pwm"]
        m["file"] = os.path.basename(path)
        print(f"{name:12s} K={m['K']:.3f} RPM/PWM  tau={m['tau']*1000:.1f} ms  L={m['L']*1000:.1f} ms  "
              f"u0={m['u0']:.1f}  fit={m['fit_percent']:.1f} %  RMSE={m['rmse_rpm']:.1f} RPM")
        plot_identification(d["t_s"], d["rpm_filt"], yhat, u, name,
                            os.path.join(ROOT, "figures", f"identification_{name}.png"), m)
        models[name] = m
    if not args.no_save:
        cfg["identified_models"] = list(models.values())
        save_config(cfg)
        print("models written to config/plant_config.yaml")


if __name__ == "__main__":
    main()
