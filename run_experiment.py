"""
run_experiment.py - Run the WHOLE experiment automatically, from identification
to the paper's tables, with prompts for the few things a human must do
(mount a wheel, apply a load step).

Stages (all run by default, in this order):
  1 preflight  check Python packages, config, serial port, arduino-cli
  2 ident      flash motor_ident.ino, run the PWM staircase for every load (R repeats)
  3 fit        fit the PWM->RPM model of every load, save to the campaign config
  4 tune       GA single-model and multi-model on the firmware-faithful simulator (N seeds each)
  5 test       flash pid_speed.ino, run every gain set under every load (R repeats, random order)
  6 change     in-operation load-change test (R repeats per gain set)
  7 analyze    metrics, statistics, prediction check, figures, LaTeX tables, REPORT.md

Everything for one campaign goes to campaigns/<name>/ :
  data/ (raw logs)  figures/  tables/  results/  gain_registry.json
  config_used.yaml  campaign_state.json  REPORT.md  campaign.log

Typical use (Windows PowerShell, venv active):
  python run_experiment.py --simulate --yes            # full rehearsal with a virtual motor, ~2 min
  python run_experiment.py --port COM5                 # real campaign (asks before each manual step)
  python run_experiment.py --port COM5 --resume NAME   # continue an interrupted campaign
  python run_experiment.py --only analyze --resume NAME   # re-run the analysis only
"""
from __future__ import annotations

import argparse
import copy
import datetime as dt
import json
import os
import random
import shutil
import sys
import time
from multiprocessing import Pool

import numpy as np
import yaml

from gapid import ROOT, load_config, save_config
from gapid.board import SerialBoard, SimBoard, find_arduino_port, arduino_cli, flash, save_log
from gapid.fwsim import Firmware
from gapid.ga import GAConfig, append_registry, seed_job
from gapid.identify import fit_open_loop
from gapid.io import read_log
from gapid import plotting as P
from gapid.analysis import analyze_campaign

STAGES = ["preflight", "ident", "fit", "tune", "test", "change", "analyze"]
LOADS = ["no_load", "light_100g", "heavy_300g"]
LOAD_TEXT = {"no_load": "NO load (remove any wheel)", "light_100g": "the 100 g wheel", "heavy_300g": "the 300 g wheel"}


# ----------------------------------------------------------------------- utils
class Campaign:
    def __init__(self, name, args):
        self.dir = os.path.join(ROOT, "campaigns", name)
        self.data = os.path.join(self.dir, "data")
        os.makedirs(self.data, exist_ok=True)
        self.args = args
        self.state_path = os.path.join(self.dir, "campaign_state.json")
        self.state = json.load(open(self.state_path)) if os.path.exists(self.state_path) else {
            "name": name, "created": dt.datetime.now().isoformat(timespec="seconds"), "done_stages": [], "done_runs": [],
            "mode": "simulate" if args.simulate else "hardware"}
        cfgp = os.path.join(self.dir, "config_used.yaml")
        if not os.path.exists(cfgp):
            shutil.copy(os.path.join(ROOT, "config", "plant_config.yaml"), cfgp)
        self.cfg_path = cfgp
        self.logf = open(os.path.join(self.dir, "campaign.log"), "a", encoding="utf-8")

    @property
    def cfg(self):
        return load_config(self.cfg_path)

    def save_cfg(self, cfg):
        save_config(cfg, self.cfg_path)

    def save(self):
        json.dump(self.state, open(self.state_path, "w"), indent=1)

    def log(self, msg):
        line = f"[{dt.datetime.now().strftime('%H:%M:%S')}] {msg}"
        print(line, flush=True)
        self.logf.write(line + "\n"); self.logf.flush()


def ask(camp, msg):
    camp.log("OPERATOR: " + msg)
    if camp.args.yes:
        return
    input(f"\n>>> {msg}\n    Press Enter when ready (Ctrl+C to stop; you can --resume later) ... ")


def banner(title):
    print("\n" + "=" * 70 + f"\n  {title}\n" + "=" * 70, flush=True)


def get_board(camp, want_sketch):
    a = camp.args
    if a.simulate:
        b = SimBoard(camp.cfg, seed=a.sim_seed + len(camp.state["done_runs"]), speed=a.sim_speed,
                     truth=camp.state.get("sim_truth"))
        if "sim_truth" not in camp.state:            # the virtual motor stays the same for the whole campaign
            camp.state["sim_truth"] = b.truth_dicts; camp.save()
        b.sketch_name = want_sketch
        return b
    sketch_dir = os.path.join(ROOT, "firmware", want_sketch)
    if not a.no_flash and arduino_cli():
        camp.log(f"uploading {want_sketch}.ino with arduino-cli to {a.port} ...")
        if not flash(sketch_dir, a.port, a.fqbn):
            camp.log("arduino-cli upload failed - upload manually.")
            ask(camp, f"Open firmware/{want_sketch}/{want_sketch}.ino in the Arduino IDE, Upload it, CLOSE the Serial Monitor")
    else:
        ask(camp, f"Upload firmware/{want_sketch}/{want_sketch}.ino with the Arduino IDE, then CLOSE the Serial Monitor")
    for attempt in range(3):
        b = SerialBoard(a.port)
        if b.sketch() == want_sketch:
            camp.log(f"board on {a.port} runs {want_sketch} ({b.banner})")
            return b
        camp.log(f"board answered '{b.banner or 'nothing'}' - expected {want_sketch}")
        b.close()
        ask(camp, f"Make sure {want_sketch}.ino is uploaded and nothing else uses {a.port}")
    raise SystemExit("could not talk to the board - check USB cable, COM port and sketch")


# ---------------------------------------------------------------------- stages
def st_preflight(camp):
    banner("1/7  Preflight checks")
    import scipy, matplotlib, serial  # noqa: F401  (import errors are the check)
    cfg = camp.cfg
    fw = Firmware.from_dict(cfg["firmware"])
    camp.log(f"firmware model: Ts={fw.dt}s, {fw.counts_per_output_rev:.1f} counts/rev, {fw.rpm_per_count:.1f} RPM/count")
    if camp.args.simulate:
        camp.log("SIMULATION MODE: a virtual motor replaces the hardware. Results are NOT for the paper.")
        return
    if not camp.args.port:
        p = find_arduino_port()
        if not p:
            from serial.tools import list_ports
            print("Serial ports found:"); [print("  ", x.device, "-", x.description) for x in list_ports.comports()]
            raise SystemExit("Give the Arduino port with --port COMx")
        camp.args.port = p
    camp.log(f"Arduino port: {camp.args.port}")
    camp.log("arduino-cli: " + (arduino_cli() or "not found -> you will be asked to upload sketches with the Arduino IDE"))
    for ld in cfg["loads"]:
        camp.log(f"load {ld['name']}: m={ld['mass_kg']} kg, r={ld['radius_m']} m, shape={ld.get('shape','disc')}")
    ask(camp, "Check: 12 V supply ON, motor shaft free to turn, encoder wired to D2 (and D3 for quadrature), wheels at hand")


def st_ident(camp):
    banner("2/7  Open-loop identification")
    b = get_board(camp, "motor_ident")
    R = camp.args.ident_repeats
    try:
        for load in LOADS:
            todo = [r for r in range(R) if f"ident|{load}|{r}" not in camp.state["done_runs"]]
            if not todo: continue
            ask(camp, f"Mount {LOAD_TEXT[load]} on the motor shaft")
            for r in todo:
                camp.log(f"ident {load} repeat {r+1}/{R} (~11 s)")
                lines = b.identify(load, load)
                save_log(lines, os.path.join(camp.data, f"ident_{load}_r{r+1}.csv"), {"MODE": camp.state["mode"]})
                camp.state["done_runs"].append(f"ident|{load}|{r}"); camp.save()
                time.sleep(0 if camp.args.simulate else 3)
    finally:
        b.close()


def st_fit(camp):
    banner("3/7  Fit PWM->RPM models")
    cfg = camp.cfg
    fw = Firmware.from_dict(cfg["firmware"])
    models = []
    for load in LOADS:
        files = sorted(f for f in os.listdir(camp.data) if f.startswith(f"ident_{load}_"))
        if not files:
            camp.log(f"no identification logs for {load} - skipped"); continue
        # concatenate repeats in time so one model fits all of them
        T0, ts, us, ys = 0.0, [], [], []
        for f in files:
            _, d = read_log(os.path.join(camp.data, f))
            ts.append(d["t_s"] + T0); us.append(d["pwm"]); ys.append(d["rpm_filt"]); T0 = ts[-1][-1] + 0.05
        m, yhat = fit_open_loop(np.concatenate(ts), np.concatenate(us), np.concatenate(ys), fw, name=load)
        m["file"] = ",".join(files); m["repeats"] = len(files)
        models.append(m)
        camp.log(f"{load}: K={m['K']:.3f} RPM/PWM tau={m['tau']*1e3:.1f} ms L={m['L']*1e3:.1f} ms u0={m['u0']:.1f} "
                 f"fit={m['fit_percent']:.1f}% (from {len(files)} runs)")
        P.plot_identification(np.concatenate(ts), np.concatenate(ys), yhat, np.concatenate(us), load,
                              os.path.join(camp.dir, "figures", f"identification_{load}.png"), m)
        if m["fit_percent"] < 80:
            camp.log(f"WARNING: fit below 80 % for {load} - check wiring/encoder noise before trusting the model")
    cfg["identified_models"] = models
    camp.save_cfg(cfg)
    if camp.args.update_main_config and not camp.args.simulate:
        main = os.path.join(ROOT, "config", "plant_config.yaml")
        shutil.copy(main, main + f".bak_{dt.datetime.now().strftime('%Y%m%d_%H%M%S')}")
        mc = load_config(main); mc["identified_models"] = models; save_config(mc, main)
        camp.log("identified models also written to config/plant_config.yaml (backup kept)")


def st_tune(camp):
    banner("4/7  GA tuning on the firmware-faithful simulator")
    cfg = camp.cfg; g = cfg["ga"]
    models = cfg.get("identified_models") or []
    if not models:
        raise SystemExit("no identified models - run the 'fit' stage first")
    T, sp = cfg["experiment"]["duration_s"], cfg["experiment"]["setpoint_rpm"]
    kw = dict(population=g["population"], generations=g["generations"], crossover_prob=g["crossover_prob"],
              mutation_prob=g["mutation_prob"], lb=g["bounds_lower"], ub=g["bounds_upper"], multi_alpha=g["multi_alpha"])
    reg = os.path.join(camp.dir, "gain_registry.json")
    for mode, tag in (("single", "CAMP-SINGLE"), ("multi", "CAMP-MULTI")):
        plants = [m for m in models if m["name"] == "no_load"] if mode == "single" else models
        jobs = [(plants, cfg["firmware"], kw, s, T, sp) for s in range(camp.args.seeds)]
        t0 = time.time()
        with Pool(camp.args.procs) as pool:
            res = pool.map(seed_job, jobs)
        best = min(res, key=lambda r: r.cost)
        for r in res:
            append_registry(reg, {"id": f"{tag}-s{r.seed:02d}", "gains": r.gains, "cost": r.cost, "seed": r.seed,
                                  "models": r.models, "config": r.config})
        append_registry(reg, {"id": tag, "gains": best.gains, "cost": best.cost, "seed": best.seed,
                              "models": best.models, "config": best.config})
        np.savetxt(os.path.join(camp.dir, "results", f"convergence_{tag}.csv"),
                   np.array([r.history_cost for r in res]).T, delimiter=",", comments="",
                   header=",".join(f"seed{r.seed}" for r in res))
        c = np.array([r.cost for r in res])
        camp.log(f"{tag}: {len(res)} seeds in {time.time()-t0:.0f} s, cost {c.mean():.3f} ± {c.std(ddof=1):.3f}, "
                 f"best gains {np.round(best.gains, 4).tolist()}")


def gain_sets(camp):
    sets = {g["id"]: (g["Kp"], g["Ki"], g["Kd"]) for g in camp.cfg["gain_registry"] if g["id"].startswith("THESIS")}
    reg = os.path.join(camp.dir, "gain_registry.json")
    if os.path.exists(reg):
        for r in json.load(open(reg)):
            if r["id"] in ("CAMP-SINGLE", "CAMP-MULTI"):
                sets[r["id"]] = tuple(r["gains"])
    for extra in camp.args.extra_gains or []:          # e.g. MY-GAINS:1.0,1.5,0.05
        name, vals = extra.split(":"); sets[name] = tuple(float(x) for x in vals.split(","))
    return sets


def st_test(camp):
    banner("5/7  Closed-loop hardware tests")
    sets = gain_sets(camp)
    camp.log("gain sets: " + ", ".join(f"{k}={np.round(v,4).tolist()}" for k, v in sets.items()))
    b = get_board(camp, "pid_speed")
    sp = camp.cfg["experiment"]["setpoint_rpm"]
    dur = int(1000 * max(camp.cfg["experiment"]["duration_s"], 3.0))
    R = camp.args.repeats
    rng = random.Random(camp.args.order_seed)
    try:
        for load in LOADS:
            plan = [(gid, r) for gid in sets for r in range(R) if f"pid|{load}|{gid}|{r}" not in camp.state["done_runs"]]
            if not plan: continue
            rng.shuffle(plan)                              # random order: drift and warm-up do not favour one set
            ask(camp, f"Mount {LOAD_TEXT[load]} on the motor shaft ({len(plan)} runs, ~{len(plan)*7/60:.0f} min)")
            for i, (gid, r) in enumerate(plan, 1):
                camp.log(f"[{load}] run {i}/{len(plan)}: {gid} repeat {r+1}")
                lines = b.run_pid(gid, sets[gid], sp, dur, load)
                save_log(lines, os.path.join(camp.data, f"pid_{load}_{gid}_r{r+1}.csv"), {"MODE": camp.state["mode"]})
                camp.state["done_runs"].append(f"pid|{load}|{gid}|{r}"); camp.save()
                time.sleep(0 if camp.args.simulate else camp.args.rest)
    finally:
        b.close()


def st_change(camp):
    banner("6/7  In-operation load-change test")
    sets = gain_sets(camp)
    b = get_board(camp, "pid_speed")
    sp = camp.cfg["experiment"]["setpoint_rpm"]
    dur = int(1000 * camp.cfg["experiment"]["load_change_duration_s"])
    times = camp.args.change_times
    R = camp.args.repeats
    try:
        plan = [(gid, r) for gid in sets for r in range(R) if f"change|{gid}|{r}" not in camp.state["done_runs"]]
        random.Random(camp.args.order_seed + 1).shuffle(plan)
        if plan:
            ask(camp, f"Load-change test: start with NO load. During each run the program announces when to "
                      f"apply load step 1 (t={times[0]} s) and load step 2 (t={times[1]} s). {len(plan)} runs.")
        for i, (gid, r) in enumerate(plan, 1):
            if not camp.args.simulate:
                ask(camp, f"Run {i}/{len(plan)} ({gid}): remove all loads, keep the loads ready")
            cue = lambda j, tc: print(f"      ... get ready: load step {j+1} in 2 s", flush=True)
            lines = b.run_pid(gid, sets[gid], sp, dur, "change", change_times=times, cue=cue)
            save_log(lines, os.path.join(camp.data, f"pid_change_{gid}_r{r+1}.csv"), {"MODE": camp.state["mode"]})
            camp.state["done_runs"].append(f"change|{gid}|{r}"); camp.save()
            time.sleep(0 if camp.args.simulate else camp.args.rest)
    finally:
        b.close()


def st_analyze(camp):
    banner("7/7  Analysis")
    notes = [f"Campaign `{camp.state['name']}` ({camp.state['mode']} mode), created {camp.state['created']}.",
             "Metrics: rise time 10-90 %, 2 % settling time and overshoot relative to the final value (mean of the last 0.25 s); "
             "ITAE = trapezoidal integral of t|e| over the first "
             f"{camp.cfg['experiment']['duration_s']} s, in RPM s^2."]
    if camp.state["mode"] == "simulate":
        notes.insert(0, "**SIMULATION REHEARSAL - virtual motor. Do not use these numbers in the paper.**")
    ref = "CAMP-MULTI" if "CAMP-MULTI" in gain_sets(camp) else sorted(gain_sets(camp))[0]
    analyze_campaign(camp.dir, camp.cfg, ref, ga_tags=("CAMP-SINGLE", "CAMP-MULTI"), notes=notes)
    camp.log(f"report: {os.path.join(camp.dir, 'REPORT.md')}")
    if camp.args.copy_to_paper and camp.state["mode"] == "hardware":
        dst = os.path.join(ROOT, "paper")
        for sub in ("tables", "figures"):
            shutil.copytree(os.path.join(camp.dir, sub), os.path.join(dst, sub), dirs_exist_ok=True)
        camp.log(f"tables and figures copied to {dst}")


FUNCS = dict(zip(STAGES, [st_preflight, st_ident, st_fit, st_tune, st_test, st_change, st_analyze]))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="Arduino COM port, e.g. COM5 (auto-detected if only one Arduino is connected)")
    ap.add_argument("--simulate", action="store_true", help="use a virtual motor instead of hardware (rehearsal)")
    ap.add_argument("--yes", action="store_true", help="do not wait for Enter (only sensible with --simulate)")
    ap.add_argument("--name", help="campaign name (default: date_time)")
    ap.add_argument("--resume", metavar="NAME", help="continue campaign NAME, skipping finished runs")
    ap.add_argument("--only", nargs="+", choices=STAGES, help="run only these stages")
    ap.add_argument("--skip", nargs="+", choices=STAGES, default=[], help="skip these stages")
    ap.add_argument("--ident-repeats", type=int, default=3)
    ap.add_argument("--repeats", type=int, default=5, help="hardware repeats per gain set and load")
    ap.add_argument("--seeds", type=int, default=20, help="GA seeds per design")
    ap.add_argument("--procs", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    ap.add_argument("--rest", type=float, default=4.0, help="pause between hardware runs [s]")
    ap.add_argument("--change-times", type=float, nargs=2, default=[2.0, 4.0])
    ap.add_argument("--extra-gains", nargs="*", help="additional gain sets NAME:Kp,Ki,Kd")
    ap.add_argument("--order-seed", type=int, default=2026)
    ap.add_argument("--fqbn", default="arduino:avr:uno")
    ap.add_argument("--no-flash", action="store_true", help="never call arduino-cli; always ask")
    ap.add_argument("--update-main-config", action="store_true", help="also write identified models to config/plant_config.yaml")
    ap.add_argument("--copy-to-paper", action="store_true", help="copy tables/figures into paper/ after analysis")
    ap.add_argument("--sim-seed", type=int, default=123)
    ap.add_argument("--sim-speed", type=float, default=0.0, help="1 = simulate in real time")
    args = ap.parse_args()

    name = args.resume or args.name or (("SIM_" if args.simulate else "HW_") + dt.datetime.now().strftime("%Y%m%d_%H%M"))
    camp = Campaign(name, args)
    if args.only == ["analyze"]:
        args.simulate = camp.state["mode"] == "simulate"
    if args.resume and camp.state["mode"] != ("simulate" if args.simulate else "hardware"):
        raise SystemExit(f"campaign {name} was a {camp.state['mode']} campaign - use the same mode to resume")
    os.makedirs(os.path.join(camp.dir, "results"), exist_ok=True)
    stages = args.only or [s for s in STAGES if s not in args.skip]
    camp.log(f"campaign {name} -> {camp.dir}; stages: {', '.join(stages)}")
    t0 = time.time()
    try:
        for s in stages:
            if s in camp.state["done_stages"] and s not in (args.only or []) and s != "analyze":
                camp.log(f"stage '{s}' already done - skipped (use --only {s} to redo)")
                continue
            FUNCS[s](camp)
            if s not in camp.state["done_stages"]:
                camp.state["done_stages"].append(s)
            camp.save()
    except KeyboardInterrupt:
        camp.save()
        camp.log(f"stopped by user. Continue with:  python run_experiment.py {'--simulate ' if args.simulate else ''}--resume {name}")
        sys.exit(1)
    camp.log(f"finished in {(time.time()-t0)/60:.1f} min. Open {os.path.join(camp.dir, 'REPORT.md')}")


if __name__ == "__main__":
    main()
