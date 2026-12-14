# ga-pid-firmware-faithful

Code, Arduino firmware and data for the article

> **A. Rahman, Vishal, A. Mufti, and F. Heltha**, "Closing the Simulation-to-Hardware Gap in Genetic-Algorithm PID Tuning of a Low-Cost DC Motor Speed Drive under Load Variation: A Firmware-Faithful Multi-Model Approach," submitted to *International Journal of Control, Automation, and Systems*, 2026.

Department of Electrical and Computer Engineering, Universitas Syiah Kuala, Banda Aceh, Indonesia.
Contact: Aulia Rahman (aurahmn@usk.ac.id). License: MIT (see `LICENSE`).

**Data in this repository**
* `data/pid_no_load_THESIS-MULTI_r1_thesisTable4-5.csv` – archived raw hardware log of the original campaign (multi-model gains, no load).
* `data/thesis_digitised/` – step and load-change responses of the original campaign, digitised from the logged-response figures (mean deviation 1.1 RPM from the raw log above).
* `results/` – multi-seed GA reproduction of the original design (`thesis_ga_seeds.json`), re-tuning on the firmware-faithful simulator (`proposed_ga_prelim.json`), preliminary per-load models and predicted metrics.

---

# Reproducibility package (Windows step-by-step)

This folder fixes problems 1–3 from the review of the thesis
*"Optimasi Parameter PID Menggunakan Algoritma Genetika Berbasis Multi Transfer Function…"* (Vishal, 2026)
and regenerates every number, table and figure of the journal manuscript.

| Problem | What was wrong | What fixes it here |
|---|---|---|
| 1. Text ≠ code ≠ equations | Text: inertia +1e-4/+3e-4, Eq. 3.1 with back-EMF, bounds [0,10]×[0,5]×[0,2]. Code: +3e-4/+6e-4, **no back-EMF**, bounds [0,2]×[0,2]×[0,1]. The published results come from the **code** version (`reproduce_thesis.py` matches the published fitness 17.324 / 1.1663 exactly). | `config/plant_config.yaml` is the **single source of truth** read by every script and by the paper tables. `check_model.py` prints the consistent model and the sanity checks. |
| 2. Simulation units ≠ Arduino units | GA optimised volts→rad/s gains on a continuous plant; the Arduino uses RPM→PWM counts, 50 ms sampling, 11-PPR one-edge encoder (24.8 RPM per count), IIR filter (τ = 0.224 s), int() truncation, 0–255 clamp. | `gapid/fwsim.py` simulates **the Arduino loop line by line** around a plant identified **in PWM→RPM units** (`motor_ident.ino` + `identify_plant.py`). Gains found by `ga_tune.py` go straight into the Arduino. |
| 3. Which gains produced which log? | Only final gains in the text; single-model gains missing. | Gains recovered from thesis Fig. 4.1/4.7 and stored in the config (`THESIS-SINGLE`, `THESIS-MULTI`). Every GA run is stored in `results/gain_registry.json`; the logger sends a **gain ID** to the board and the board writes it into the **header of every log**. |

---

## ⚡ Fastest way: one automatic program

`run_experiment.py` runs identification → fitting → GA tuning → hardware tests → load-change test → analysis,
asks you only when a hand is needed (mount a wheel, apply a load), and can resume after an interruption.

* `setup_windows.bat`   – one-time setup (venv + packages + self-test)
* `run_simulation.bat`  – full rehearsal with a virtual motor (no hardware)
* `run_hardware.bat`    – the real experiment (`run_hardware.bat COM5`)
* `analyze_only.bat`    – re-run the analysis of a campaign

Step-by-step guide in Indonesian: **PANDUAN_WINDOWS.md**. The manual steps below do the same thing one script at a time.

---

## 0. What you need

* Windows 10/11 PC (your RTX 6000 PC is fine; no GPU needed)
* Arduino IDE 2.x — https://www.arduino.cc/en/software
* Python 3.10–3.12 — https://www.python.org/downloads/ (**tick "Add python.exe to PATH"** during install)
* The test bench: Arduino Uno, L298N, JGA25-370 motor with encoder, 12 V supply, 100 g and 300 g wheels, kitchen scale, caliper

## 1. Install the Python tools (once)

1. Unzip this folder, e.g. to `C:\gapid_repro`.
2. Open **PowerShell** (Start menu → type `powershell` → Enter).
3. Run, one line at a time:
   ```powershell
   cd C:\gapid_repro
   python -m venv .venv
   .\.venv\Scripts\Activate.ps1
   pip install -r requirements.txt
   python selftest.py
   ```
   *If PowerShell refuses to run `Activate.ps1`, first run*
   `Set-ExecutionPolicy -Scope CurrentUser RemoteSigned` *and answer `Y`.*
4. You should see `SELFTEST PASSED`. (Next time, just run `cd C:\gapid_repro` and `.\.venv\Scripts\Activate.ps1`.)

## 2. Check the model consistency (problem 1) — 1 second

```powershell
python check_model.py
python reproduce_thesis.py --seeds 20      # ~5–10 min: re-runs the thesis GA 20× per setting
```
`check_model.py` shows that the thesis parameters give a top speed of only 194 RPM at 12 V (with back-EMF) or 7759 RPM (code version, no back-EMF) — neither is your motor — and converts the flashed gains between unit systems (factor 2.2253).

**Edit `config/plant_config.yaml` → `loads:`** with the real wheel mass/radius and shape (`disc` for a solid wheel).
Check the gearbox ratio printed on the motor (the sketch assumes 4.4).

## 3. Identify the motor in Arduino units (problem 2) — about 15 min

1. Open `firmware/motor_ident/motor_ident.ino` in the Arduino IDE → select **Board: Arduino Uno** and the **Port** (e.g. COM5) → **Upload**.
   Close the Serial Monitor afterwards (only one program can use the port).
2. Find the port name: `python log_serial.py --list`
3. Run one staircase per load (mount the wheel before each run; ~11 s each):
   ```powershell
   python log_serial.py --port COM5 ident --tag no_load
   python log_serial.py --port COM5 ident --tag light_100g
   python log_serial.py --port COM5 ident --tag heavy_300g
   ```
   Repeat each 2–3 times if you can.
4. Fit the models (this overwrites the *preliminary* models in the config):
   ```powershell
   python identify_plant.py data\ident_*.csv
   ```
   Look at `figures\identification_*.png`: the dashed model line should follow the measured speed (fit > 85 %).

## 4. Tune with the GA on the firmware-faithful simulator — a few minutes

```powershell
python ga_tune.py --mode single --seeds 20
python ga_tune.py --mode multi  --seeds 20
python ga_tune.py --mode multi  --seeds 20 --sensitivity   # optional: GA settings study
```
The best runs are stored as `GA-SINGLE-ID-base-best` and `GA-MULTI-ID-base-best` in `results\gain_registry.json`.

## 5. Hardware experiments with provenance (problem 3) — about 1 hour

1. Upload `firmware/pid_speed/pid_speed.ino` (keep `#define EDGES 1` to match the thesis; `4` needs channel A on pin D3).
2. For each load (mount the wheel first), run **5 repetitions of each gain set**:
   ```powershell
   python log_serial.py --port COM5 pid --gain-id THESIS-SINGLE        --load no_load --repeat 5
   python log_serial.py --port COM5 pid --gain-id THESIS-MULTI         --load no_load --repeat 5
   python log_serial.py --port COM5 pid --gain-id GA-SINGLE-ID-base-best --load no_load --repeat 5
   python log_serial.py --port COM5 pid --gain-id GA-MULTI-ID-base-best  --load no_load --repeat 5
   ```
   …then the same with `--load light_100g` and `--load heavy_300g`.
3. Load-change test (6 s; press **Enter** in the PowerShell window at the moment you add each wheel):
   ```powershell
   python log_serial.py --port COM5 pid --gain-id GA-MULTI-ID-base-best --load change --marks --repeat 5
   ```

## 6. Tables and figures for the paper

```powershell
python evaluate.py data\pid_*.csv
```
creates `results\hardware_metrics.csv`, `paper\tables\tab_hardware.tex` (mean ± SD) and English 600-dpi figures in `figures\` (`step_<load>.png`, `sim_vs_hw_<load>_<gain>.png`, also as vector PDF). Copy `tab_hardware.tex` and the figures into the Overleaf project and replace the red `[...]` placeholders in Section 5.5.

**Old thesis logs:** if Vishal still has the `.txt` logs from the thesis (time, setpoint, speed), put them in `data\` named like `pid_no_load_THESIS-MULTI_r1_old.csv` and run `evaluate.py` on them to get English versions of thesis Figs. 4.20–4.24.

## Folder map

```
config/plant_config.yaml   single source of truth (hardware, firmware, loads, models, GA, gain registry)
firmware/motor_ident/      open-loop identification sketch
firmware/pid_speed/        PID sketch (thesis loop + gain-ID header + PWM logging + optional quadrature)
gapid/fwsim.py             firmware-faithful simulator + metric definitions (stepinfo-style, ITAE in RPM·s²)
gapid/physics.py           consistent physical model, inertia formulas, unit conversion
gapid/identify.py          open-loop and closed-loop identification
gapid/ga.py                GA with the thesis operators, seeds, registry
gapid/thesis_repro.py      exact reproduction of the thesis Simulink optimisation
log_serial.py / identify_plant.py / ga_tune.py / evaluate.py / check_model.py / reproduce_thesis.py / selftest.py
```

All units: speed in RPM at the gearbox output, control in PWM counts 0–255, time in s, ITAE in RPM·s².
