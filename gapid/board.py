"""
board.py - One interface for the real Arduino (SerialBoard) and a virtual
motor (SimBoard), so the automatic campaign (run_experiment.py) can be
rehearsed on any PC without hardware.

Both boards return the raw lines exactly as the firmware prints them
('#...' header lines and space-separated samples), and both are saved by
save_log() into the same CSV format.
"""
from __future__ import annotations

import math
import os
import shutil
import subprocess
import sys
import time
from typing import Callable, List, Optional, Sequence

import numpy as np

from .fwsim import FOPDT, Firmware, plant_from_dict, simulate

IDENT_LEVELS = [(0, 0.5), (60, 1.5), (100, 1.5), (140, 1.5), (200, 1.5), (255, 1.5), (120, 1.5), (0, 1.0)]


# --------------------------------------------------------------------------
def save_log(lines: List[str], path: str, extra_header: Optional[dict] = None) -> str:
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    started = False
    n = 0
    with open(path, "w", encoding="utf-8") as f:
        for k, v in (extra_header or {}).items():
            f.write(f"#{k} {v}\n")
        for ln in lines:
            if ln.startswith("#"):
                f.write(ln + "\n")
                if ln.startswith("#BEGIN"):
                    started = True
            elif started:
                f.write(",".join(ln.split()) + "\n")
                n += 1
    if n == 0:
        raise RuntimeError(f"no samples received for {os.path.basename(path)} - check port, sketch and wiring")
    return path


# --------------------------------------------------------------------------
class SerialBoard:
    """Talks to pid_speed.ino / motor_ident.ino over USB serial."""

    def __init__(self, port: str, baud: int = 115200):
        import serial  # pyserial
        self.port = port
        self.s = serial.Serial(port, baud, timeout=0.2)
        self.banner = self._read_banner()

    def _read_banner(self, wait_s: float = 3.5) -> str:
        t0 = time.time(); banner = ""
        while time.time() - t0 < wait_s:      # the Uno resets when the port opens
            ln = self.s.readline().decode(errors="ignore").strip()
            if ln.startswith("#READY"):
                banner = ln
                break
        self.s.reset_input_buffer()
        return banner

    def sketch(self) -> str:
        if "I <tag>" in self.banner:
            return "motor_ident"
        if "G <id>" in self.banner:
            return "pid_speed"
        return "unknown"

    def reopen(self):
        self.s.close(); time.sleep(0.5)
        self.s.open(); self.banner = self._read_banner()

    def close(self):
        try:
            self.s.close()
        except Exception:
            pass

    def _collect(self, timeout_s: float, on_sample: Optional[Callable[[float], None]] = None) -> List[str]:
        lines, t0 = [], time.time()
        while time.time() - t0 < timeout_s:
            ln = self.s.readline().decode(errors="ignore").strip()
            if not ln:
                continue
            lines.append(ln)
            if on_sample and not ln.startswith("#"):
                try:
                    on_sample(float(ln.split()[0]) / 1000.0)
                except ValueError:
                    pass
            if ln.startswith("#END"):
                return lines
        raise TimeoutError("board did not send #END in time")

    def identify(self, tag: str, load: str) -> List[str]:
        self.s.write(f"I {tag}\n".encode())
        return self._collect(timeout_s=30)

    def run_pid(self, gid: str, gains: Sequence[float], sp: float, dur_ms: int, load: str,
                change_times: Sequence[float] = (), cue: Optional[Callable[[int, float], None]] = None) -> List[str]:
        """change_times: seconds at which the operator adds the next load (load-change test).
        A cue is printed ~2 s before, and a mark is sent to the board at the cue time."""
        Kp, Ki, Kd = gains
        self.s.write(f"G {gid} {Kp:.6f} {Ki:.6f} {Kd:.6f} {sp:.1f} {dur_ms}\n".encode())
        pending = list(change_times)
        announced = set()

        def on_sample(t):
            for i, tc in enumerate(pending):
                if i not in announced and t >= tc - 2.0:
                    announced.add(i)
                    if cue: cue(i, tc)
                if t >= tc and ("m", i) not in announced:
                    announced.add(("m", i))
                    self.s.write(b"m\n")
                    print(f"      >>> ADD LOAD {i+1} NOW <<<", flush=True)
        return self._collect(timeout_s=dur_ms / 1000 + 15, on_sample=on_sample)


# --------------------------------------------------------------------------
class SimBoard:
    """Virtual motor + firmware.  'truth' models are hidden from the analysis:
    by default they are the config's identified models perturbed by
    +/-10 % so that identification has something real to do."""

    def __init__(self, cfg: dict, seed: int = 123, speed: float = 0.0, truth: dict | None = None):
        self.fw = Firmware.from_dict(cfg["firmware"])
        self.rng = np.random.default_rng(seed)
        if truth is None:
            base = {m["name"]: m for m in (cfg.get("identified_models") or [])}
            truth = {}
            for ld in cfg["loads"]:
                m = dict(base.get(ld["name"]) or {"type": "FOPDT", "K": 3.6, "tau": 0.02 + 0.3 * ld["mass_kg"], "L": 0.01})
                m = {k: m[k] for k in ("type", "K", "tau", "L") if k in m}
                m["K"] *= self.rng.uniform(0.9, 1.1); m["tau"] *= self.rng.uniform(0.9, 1.1)
                m["u0"] = 8.0          # a small PWM dead zone, as real motors have
                m["name"] = ld["name"]
                truth[ld["name"]] = m
        self.truth_dicts = truth
        self.truth = {k: plant_from_dict(v) for k, v in truth.items()}
        self.speed = speed          # 0 = instant; 1 = real time (for demos)
        self.sketch_name = "pid_speed"

    def sketch(self):
        return self.sketch_name

    def close(self):
        pass

    def _wait(self, T):
        if self.speed > 0:
            time.sleep(T * self.speed)

    def identify(self, tag: str, load: str) -> List[str]:
        edges = np.cumsum([0] + [h for _, h in IDENT_LEVELS])
        upwm = lambda t: IDENT_LEVELS[min(np.searchsorted(edges, t, side="right") - 1, len(IDENT_LEVELS) - 1)][0]
        r = simulate(self.truth[load], (0, 0, 0), self.fw, T=float(edges[-1]), setpoint=0, open_loop_pwm=upwm,
                     noise_rpm=3.0, seed=int(self.rng.integers(1e9)))
        self._wait(edges[-1])
        lines = [f"#TAG {tag}", f"#EDGES {self.fw.edges_per_pulse}", "#COLUMNS t_ms pwm rpm_filt rpm_raw", "#BEGIN"]
        lines += [f"{int(round(t*1000))} {int(u)} {y:.2f} {yr:.2f}" for t, u, y, yr in zip(r.t, r.pwm, r.y, r.y_raw)]
        return lines + ["#END"]

    def run_pid(self, gid, gains, sp, dur_ms, load, change_times=(), cue=None) -> List[str]:
        T = dur_ms / 1000.0
        if load == "change":
            seq = ["no_load", "light_100g", "heavy_300g"]
            plants = [self.truth[n] for n in seq]
            y = self._run_switching(gains, sp, T, plants, list(change_times))
            t, yf, yr, pwm, mark = y
        else:
            r = simulate(self.truth[load], gains, self.fw, T=T, setpoint=sp, noise_rpm=2.0,
                         seed=int(self.rng.integers(1e9)))
            t, yf, yr, pwm = r.t, r.y, r.y_raw, r.pwm
            mark = np.zeros_like(t)
        self._wait(T)
        lines = [f"#ID {gid}", f"#GAINS {gains[0]:.4f} {gains[1]:.4f} {gains[2]:.4f}", f"#SP {sp:.1f}",
                 f"#EDGES {self.fw.edges_per_pulse}", "#COLUMNS t_ms setpoint rpm_filt rpm_raw pwm mark", "#BEGIN"]
        lines += [f"{int(round(a*1000))} {sp:.1f} {b:.2f} {c:.2f} {int(d)} {int(e)}" for a, b, c, d, e in zip(t, yf, yr, pwm, mark)]
        return lines + ["#END"]

    def _run_switching(self, gains, sp, T, plants, change_times):
        """Firmware loop where the plant changes at change_times (load added)."""
        fw = self.fw; Kp, Ki, Kd = gains
        h = fw.dt / fw.substeps; n = int(round(T / fw.dt)) + 1; cpr = fw.counts_per_output_rev
        w = pos = last = filt = I = le = 0.0
        u = 0.0
        out = []
        idx = 0
        cur = -1
        st = None
        for k in range(n):
            tk = k * fw.dt
            mark = 0
            while idx < len(change_times) and tk >= change_times[idx]:
                idx += 1; mark = 1
            cnt = math.floor(pos); raw = (cnt - last) * 60 / cpr / fw.dt if k else 0.0; last = cnt
            raw += self.rng.normal(0, 2.0) if k else 0.0
            filt = fw.filter_alpha * raw + (1 - fw.filter_alpha) * filt
            e = sp - filt; I = min(max(I + e * fw.dt, -fw.integral_max), fw.integral_max)
            der = (e - le) / fw.dt; le = e
            u = float(min(max(int(Kp * e + Ki * I + Kd * der), 0), fw.pwm_max))
            out.append((tk, filt, raw, u, mark))
            # a load change keeps the current speed: the new plant starts from w
            j = min(idx, len(plants) - 1)
            if j != cur:
                st = plants[j].make_stepper(h, w0=w, u0_hist=u); cur = j
            for _ in range(fw.substeps):
                w = st(u)
                pos += w / 60.0 * cpr * h
        a = np.array(out)
        return a[:, 0], a[:, 1], a[:, 2], a[:, 3], a[:, 4]


# --------------------------------------------------------------------------
def find_arduino_port() -> Optional[str]:
    try:
        from serial.tools import list_ports
    except ImportError:
        return None
    cands = []
    for p in list_ports.comports():
        d = f"{p.description} {p.manufacturer or ''} {p.hwid}".lower()
        if any(s in d for s in ("arduino", "ch340", "usb-serial", "2341:", "1a86:")):
            cands.append(p.device)
    return cands[0] if len(cands) == 1 else None


def arduino_cli() -> Optional[str]:
    exe = shutil.which("arduino-cli")
    if exe:
        return exe
    for cand in (r"C:\Program Files\Arduino CLI\arduino-cli.exe",
                 os.path.expandvars(r"%LOCALAPPDATA%\Programs\arduino-cli\arduino-cli.exe")):
        if os.path.exists(cand):
            return cand
    return None


def flash(sketch_dir: str, port: str, fqbn: str = "arduino:avr:uno") -> bool:
    """Compile and upload with arduino-cli. Returns False if arduino-cli is missing or fails."""
    exe = arduino_cli()
    if not exe:
        return False
    for args in (["compile", "--fqbn", fqbn, sketch_dir], ["upload", "-p", port, "--fqbn", fqbn, sketch_dir]):
        print("   $ arduino-cli " + " ".join(args))
        r = subprocess.run([exe] + args, capture_output=True, text=True)
        if r.returncode != 0:
            print(r.stdout[-1500:], r.stderr[-1500:], sep="\n")
            return False
    return True
