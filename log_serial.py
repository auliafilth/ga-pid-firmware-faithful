"""
log_serial.py - Run one experiment on the Arduino and save the log as CSV.

Examples (Windows PowerShell, inside the repro folder):

  # list serial ports
  python log_serial.py --list

  # open-loop identification run (motor_ident.ino must be flashed)
  python log_serial.py --port COM5 ident --tag no_load
  python log_serial.py --port COM5 ident --tag light_100g
  python log_serial.py --port COM5 ident --tag heavy_300g

  # closed-loop run with a gain set from config/plant_config.yaml or results/gain_registry.json
  python log_serial.py --port COM5 pid --gain-id THESIS-MULTI --load no_load --repeat 5

  # load-change test: press Enter in this window each time you add a load
  python log_serial.py --port COM5 pid --gain-id GA-MULTI-ID-best --load change --duration 6000 --marks

Files go to data/<kind>_<load>_<gainid>_<timestamp>.csv with the board's
header lines kept as comments, so every file records which gains produced it.
"""
import argparse
import datetime as dt
import json
import os
import sys
import threading
import time

from gapid import ROOT, load_config


def find_gains(gain_id: str):
    cfg = load_config()
    for g in cfg.get("gain_registry", []):
        if g["id"] == gain_id:
            return g["Kp"], g["Ki"], g["Kd"]
    reg = os.path.join(ROOT, "results", "gain_registry.json")
    if os.path.exists(reg):
        for g in json.load(open(reg, encoding="utf-8")):
            if g["id"] == gain_id:
                return tuple(g["gains"])
    sys.exit(f"gain id '{gain_id}' not found in config/plant_config.yaml or results/gain_registry.json")


def open_port(port, baud=115200):
    import serial  # pyserial
    s = serial.Serial(port, baud, timeout=0.2)
    time.sleep(2.5)          # the Uno resets when the port opens
    s.reset_input_buffer()
    return s


def read_until_end(s, out_path, marks=False, timeout_s=60):
    lines, started = [], False
    stop = {"flag": False}
    if marks:
        def ask():
            print("Press Enter to insert a LOAD MARK (Ctrl+C to stop).")
            while not stop["flag"]:
                try:
                    input()
                    s.write(b"m\n")
                    print("  mark sent")
                except EOFError:
                    return
        threading.Thread(target=ask, daemon=True).start()
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        raw = s.readline().decode(errors="ignore").strip()
        if not raw:
            continue
        lines.append(raw)
        if raw.startswith("#BEGIN"):
            started = True
        if raw.startswith("#END"):
            break
    stop["flag"] = True
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, "w", encoding="utf-8") as f:
        for ln in lines:
            if ln.startswith("#"):
                f.write(ln + "\n")
            elif started:
                f.write(",".join(ln.split()) + "\n")
    print(f"saved {out_path}  ({sum(1 for l in lines if not l.startswith('#'))} samples)")
    if not started:
        print("WARNING: no #BEGIN received - check the port, baud rate and that the right sketch is flashed.")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", help="e.g. COM5 on Windows, /dev/ttyACM0 on Linux")
    ap.add_argument("--list", action="store_true")
    sub = ap.add_subparsers(dest="cmd")
    a = sub.add_parser("ident"); a.add_argument("--tag", required=True)
    b = sub.add_parser("pid")
    b.add_argument("--gain-id", required=True)
    b.add_argument("--load", required=True, help="no_load | light_100g | heavy_300g | change")
    b.add_argument("--setpoint", type=float, default=None)
    b.add_argument("--duration", type=int, default=None, help="ms")
    b.add_argument("--repeat", type=int, default=1)
    b.add_argument("--marks", action="store_true")
    args = ap.parse_args()

    if args.list:
        from serial.tools import list_ports
        for p in list_ports.comports():
            print(p.device, "-", p.description)
        return
    if not args.port or not args.cmd:
        ap.error("give --port and a command (ident or pid)")
    cfg = load_config()
    stamp = lambda: dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    s = open_port(args.port)
    if args.cmd == "ident":
        s.write(f"I {args.tag}\n".encode())
        read_until_end(s, os.path.join(ROOT, "data", f"ident_{args.tag}_{stamp()}.csv"), timeout_s=30)
    else:
        Kp, Ki, Kd = find_gains(args.gain_id)
        sp = args.setpoint or cfg["experiment"]["setpoint_rpm"]
        dur = args.duration or int(1000 * (cfg["experiment"]["load_change_duration_s"] if args.load == "change"
                                            else max(cfg["experiment"]["duration_s"], 3.0)))
        for r in range(args.repeat):
            if r:
                print("waiting 4 s for the motor to stop...")
                time.sleep(4)
            cmd = f"G {args.gain_id} {Kp:.6f} {Ki:.6f} {Kd:.6f} {sp:.1f} {dur}\n"
            s.write(cmd.encode())
            read_until_end(s, os.path.join(ROOT, "data", f"pid_{args.load}_{args.gain_id}_r{r+1}_{stamp()}.csv"),
                           marks=args.marks, timeout_s=dur / 1000 + 15)
    s.close()


if __name__ == "__main__":
    main()
