"""Read the CSV logs written by log_serial.py (and the old thesis .txt logs)."""
import os
import re

import numpy as np


def read_log(path):
    """Return (meta, data) where data is a dict of numpy arrays keyed by column name.

    Works for:
      * new logs  : '#COLUMNS t_ms setpoint rpm_filt rpm_raw pwm mark' + comma rows
      * ident logs: '#COLUMNS t_ms pwm rpm_filt rpm_raw'
      * thesis logs: whitespace rows 'time setpoint speed' with no header
    """
    meta, rows, cols = {}, [], None
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
        for ln in f:
            ln = ln.strip()
            if not ln:
                continue
            if ln.startswith("#"):
                key, _, val = ln[1:].partition(" ")
                meta[key] = val
                if key == "COLUMNS":
                    cols = val.split()
                continue
            parts = re.split(r"[,\s;]+", ln)
            try:
                rows.append([float(p) for p in parts])
            except ValueError:
                continue
    a = np.array(rows, float)
    if cols is None:  # thesis format
        cols = ["t_ms", "setpoint", "rpm_filt"][: a.shape[1]]
    data = {c: a[:, i] for i, c in enumerate(cols) if i < a.shape[1]}
    data["t_s"] = (data["t_ms"] - data["t_ms"][0]) / 1000.0
    if "GAINS" in meta:
        meta["gains"] = [float(x) for x in meta["GAINS"].split()]
    meta["file"] = os.path.basename(path)
    return meta, data
