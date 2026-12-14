"""
analysis.py - Everything that happens after the data are collected:

  1. per-run metrics (same definitions for hardware and simulation)
  2. mean +/- SD per (load, gain set)
  3. statistics: Kruskal-Wallis across gain sets per load, and pairwise
     Mann-Whitney U tests (exact, two-sided, Holm-corrected) of the reference
     gain set against every other one, with Cliff's delta as effect size
  4. prediction check: firmware-faithful simulation (identified models) and
     the thesis' continuous model vs. measured means (mean absolute error)
  5. figures (English, 600 dpi PNG + PDF) and LaTeX tables for the paper
  6. REPORT.md that ties it all together
"""
from __future__ import annotations

import csv
import glob
import itertools
import json
import os
from collections import defaultdict

import numpy as np
from scipy import stats

from .fwsim import Firmware, plant_from_dict, simulate, step_metrics, load_change_metrics
from .io import read_log
from . import plotting as P

METRICS = ["rise_time", "settling_time", "overshoot", "ess", "itae"]
NICE = {"rise_time": "$t_r$ (s)", "settling_time": "$t_s$ (s)", "overshoot": "OS (\\%)", "ess": "$e_{ss}$",
        "itae": "ITAE (RPM s$^2$)"}
LOAD_NICE = {"no_load": "No load", "light_100g": "100 g", "heavy_300g": "300 g", "change": "Load change"}


def _parse(fname):
    b = os.path.basename(fname)[4:]
    for l in ("no_load", "light_100g", "heavy_300g", "change"):
        if b.startswith(l + "_"):
            return l
    return "unknown"


def cliffs_delta(a, b):
    a = np.asarray(a); b = np.asarray(b)
    gt = sum((x > y) for x in a for y in b); lt = sum((x < y) for x in a for y in b)
    return (gt - lt) / (len(a) * len(b))


def holm(pvals):
    p = np.asarray(pvals, float); n = len(p); order = np.argsort(p); adj = np.empty(n); run = 0
    for r, i in enumerate(order):
        run = max(run, min(1.0, (n - r) * p[i])); adj[i] = run
    return adj


def collect_runs(data_dir, T):
    runs = []
    for f in sorted(glob.glob(os.path.join(data_dir, "pid_*.csv"))):
        meta, d = read_log(f)
        load = _parse(f)
        gid = meta.get("ID", "unknown")
        sp = float(np.median(d["setpoint"]))
        t, y = d["t_s"], d["rpm_filt"]
        if load == "change":
            marks = list(t[d["mark"] > 0]) if "mark" in d else []
            m = load_change_metrics(t, y, sp, marks)
        else:
            marks = []
            sel = t <= T + 1e-9
            m = step_metrics(t[sel], y[sel], sp)
        runs.append({"file": os.path.basename(f), "load": load, "gain_id": gid, "gains": meta.get("gains"),
                     "sp": sp, "t": t, "y": y, "marks": [float(x) for x in marks], **m})
    return runs


def summarize(runs):
    out = {}
    for (load, gid), grp in itertools.groupby(sorted(runs, key=lambda r: (r["load"], r["gain_id"])),
                                              key=lambda r: (r["load"], r["gain_id"])):
        grp = list(grp)
        s = {"n": len(grp), "gains": grp[0]["gains"]}
        for k in set(grp[0]) - {"file", "load", "gain_id", "gains", "sp", "t", "y", "marks"}:
            v = np.array([g[k] for g in grp], float)
            s[k] = (float(np.nanmean(v)), float(np.nanstd(v, ddof=1)) if len(v) > 1 else 0.0)
        out[(load, gid)] = s
    return out


def statistics(runs, reference, metrics=("overshoot", "itae", "settling_time")):
    rows = []
    loads = sorted({r["load"] for r in runs if r["load"] != "change"}) + (["change"] if any(r["load"] == "change" for r in runs) else [])
    for load in loads:
        gids = sorted({r["gain_id"] for r in runs if r["load"] == load})
        for met in metrics:
            groups = {g: [r[met] for r in runs if r["load"] == load and r["gain_id"] == g and met in r and np.isfinite(r[met])]
                      for g in gids}
            groups = {g: v for g, v in groups.items() if len(v) >= 2}
            if len(groups) < 2:
                continue
            H, pk = stats.kruskal(*groups.values()) if len(groups) > 2 else (np.nan, np.nan)
            if reference not in groups:
                continue
            others = [g for g in groups if g != reference]
            ps, rr = [], []
            for g in others:
                U, p = stats.mannwhitneyu(groups[reference], groups[g], alternative="two-sided", method="exact")
                ps.append(p); rr.append((g, U, p, cliffs_delta(groups[reference], groups[g]),
                                         np.median(groups[reference]), np.median(groups[g])))
            for (g, U, p, d, m1, m2), padj in zip(rr, holm(ps)):
                rows.append({"load": load, "metric": met, "reference": reference, "other": g, "U": U, "p": p,
                             "p_holm": padj, "cliffs_delta": d, "median_ref": m1, "median_other": m2,
                             "kruskal_H": H, "kruskal_p": pk})
    return rows


def prediction_check(summary, cfg, T):
    """Firmware-faithful and continuous predictions vs measured means."""
    from . import thesis_repro as tr
    fw = Firmware.from_dict(cfg["firmware"])
    models = {m["name"]: m for m in (cfg.get("identified_models") or [])}
    Jc = {"no_load": tr.JM, "light_100g": tr.JM + 3e-4, "heavy_300g": tr.JM + 6e-4}
    rows = []
    tt = np.linspace(0, T, 2001)
    for (load, gid), s in summary.items():
        if load not in models or not s.get("gains"):
            continue
        g = s["gains"]
        r = simulate(plant_from_dict(models[load]), g, fw, T=T, setpoint=cfg["experiment"]["setpoint_rpm"])
        mf = step_metrics(r.t, r.y, cfg["experiment"]["setpoint_rpm"])
        _, yc = tr.step_response(g, Jc[load], amp=cfg["experiment"]["setpoint_rpm"], t=tt)
        mc = step_metrics(tt, yc, cfg["experiment"]["setpoint_rpm"])
        rows.append({"load": load, "gain_id": gid, "measured_os": s["overshoot"][0], "fw_os": mf["overshoot"],
                     "cont_os": mc["overshoot"], "measured_itae": s["itae"][0], "fw_itae": mf["itae"],
                     "cont_itae": mc["itae"], "measured_tr": s["rise_time"][0], "fw_tr": mf["rise_time"],
                     "cont_tr": mc["rise_time"]})
    return rows


# --------------------------------------------------------------------------
def _w_csv(path, rows):
    if not rows:
        return
    with open(path, "w", newline="", encoding="utf-8") as f:
        keys = list(dict.fromkeys(k for r in rows for k in r))
        w = csv.DictWriter(f, fieldnames=keys, restval=""); w.writeheader()
        for r in rows:
            w.writerow({k: (v if not isinstance(v, (list, np.ndarray)) else json.dumps(list(map(float, v)))) for k, v in r.items()})


def _tex_esc(s):
    return str(s).replace("_", "\\_").replace("%", "\\%")


def write_tables(out_tables, summary, stat_rows, pred_rows, ident_models, ga_rows, ref):
    os.makedirs(out_tables, exist_ok=True)
    # hardware summary
    L = [r"\begin{tabular}{llccccc}", r"\toprule",
         r"Load & Gain set & $n$ & $t_r$ (s) & $t_s$ (s) & OS (\%) & ITAE (RPM s$^2$) \\", r"\midrule"]
    last = None
    for (load, gid), s in sorted(summary.items(), key=lambda kv: (["no_load", "light_100g", "heavy_300g", "change"].index(kv[0][0]) if kv[0][0] in LOAD_NICE else 9, kv[0][1])):
        if load == "change":
            continue
        f = lambda k, p: f"{s[k][0]:.{p}f}$\\pm${s[k][1]:.{p}f}" if k in s else "--"
        L.append(f"{LOAD_NICE.get(load, load) if load != last else ''} & {_tex_esc(gid)} & {s['n']} & {f('rise_time',3)} & "
                 f"{f('settling_time',2)} & {f('overshoot',2)} & {f('itae',2)} \\\\")
        last = load
    L += [r"\bottomrule", r"\end{tabular}"]
    open(os.path.join(out_tables, "tab_hardware.tex"), "w").write("\n".join(L))
    # load change
    lc = [(gid, s) for (load, gid), s in summary.items() if load == "change"]
    if lc:
        L = [r"\begin{tabular}{lcccccc}", r"\toprule",
             r"Gain set & $n$ & OS (\%) & Dip 1 (\%) & Rec.\ 1 (s) & Dip 2 (\%) & ITAE \\", r"\midrule"]
        for gid, s in sorted(lc):
            g = lambda k, p: f"{s[k][0]:.{p}f}$\\pm${s[k][1]:.{p}f}" if k in s else "--"
            L.append(f"{_tex_esc(gid)} & {s['n']} & {g('overshoot',2)} & {g('dip1_pct',2)} & {g('recovery1_s',2)} & "
                     f"{g('dip2_pct',2)} & {g('itae',1)} \\\\")
        L += [r"\bottomrule", r"\end{tabular}"]
        open(os.path.join(out_tables, "tab_loadchange.tex"), "w").write("\n".join(L))
    # statistics
    if stat_rows:
        L = [r"\begin{tabular}{lllccc}", r"\toprule",
             f"Load & Metric & {_tex_esc(ref)} vs. & $p$ (Holm) & Cliff's $\\delta$ & Medians \\\\", r"\midrule"]
        for r in stat_rows:
            L.append(f"{LOAD_NICE.get(r['load'], r['load'])} & {NICE.get(r['metric'], r['metric'])} & {_tex_esc(r['other'])} & "
                     f"{r['p_holm']:.3f} & {r['cliffs_delta']:+.2f} & {r['median_ref']:.3g} / {r['median_other']:.3g} \\\\")
        L += [r"\bottomrule", r"\end{tabular}"]
        open(os.path.join(out_tables, "tab_stats.tex"), "w").write("\n".join(L))
    # prediction check
    if pred_rows:
        L = [r"\begin{tabular}{llcccccc}", r"\toprule",
             r"Load & Gain set & \multicolumn{3}{c}{OS (\%)} & \multicolumn{3}{c}{ITAE (RPM s$^2$)} \\",
             r" & & Meas. & FW-sim & Cont. & Meas. & FW-sim & Cont. \\", r"\midrule"]
        for r in pred_rows:
            L.append(f"{LOAD_NICE.get(r['load'], r['load'])} & {_tex_esc(r['gain_id'])} & {r['measured_os']:.2f} & {r['fw_os']:.2f} & "
                     f"{r['cont_os']:.2f} & {r['measured_itae']:.2f} & {r['fw_itae']:.2f} & {r['cont_itae']:.2f} \\\\")
        mae = lambda a, b: np.mean([abs(r[a] - r[b]) for r in pred_rows])
        L += [r"\midrule", f"\\multicolumn{{2}}{{l}}{{Mean abs.\\ error}} & & {mae('measured_os','fw_os'):.2f} & "
              f"{mae('measured_os','cont_os'):.2f} & & {mae('measured_itae','fw_itae'):.2f} & {mae('measured_itae','cont_itae'):.2f} \\\\",
              r"\bottomrule", r"\end{tabular}"]
        open(os.path.join(out_tables, "tab_predcheck.tex"), "w").write("\n".join(L))
    # identification
    if ident_models:
        L = [r"\begin{tabular}{lcccccc}", r"\toprule",
             r"Load & $K$ (RPM/PWM) & $\tau$ (ms) & $L$ (ms) & $u_0$ (PWM) & Fit (\%) & RMSE (RPM) \\", r"\midrule"]
        for m in ident_models:
            L.append(f"{LOAD_NICE.get(m['name'], m['name'])} & {m['K']:.3f} & {m['tau']*1e3:.1f} & {m['L']*1e3:.1f} & "
                     f"{m.get('u0',0):.1f} & {m.get('fit_percent', float('nan')):.1f} & {m.get('rmse_rpm', float('nan')):.1f} \\\\")
        L += [r"\bottomrule", r"\end{tabular}"]
        open(os.path.join(out_tables, "tab_ident.tex"), "w").write("\n".join(L))
    # GA
    if ga_rows:
        L = [r"\begin{tabular}{lccccc}", r"\toprule",
             r"Design & Seeds & Cost $J$ (mean$\pm$SD) & $K_p$ & $K_i$ & $K_d$ \\", r"\midrule"]
        for r in ga_rows:
            L.append(f"{_tex_esc(r['tag'])} & {r['n']} & {r['cost_mean']:.3f}$\\pm${r['cost_sd']:.3f} & "
                     f"{r['Kp_best']:.4f} & {r['Ki_best']:.4f} & {r['Kd_best']:.4f} \\\\")
        L += [r"\bottomrule", r"\end{tabular}"]
        open(os.path.join(out_tables, "tab_ga.tex"), "w").write("\n".join(L))


def make_figures(out_fig, runs, cfg, ref):
    P.style()
    import matplotlib.pyplot as plt
    os.makedirs(out_fig, exist_ok=True)
    fw = Firmware.from_dict(cfg["firmware"])
    models = {m["name"]: m for m in (cfg.get("identified_models") or [])}
    sp = cfg["experiment"]["setpoint_rpm"]
    loads = [l for l in ("no_load", "light_100g", "heavy_300g") if any(r["load"] == l for r in runs)]
    gids = sorted({r["gain_id"] for r in runs if r["load"] != "change"})
    cols = [P.OKABE[c] for c in ("vermillion", "purple", "sky", "green", "orange", "blue")]
    lss = ["--", "-.", ":", "-", "--", "-."]
    figs = []
    # 1) step responses, one panel per load (mean trace + min-max band)
    if loads:
        fig, axs = plt.subplots(1, len(loads), figsize=(P.FULL_W, 2.3), sharey=True, squeeze=False,
                                gridspec_kw=dict(wspace=0.08))
        for ax, load in zip(axs[0], loads):
            ax.axhline(sp, color="#6B6B6B", lw=0.7, ls=":")
            for i, g in enumerate(gids):
                rr = [r for r in runs if r["load"] == load and r["gain_id"] == g]
                if not rr: continue
                n = min(len(r["t"]) for r in rr); Y = np.array([r["y"][:n] for r in rr]); t = rr[0]["t"][:n]
                ax.fill_between(t, Y.min(0), Y.max(0), color=cols[i % 6], alpha=0.15, lw=0)
                ax.plot(t, Y.mean(0), color=cols[i % 6], ls=lss[i % 6], lw=1.4 if g == ref else 1.0, label=f"{g} (n={len(rr)})")
            ax.set_title(LOAD_NICE[load]); ax.set_xlabel("Time (s)"); ax.set_xlim(0, cfg["experiment"]["duration_s"])
            ax.set_ylim(0, sp * 1.25)
        for ax in axs[0][:-1]:
            ax.set_xticks([x for x in ax.get_xticks() if x < cfg["experiment"]["duration_s"] - 1e-9 and x >= 0])
        axs[0][0].set_ylabel("Measured speed (RPM)")
        axs[0][-1].legend(loc="lower right", fontsize=6)
        p = os.path.join(out_fig, "fig_hw_steps.png"); P.save(fig, p); figs.append(("Measured step responses", p))
    # 2) overshoot / ITAE strip plots
    if loads:
        fig, axs = plt.subplots(1, 2, figsize=(P.FULL_W, 2.2), gridspec_kw=dict(wspace=0.25))
        for ax, met, lab in zip(axs, ("overshoot", "itae"), ("Overshoot (%)", "ITAE (RPM s$^2$)")):
            x0 = 0
            ticks, tl = [], []
            for load in loads:
                for i, g in enumerate(gids):
                    v = [r[met] for r in runs if r["load"] == load and r["gain_id"] == g]
                    if not v: continue
                    xs = x0 + i * 0.8 + np.random.default_rng(i).uniform(-0.15, 0.15, len(v))
                    ax.scatter(xs, v, s=9, color=cols[i % 6], zorder=3)
                    ax.plot([x0 + i * 0.8 - 0.25, x0 + i * 0.8 + 0.25], [np.median(v)] * 2, color="black", lw=1.2)
                ticks.append(x0 + (len(gids) - 1) * 0.4); tl.append(LOAD_NICE[load]); x0 += len(gids) * 0.8 + 0.8
            ax.set_xticks(ticks); ax.set_xticklabels(tl); ax.set_ylabel(lab)
        from matplotlib.lines import Line2D
        fig.legend(handles=[Line2D([], [], marker="o", ls="", color=cols[i % 6], label=g) for i, g in enumerate(gids)],
                   loc="upper center", ncol=min(len(gids), 4), bbox_to_anchor=(0.5, 1.08), fontsize=7)
        p = os.path.join(out_fig, "fig_hw_metrics.png"); P.save(fig, p); figs.append(("Per-run overshoot and ITAE", p))
    # 3) prediction vs hardware for the reference gain set
    if loads and ref in gids:
        fig, axs = plt.subplots(1, len(loads), figsize=(P.FULL_W, 2.2), sharey=True, squeeze=False, gridspec_kw=dict(wspace=0.08))
        for ax, load in zip(axs[0], loads):
            rr = [r for r in runs if r["load"] == load and r["gain_id"] == ref]
            if not rr: continue
            n = min(len(r["t"]) for r in rr); Y = np.array([r["y"][:n] for r in rr]); t = rr[0]["t"][:n]
            ax.fill_between(t, Y.min(0), Y.max(0), color=P.OKABE["grey"], alpha=0.25, lw=0)
            ax.plot(t, Y.mean(0), color="black", lw=1.0, label="Hardware (mean, range)")
            if load in models and rr[0]["gains"]:
                s = simulate(plant_from_dict(models[load]), rr[0]["gains"], fw, T=float(t[-1]), setpoint=sp)
                ax.plot(s.t, s.y, color=P.OKABE["blue"], ls="--", lw=1.2, label="Firmware-faithful prediction")
            ax.axhline(sp, color="#6B6B6B", lw=0.7, ls=":"); ax.set_title(LOAD_NICE[load]); ax.set_xlabel("Time (s)")
            ax.set_ylim(0, sp * 1.25); ax.set_xlim(0, cfg["experiment"]["duration_s"])
        for ax in axs[0][:-1]:
            ax.set_xticks([x for x in ax.get_xticks() if x < cfg["experiment"]["duration_s"] - 1e-9 and x >= 0])
        axs[0][0].set_ylabel("Speed (RPM)"); axs[0][-1].legend(loc="lower right", fontsize=6)
        p = os.path.join(out_fig, "fig_pred_vs_hw.png"); P.save(fig, p); figs.append((f"Prediction vs hardware ({ref})", p))
    # 4) load change
    lc = [r for r in runs if r["load"] == "change"]
    if lc:
        fig, ax = plt.subplots(figsize=(P.FULL_W, 2.2))
        lg = sorted({r["gain_id"] for r in lc})
        for i, g in enumerate(lg):
            rr = [r for r in lc if r["gain_id"] == g]; n = min(len(r["t"]) for r in rr)
            Y = np.array([r["y"][:n] for r in rr]); t = rr[0]["t"][:n]
            ax.plot(t, Y.mean(0), color=cols[i % 6], ls=lss[i % 6], lw=1.4 if g == ref else 1.0, label=f"{g} (n={len(rr)})")
        mk = [r["marks"] for r in lc if r.get("marks")]
        if mk:
            for j in range(min(len(m) for m in mk)):
                ax.axvline(float(np.mean([m[j] for m in mk])), color="#6B6B6B", lw=0.7, ls="--")
                ax.text(float(np.mean([m[j] for m in mk])), sp * 1.2, f" load {j+1} added", fontsize=7, va="top", color="#6B6B6B")
        ax.axhline(sp, color="#6B6B6B", lw=0.7, ls=":")
        ax.set_xlabel("Time (s)"); ax.set_ylabel("Speed (RPM)"); ax.set_ylim(0, sp * 1.25); ax.legend(loc="lower right", fontsize=7)
        p = os.path.join(out_fig, "fig_hw_loadchange.png"); P.save(fig, p); figs.append(("In-operation load change", p))
    return figs


def write_report(path, summary, stat_rows, pred_rows, ident_models, ga_rows, figs, ref, notes):
    L = ["# Experiment report", "", *notes, ""]
    if ident_models:
        L += ["## 1. Identified plants (PWM -> RPM)", "", "| Load | K (RPM/PWM) | tau (ms) | L (ms) | u0 | fit % |", "|---|---|---|---|---|---|"]
        L += [f"| {m['name']} | {m['K']:.3f} | {m['tau']*1e3:.1f} | {m['L']*1e3:.1f} | {m.get('u0',0):.1f} | {m.get('fit_percent',float('nan')):.1f} |" for m in ident_models]
        L += [""]
    if ga_rows:
        L += ["## 2. GA tuning", "", "| Design | seeds | cost mean ± SD | best Kp | best Ki | best Kd |", "|---|---|---|---|---|---|"]
        L += [f"| {r['tag']} | {r['n']} | {r['cost_mean']:.3f} ± {r['cost_sd']:.3f} | {r['Kp_best']:.4f} | {r['Ki_best']:.4f} | {r['Kd_best']:.4f} |" for r in ga_rows]
        L += [""]
    L += ["## 3. Hardware results (mean ± SD)", "", "| Load | Gain set | n | tr (s) | ts (s) | OS (%) | ITAE |", "|---|---|---|---|---|---|---|"]
    for (load, gid), s in sorted(summary.items()):
        if load == "change": continue
        L.append(f"| {load} | {gid} | {s['n']} | {s['rise_time'][0]:.3f} ± {s['rise_time'][1]:.3f} | "
                 f"{s['settling_time'][0]:.2f} ± {s['settling_time'][1]:.2f} | {s['overshoot'][0]:.2f} ± {s['overshoot'][1]:.2f} | "
                 f"{s['itae'][0]:.2f} ± {s['itae'][1]:.2f} |")
    lc = [(g, s) for (l, g), s in summary.items() if l == "change"]
    if lc:
        L += ["", "Load change:", "", "| Gain set | n | OS (%) | dip 1 (%) | recovery 1 (s) | ITAE |", "|---|---|---|---|---|---|"]
        for g, s in lc:
            L.append(f"| {g} | {s['n']} | {s['overshoot'][0]:.2f} ± {s['overshoot'][1]:.2f} | "
                     f"{s.get('dip1_pct',(float('nan'),0))[0]:.2f} | {s.get('recovery1_s',(float('nan'),0))[0]:.2f} | {s['itae'][0]:.1f} ± {s['itae'][1]:.1f} |")
    if stat_rows:
        L += ["", f"## 4. Statistics ({ref} vs. others; Mann-Whitney U, Holm-corrected)", "",
              "| Load | Metric | vs | p (Holm) | Cliff's δ | median ref / other |", "|---|---|---|---|---|---|"]
        L += [f"| {r['load']} | {r['metric']} | {r['other']} | {r['p_holm']:.3f} | {r['cliffs_delta']:+.2f} | {r['median_ref']:.3g} / {r['median_other']:.3g} |" for r in stat_rows]
        L += ["", "With n = 5 per group the smallest possible two-sided p is 0.008; |δ| = 1 means every run of one set beats every run of the other."]
    if pred_rows:
        mae = lambda a, b: np.mean([abs(r[a] - r[b]) for r in pred_rows])
        L += ["", "## 5. Prediction check", "",
              f"Mean absolute error, firmware-faithful vs continuous model: overshoot {mae('measured_os','fw_os'):.2f} vs "
              f"{mae('measured_os','cont_os'):.2f} pp; ITAE {mae('measured_itae','fw_itae'):.2f} vs {mae('measured_itae','cont_itae'):.2f} RPM s²."]
    L += ["", "## 6. Figures", ""]
    for cap, p in figs:
        L += [f"![{cap}]({os.path.relpath(p, os.path.dirname(path))})", "", cap, ""]
    open(path, "w", encoding="utf-8").write("\n".join(L))


def ga_summary(registry_path, tags):
    if not os.path.exists(registry_path):
        return []
    reg = json.load(open(registry_path, encoding="utf-8"))
    rows = []
    for tag in tags:
        rr = [r for r in reg if r["id"].startswith(tag + "-s")]
        if not rr: continue
        c = np.array([r["cost"] for r in rr]); best = min(rr, key=lambda r: r["cost"])
        rows.append({"tag": tag, "n": len(rr), "cost_mean": float(c.mean()), "cost_sd": float(c.std(ddof=1)) if len(c) > 1 else 0.0,
                     "Kp_best": best["gains"][0], "Ki_best": best["gains"][1], "Kd_best": best["gains"][2]})
    return rows


def analyze_campaign(camp_dir, cfg, reference, ga_tags=(), notes=()):
    T = cfg["experiment"]["duration_s"]
    runs = collect_runs(os.path.join(camp_dir, "data"), T)
    if not runs:
        raise SystemExit(f"no pid_*.csv logs in {camp_dir}/data")
    summary = summarize(runs)
    st = statistics(runs, reference)
    pred = prediction_check({k: v for k, v in summary.items() if k[0] != "change"}, cfg, T)
    ident = [m for m in (cfg.get("identified_models") or []) if "fit_percent" in m]
    ga = ga_summary(os.path.join(camp_dir, "gain_registry.json"), ga_tags)
    res = os.path.join(camp_dir, "results"); os.makedirs(res, exist_ok=True)
    _w_csv(os.path.join(res, "run_metrics.csv"), [{k: v for k, v in r.items() if k not in ("t", "y", "marks")} for r in runs])
    _w_csv(os.path.join(res, "statistics.csv"), st)
    _w_csv(os.path.join(res, "prediction_check.csv"), pred)
    write_tables(os.path.join(camp_dir, "tables"), summary, st, pred, ident, ga, reference)
    figs = make_figures(os.path.join(camp_dir, "figures"), runs, cfg, reference)
    write_report(os.path.join(camp_dir, "REPORT.md"), summary, st, pred, ident, ga, figs, reference, list(notes))
    return summary, st, pred
