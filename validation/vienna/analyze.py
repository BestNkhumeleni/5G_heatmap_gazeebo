#!/usr/bin/env python3
"""
analyze.py - metrics, LaTeX tables and figures for the Vienna drive-test validation.

  python3 validation/vienna/analyze.py --out out/vienna

Error definition (thesis Algorithm 1 / Eq. 4.1 convention, path-loss domain):
  e = PL_sim - PL_ref,   PL_sim = P_tx - P_RX(plugin),   PL_ref = L_meas + C
  L_meas = P_ref - RSRP is the measured coupling loss (it still contains the antenna gains),
  C = G_tx + G_rx is one unknown constant per model and configuration. C is estimated
  leave-one-site-out: the value used for a site is the mean of (PL_sim - L_meas) over all
  OTHER sites, so no site is scored with an offset fitted on its own data. The column C-hat is
  the mean over all sites, i.e. the effective antenna gain each model implies.
Bins where the plugin returns its -150 dBm output floor (the model predicts no usable signal)
are reported as not valid and excluded from C and from the error statistics.
Two aggregations:
  best - per 10 m bin, the strongest measured cell of the site versus the strongest predicted
         cell of the same site (what the heatmap shows: best-server coverage)
  cell - every (bin, cell) local mean versus the prediction for that cell
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import os

import numpy as np
import pandas as pd

P_TX = 60.0
MODEL_ORDER = ["free_space", "3gpp_umi", "3gpp_uma", "3gpp_rma", "ray_tracing", "hybrid"]
LABEL = {"free_space": "Free Space", "3gpp_umi": "3GPP UMi", "3gpp_uma": "3GPP UMa", "3gpp_rma": "3GPP RMa",
         "ray_tracing": "Ray Tracing", "hybrid": "Hybrid"}
VARIANTS = ["base", "strict", "sector", "ext"]
VARIANT_LABEL = {"base": "Thesis configuration", "strict": "Strict reflections",
                 "sector": "Sector pattern", "ext": "Sector pattern + strict reflections"}
VARIANT_SHORT = {"base": "Thesis (omni)", "strict": "Strict refl.", "sector": "Sector pattern",
                 "ext": "Sector + strict"}
DIST_EDGES = [50, 100, 150, 200, 300, 400, 500, 600]
HPBW, AMAX = 65.0, 30.0


# --------------------------------------------------------------------------------------
# assembly
# --------------------------------------------------------------------------------------
def site_variants(d):
    return [v for v in VARIANTS if os.path.exists(os.path.join(d, f"pred_{v}.csv"))]


def assemble(out):
    sel = json.load(open(os.path.join(out, "sites_selected.json"), encoding="utf-8"))
    cells_all, best_all = [], []
    for s in sel["sites"]:
        d = os.path.join(out, "sites", s["label"])
        if "base" not in site_variants(d):
            print(f"  {s['label']}: no predictions, skipped")
            continue
        pts = pd.read_csv(os.path.join(d, "points.csv"))
        meas = pd.read_csv(os.path.join(d, "meas.csv"))
        prefs = {c["pci"]: c["pref_dbm"] for c in s["cells"] if c.get("pref_dbm") is not None}
        fill = float(np.median(list(prefs.values()))) if prefs else np.nan
        pref_of = {c["pci"]: prefs.get(c["pci"], fill) for c in s["cells"]}
        az_of = {c["pci"]: c.get("azimuth_deg") for c in s["cells"]}
        src_of = {c["pci"]: c.get("azimuth_src") for c in s["cells"]}
        info = dict(site=s["label"], cls=s["cls"])
        pcols = ["point_id", "x", "y", "d2d_m", "bearing_deg", "los", "walls"]
        for v in site_variants(d):
            if f"gnb_{v}" not in meas:
                continue
            pred = pd.read_csv(os.path.join(d, f"pred_{v}.csv"))
            pred["pl_sim"] = P_TX - pred["signal_dbm"]
            pred["floored"] = pred["signal_dbm"] <= -149.99
            # ---- per cell
            m = meas.merge(pred[["point_id", "model", "gnb_name", "pl_sim", "floored"]],
                           left_on=["point_id", f"gnb_{v}"], right_on=["point_id", "gnb_name"])
            m = m.merge(pts[pcols], on="point_id")
            m["e_raw"] = m["pl_sim"] - m["L_db"]
            m["az"] = m["pci"].map(az_of)
            m["az_src"] = m["pci"].map(src_of)
            m = m.assign(variant=v, **info)
            cells_all.append(m)
            # ---- best server
            name2pci = dict(zip(meas[f"gnb_{v}"], meas["pci"]))
            for c in s["cells"]:                      # cells never measured at any bin
                name2pci.setdefault(_plugin_name(d, v, c["pci"]), c["pci"])
            pc = pred[pred["gnb_name"].isin(name2pci)].copy()
            pc["pci"] = pc["gnb_name"].map(name2pci)
            pc["pref"] = pc["pci"].map(pref_of)
            pc["rsrp_pred_raw"] = pc["pref"] - pc["pl_sim"]
            pb = pc.loc[pc.groupby(["point_id", "model"])["rsrp_pred_raw"].idxmax(),
                        ["point_id", "model", "rsrp_pred_raw", "floored", "pci"]].rename(columns={"pci": "pci_pred"})
            mb = meas[meas["is_best"] == 1][["point_id", "pci", "n", "rsrp_dbm", "pref_dbm", "L_db"]]
            b = mb.merge(pb, on="point_id")
            b["pl_sim"] = b["pref_dbm"] - b["rsrp_pred_raw"]
            b["e_raw"] = b["pl_sim"] - b["L_db"]
            b = b.merge(pts[pcols], on="point_id")
            b = b.assign(variant=v, **info)
            best_all.append(b)
    cells = pd.concat(cells_all, ignore_index=True).dropna(subset=["L_db", "pl_sim"])
    best = pd.concat(best_all, ignore_index=True).dropna(subset=["L_db", "pl_sim"])
    return sel, calibrate(best), calibrate(cells)


_NAME_CACHE = {}


def _plugin_name(site_dir, v, pci):
    key = (site_dir, v)
    if key not in _NAME_CACHE:
        meta = json.load(open(os.path.join(site_dir, v, "site_meta.json"), encoding="utf-8"))
        _NAME_CACHE[key] = {str(x["site_id"]): x["plugin_names"][0] for x in meta["sites"]}
    return _NAME_CACHE[key].get(f"c{pci}")


def calibrate(df):
    """Leave-one-site-out estimate of C per (variant, model), from bins with a valid prediction."""
    df = df.copy()
    df["C"] = np.nan
    ok = ~df["floored"].astype(bool)
    for _key, g in df[ok].groupby(["variant", "model"]):
        tot, n = g["e_raw"].sum(), len(g)
        for _s, gs in g.groupby("site"):
            rest = n - len(gs)
            df.loc[gs.index, "C"] = (tot - gs["e_raw"].sum()) / rest if rest > 0 else gs["e_raw"].mean()
    df["e"] = df["e_raw"] - df["C"]
    df["pl_ref"] = df["L_db"] + df["C"]
    return df


def metrics(g):
    n_all = len(g)
    if n_all < 3:
        return None
    v = g[~g["floored"].astype(bool)]
    e = v["e"].to_numpy(float)
    n = len(e)
    out = dict(n=n, n_all=n_all, valid=100.0 * n / n_all)
    if n < 3:
        return out | dict(C=np.nan, me=np.nan, mae=np.nan, rmse=np.nan, sd=np.nan, r=np.nan, w3=np.nan,
                          w6=np.nan, w10=np.nan, acc=np.nan)
    sim, ref = v["pl_sim"].to_numpy(float), v["L_db"].to_numpy(float)
    r = float(np.corrcoef(sim, ref)[0, 1]) if sim.std() > 0 and ref.std() > 0 else float("nan")
    return out | dict(C=float(v["e_raw"].mean()), me=float(e.mean()), mae=float(np.abs(e).mean()),
                      rmse=float(math.sqrt((e ** 2).mean())), sd=float(e.std(ddof=1)), r=r,
                      w3=100.0 * float((np.abs(e) <= 3).mean()), w6=100.0 * float((np.abs(e) <= 6).mean()),
                      w10=100.0 * float((np.abs(e) <= 10).mean()),
                      acc=float((100.0 * (1.0 - np.abs(e) / np.abs(v["pl_ref"].to_numpy(float)))).mean()))


def metric_table(df, agg):
    rows = []
    for (v, model), g in df.groupby(["variant", "model"]):
        groups = [("all", g), ("LOS", g[g["los"] == 1]), ("NLOS", g[g["los"] == 0])]
        groups += [(f"class={c}", gc) for c, gc in g.groupby("cls")]
        groups += [(f"site={s}", gs) for s, gs in g.groupby("site")]
        for lo, hi in zip(DIST_EDGES[:-1], DIST_EDGES[1:]):
            groups.append((f"d={lo}-{hi}", g[(g["d2d_m"] >= lo) & (g["d2d_m"] < hi)]))
        for name, gg in groups:
            m = metrics(gg)
            if m:
                rows.append(dict(aggregation=agg, variant=v, model=model, group=name, **m))
    return pd.DataFrame(rows)


def pattern_db(dphi):
    return -np.minimum(12.0 * (np.asarray(dphi, float) / HPBW) ** 2, AMAX)


def directivity_table(cells):
    """Measured effective gain versus angle off the cell azimuth: mean of PL_sim - L per 15 deg bin
    for the omnidirectional 3GPP UMa prediction, relative to the boresight bin."""
    g = cells[(cells["variant"] == "base") & (cells["model"] == "3gpp_uma") & ~cells["floored"].astype(bool)].copy()
    g = g.dropna(subset=["az"])
    g["dphi"] = ((g["bearing_deg"] - g["az"] + 180.0) % 360.0 - 180.0).abs()
    edges = np.arange(0, 181, 15)
    g["bin"] = pd.cut(g["dphi"], edges, include_lowest=True)
    rows = []
    for src, gs in [("all", g)] + list(g.groupby("az_src")):
        t = gs.groupby("bin", observed=True)["e_raw"].agg(["count", "mean", "std"]).reset_index()
        ref = t["mean"].iloc[0]
        for _, r in t.iterrows():
            rows.append(dict(azimuth_source=src, lo=r["bin"].left, hi=r["bin"].right, n=int(r["count"]),
                             gain_rel_db=float(r["mean"] - ref), sd_db=float(r["std"])))
    return pd.DataFrame(rows)


# --------------------------------------------------------------------------------------
# LaTeX
# --------------------------------------------------------------------------------------
def _minus(t):
    return "$-$" + t[1:] if t.startswith("-") else t


def f1(v):
    return "--" if v is None or not np.isfinite(v) else _minus(f"{v:.1f}")


def f2(v):
    return "--" if v is None or not np.isfinite(v) else _minus(f"{v:.2f}")


def fs(v):
    if v is None or not np.isfinite(v):
        return "--"
    return "0.0" if abs(v) < 0.05 else _minus(f"{v:+.1f}")


def pick(mt, agg, v, model, group="all"):
    r = mt[(mt["aggregation"] == agg) & (mt["variant"] == v) & (mt["model"] == model) & (mt["group"] == group)]
    return None if r.empty else r.iloc[0]


def models_present(mt):
    have = set(mt["model"])
    return [m for m in MODEL_ORDER if m in have]


def vmark(r):
    return "" if r is None or r.valid >= 99.5 else f"$^{{{r.valid:.0f}\\%}}$"


def table(caption, label, colspec, head, body, size="\\small", sep="4pt"):
    return "\n".join(["\\begin{table}[htbp]", "\\centering", size, f"\\setlength{{\\tabcolsep}}{{{sep}}}",
                      f"\\caption{{{caption}}}", f"\\label{{{label}}}", f"\\begin{{tabular}}{{{colspec}}}",
                      "\\toprule"] + head + ["\\midrule"] + body + ["\\bottomrule", "\\end{tabular}",
                                                                    "\\end{table}"]) + "\n"


def tex_results(mt, caption, label, v="base", agg="best"):
    head = ["Model & Valid & $\\hat{C}$ & ME & MAE & RMSE & SD & Corr. & $\\pm$6\\,dB & Acc. \\\\",
            " & (\\%) & (dB) & (dB) & (dB) & (dB) & (dB) & & (\\%) & (\\%) \\\\"]
    body = []
    for model in models_present(mt):
        r = pick(mt, agg, v, model)
        if r is None:
            continue
        w6 = "--" if not np.isfinite(r.w6) else f"{r.w6:.0f}"
        body.append(f"{LABEL[model]} & {r.valid:.0f} & {f1(r.C)} & {fs(r.me)} & {f1(r.mae)} & {f1(r.rmse)} & "
                    f"{f1(r.sd)} & {f2(r.r)} & {w6} & {f1(r.acc)} \\\\")
    return table(caption, label, "lrrrrrrrrr", head, body)


def tex_losnlos(mt, caption, label, v="base", agg="best"):
    ms = models_present(mt)
    nl = pick(mt, agg, v, ms[0], "LOS")
    nn = pick(mt, agg, v, ms[0], "NLOS")
    head = [f" & \\multicolumn{{4}}{{c}}{{LOS ($N={int(nl.n_all) if nl is not None else 0}$)}} & "
            f"\\multicolumn{{4}}{{c}}{{NLOS ($N={int(nn.n_all) if nn is not None else 0}$)}} \\\\",
            "\\cmidrule(lr){2-5}\\cmidrule(lr){6-9}",
            "Model & ME & MAE & SD & Corr. & ME & MAE & SD & Corr. \\\\",
            " & (dB) & (dB) & (dB) & & (dB) & (dB) & (dB) & \\\\"]
    body = []
    for model in ms:
        cells = []
        for grp in ("LOS", "NLOS"):
            r = pick(mt, agg, v, model, grp)
            if r is None:
                cells += ["--"] * 4
                continue
            cells += [fs(r.me), f1(r.mae), f1(r.sd) + vmark(r), f2(r.r)]
        body.append(f"{LABEL[model]} & " + " & ".join(cells) + " \\\\")
    return table(caption, label, "lrrrrrrrr", head, body)


def tex_variants(mt, caption, label, agg="best"):
    vs = [v for v in VARIANTS if (mt["variant"] == v).any()]
    head = [" & " + " & ".join(f"\\multicolumn{{3}}{{c}}{{{VARIANT_SHORT[v]}}}" for v in vs) + " \\\\",
            "".join(f"\\cmidrule(lr){{{2 + 3 * i}-{4 + 3 * i}}}" for i in range(len(vs))),
            "Model" + " & $\\hat{C}$ & SD & Corr." * len(vs) + " \\\\",
            " & (dB) & (dB) & " * len(vs) + " \\\\"]
    body = []
    for model in models_present(mt):
        cells = []
        for v in vs:
            r = pick(mt, agg, v, model)
            if r is None:
                cells += ["--"] * 3
                continue
            cells += [f1(r.C), f1(r.sd) + vmark(r), f2(r.r)]
        body.append(f"{LABEL[model]} & " + " & ".join(cells) + " \\\\")
    return table(caption, label, "l" + "rrr" * len(vs), head, body, size="\\footnotesize", sep="3.5pt")


def tex_cells(mt, caption, label):
    head = [" & \\multicolumn{4}{c}{Best server per bin} & \\multicolumn{4}{c}{Every detected cell per bin} \\\\",
            "\\cmidrule(lr){2-5}\\cmidrule(lr){6-9}",
            " & \\multicolumn{2}{c}{Omni} & \\multicolumn{2}{c}{Sector} "
            "& \\multicolumn{2}{c}{Omni} & \\multicolumn{2}{c}{Sector} \\\\",
            "\\cmidrule(lr){2-3}\\cmidrule(lr){4-5}\\cmidrule(lr){6-7}\\cmidrule(lr){8-9}",
            "Model & SD & Corr. & SD & Corr. & SD & Corr. & SD & Corr. \\\\"]
    body = []
    for model in models_present(mt):
        vals = []
        for agg in ("best", "cell"):
            for v in ("base", "sector"):
                r = pick(mt, agg, v, model)
                vals += ["--", "--"] if r is None else [f1(r.sd) + vmark(r), f2(r.r)]
        body.append(f"{LABEL[model]} & " + " & ".join(vals) + " \\\\")
    return table(caption, label, "lrrrrrrrr", head, body)


def tex_persite(mt, sel, caption, label, v="base", agg="best"):
    ms = models_present(mt)
    head = ["Site & $N$ & " + " & ".join(LABEL[m] for m in ms) + " \\\\"]
    body = []
    for s in sel["sites"]:
        cells, n = [], None
        for model in ms:
            r = pick(mt, agg, v, model, f"site={s['label']}")
            if r is None:
                cells.append("--")
                continue
            n = n or int(r.n_all)
            mark = "" if r.valid >= 99.5 else "$^\\ast$"
            cells.append("--" if not np.isfinite(r.sd) else f"{f1(r.sd)} ({fs(r.me)}){mark}")
        if n is None:
            continue
        body.append(f"{s['label']} & {n} & " + " & ".join(cells) + " \\\\")
    body.append("\\midrule")
    cells, n = [], None
    for model in ms:
        r = pick(mt, agg, v, model)
        n = n or (None if r is None else int(r.n_all))
        mark = "" if r is None or r.valid >= 99.5 else "$^\\ast$"
        cells.append("--" if r is None or not np.isfinite(r.sd) else f"{f1(r.sd)} ({fs(r.me)}){mark}")
    body.append(f"All & {n} & " + " & ".join(cells) + " \\\\")
    return table(caption, label, "lr" + "r" * len(ms), head, body, size="\\footnotesize", sep="3.5pt")


def tex_sites(sel, psum, caption, label):
    ps = psum.set_index("site") if psum is not None else None
    head = ["Site & Morphology & BCF & $\\bar{h}_\\mathrm{b}$ & $\\Delta z$ & $h_\\mathrm{BS}$ & Cells & Boxes & "
            "Bins & LOS & $\\tilde{d}$ \\\\",
            " & & (\\%) & (m) & (m) & (m) & & & & (\\%) & (m) \\\\"]
    body = []
    for s in sel["sites"]:
        if ps is None or s["label"] not in ps.index:
            continue
        p = ps.loc[s["label"]]
        h = f"{s['h_used']:.0f}" + ("$^\\dagger$" if abs(s["h_used"] - s["h_est"]) > 0.05 else "")
        nds = sum(1 for c in s["cells"] if c.get("azimuth_src") == "dataset")
        body.append(f"{s['label']} & {s['cls']} & {100 * s['bcf']:.0f} & {s['h_mean']:.1f} & "
                    f"{s.get('relief_m') or 0:.0f} & {h} & {len(s['cells'])} ({nds}) & {int(s.get('boxes', 0))} & "
                    f"{int(p['points'])} & {100 * p['los_frac']:.0f} & {p['d_med']:.0f} \\\\")
    return table(caption, label, "llrrrrrrrrr", head, body)


# --------------------------------------------------------------------------------------
# figures
# --------------------------------------------------------------------------------------
def setup_mpl():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.family": "serif", "font.size": 9, "axes.titlesize": 9, "axes.labelsize": 9,
                         "legend.fontsize": 7.5, "xtick.labelsize": 8, "ytick.labelsize": 8,
                         "axes.grid": True, "grid.alpha": 0.3, "savefig.bbox": "tight", "pdf.fonttype": 42})
    return plt


COLORS = {"free_space": "#7f7f7f", "3gpp_umi": "#1f77b4", "3gpp_uma": "#2ca02c", "3gpp_rma": "#9467bd",
          "ray_tracing": "#d62728", "hybrid": "#ff7f0e"}
STYLES = {"free_space": ":", "3gpp_umi": "-", "3gpp_uma": "--", "3gpp_rma": "-.", "ray_tracing": "-",
          "hybrid": "--"}


def fig_scatter(plt, df, v, path):
    """Predicted versus measured coupling loss: x = L_meas (identical in every panel),
    y = PL_sim - C (the model's prediction after the leave-one-site-out gain offset)."""
    ms = [m for m in MODEL_ORDER if m in set(df["model"])]
    sub = df[(df["variant"] == v)].copy()
    sub["y"] = sub["pl_sim"] - sub["C"]
    ok = sub[~sub["floored"].astype(bool)]
    lo = np.nanpercentile(ok["L_db"], 0.2) - 8
    hi = np.nanpercentile(ok["L_db"], 99.8) + 8
    fig, axes = plt.subplots(2, 3, figsize=(6.3, 4.5), sharex=True, sharey=True)
    for ax, model in zip(axes.ravel(), ms):
        g = sub[sub["model"] == model]
        gv = g[~g["floored"].astype(bool)]
        for los, col, lab in ((0, "#d62728", "NLOS"), (1, "#1f77b4", "LOS")):
            gg = gv[gv["los"] == los]
            ax.scatter(gg["L_db"], gg["y"], s=2, alpha=0.3, color=col, label=lab, rasterized=True, lw=0)
        ax.plot([lo, hi], [lo, hi], "k-", lw=0.8)
        ax.plot([lo, hi], [lo + 6, hi + 6], "k:", lw=0.6)
        ax.plot([lo, hi], [lo - 6, hi - 6], "k:", lw=0.6)
        m = metrics(g)
        t = f"{LABEL[model]}\nSD {m['sd']:.1f} dB, Corr. {m['r']:.2f}" if m and np.isfinite(m["sd"]) else LABEL[model]
        if m and m["valid"] < 99.5:
            t = t.replace("\n", f" ({m['valid']:.0f}% valid)\n")
        ax.set_title(t, fontsize=8)
        ax.set_xlim(lo, hi)
        ax.set_ylim(lo, hi)
        ax.set_aspect("equal")
    fig.supxlabel("measured coupling loss $L$ (dB)", fontsize=9)
    fig.supylabel("predicted coupling loss PL$_\\mathrm{sim}-C$ (dB)", fontsize=9)
    axes[0, 0].legend(loc="upper left", markerscale=4, frameon=True)
    for ax in axes.ravel()[len(ms):]:
        ax.axis("off")
    fig.tight_layout()
    fig.savefig(path, dpi=300)
    plt.close(fig)


def fig_cdf(plt, df, path, variants=("base", "ext")):
    fig, axes = plt.subplots(1, len(variants), figsize=(6.3, 2.7), sharey=True)
    for ax, v in zip(np.atleast_1d(axes), variants):
        for model in [m for m in MODEL_ORDER if m in set(df["model"])]:
            g = df[(df["variant"] == v) & (df["model"] == model)]
            if g.empty:
                continue
            e = np.sort(np.abs(g["e"].dropna().to_numpy()))
            if not len(e):
                continue
            # CDF over ALL bins: bins without a valid prediction keep the curve below 1
            ax.plot(e, np.arange(1, len(e) + 1) / len(g), STYLES[model], color=COLORS[model], lw=1.3,
                    label=LABEL[model])
        ax.axvline(6, color="k", lw=0.7, ls=":")
        ax.set_xlim(0, 30)
        ax.set_ylim(0, 1)
        ax.set_xlabel("absolute error $|e|$ (dB)")
        ax.set_title(VARIANT_LABEL[v], fontsize=8.5)
    np.atleast_1d(axes)[0].set_ylabel("CDF over all bins")
    np.atleast_1d(axes)[-1].legend(loc="lower right")
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def fig_distance(plt, df, v, path):
    fig, ax = plt.subplots(1, 1, figsize=(6.3, 2.8))
    ms = [m for m in MODEL_ORDER if m in set(df["model"]) and m != "free_space"]
    w = 0.8 / len(ms)
    for k, model in enumerate(ms):
        g = df[(df["variant"] == v) & (df["model"] == model) & ~df["floored"].astype(bool)]
        xs, mu, sd = [], [], []
        for i, (lo, hi) in enumerate(zip(DIST_EDGES[:-1], DIST_EDGES[1:])):
            gg = g[(g["d2d_m"] >= lo) & (g["d2d_m"] < hi)]
            if len(gg) >= 10:
                xs.append(i + (k - (len(ms) - 1) / 2) * w)
                mu.append(gg["e"].mean())
                sd.append(gg["e"].std())
        ax.errorbar(xs, mu, yerr=sd, fmt="o", ms=3, capsize=2, lw=0.9, color=COLORS[model], label=LABEL[model])
    ax.axhline(0, color="k", lw=0.7)
    ax.set_xticks(range(len(DIST_EDGES) - 1))
    ax.set_xticklabels([f"{lo}-{hi}" for lo, hi in zip(DIST_EDGES[:-1], DIST_EDGES[1:])])
    ax.set_xlabel("2D distance between gNB and bin (m)")
    ax.set_ylabel("error $e$ (dB), mean $\\pm$ SD")
    ax.legend(ncol=5, loc="upper center", bbox_to_anchor=(0.5, 1.17), frameon=False)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def fig_directivity(plt, dt, path):
    fig, ax = plt.subplots(1, 1, figsize=(6.3, 2.7))
    phi = np.linspace(0, 180, 361)
    ax.plot(phi, pattern_db(phi), "k-", lw=1.2, label="TR 38.901 sector pattern (HPBW 65$^\\circ$, $A_m$ = 30 dB)")
    sty = {"all": ("o", "#2ca02c", "measured, all cells"), "dataset": ("s", "#1f77b4", "measured, dataset azimuth"),
           "scanner centroid": ("^", "#ff7f0e", "measured, azimuth from scanner data")}
    for src, g in dt.groupby("azimuth_source"):
        mk, col, lab = sty.get(src, ("x", "k", src))
        x = 0.5 * (g["lo"] + g["hi"]) + {"all": 0.0, "dataset": -2.0}.get(src, 2.0)
        if src == "all":
            ax.errorbar(x, g["gain_rel_db"], yerr=g["sd_db"] / np.sqrt(g["n"]) * 1.96, fmt=mk + "-", ms=4,
                        color=col, lw=1.2, capsize=2, label=lab + " (95% CI)")
        else:
            ax.plot(x, g["gain_rel_db"], mk, ms=3.5, color=col, alpha=0.8, label=lab)
    ax.set_xlim(0, 180)
    ax.set_ylim(-32, 5)
    ax.set_xticks(range(0, 181, 30))
    ax.set_xlabel("angle between bin bearing and cell azimuth (deg)")
    ax.set_ylabel("relative gain (dB)")
    ax.legend(loc="lower left", fontsize=7)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def fig_site_maps(plt, out, sel, best, model, v, path, ncols=4):
    import matplotlib.patches as mpatches
    from matplotlib.collections import PatchCollection
    sites = [s for s in sel["sites"] if ((best["site"] == s["label"]) & (best["variant"] == v)).any()]
    n = len(sites)
    nrows = math.ceil(n / ncols)
    fig, axes = plt.subplots(nrows, ncols, figsize=(6.3, 1.62 * nrows + 0.5), squeeze=False)
    sc = None
    for ax, s in zip(axes.ravel(), sites):
        d = os.path.join(out, "sites", s["label"])
        bp = os.path.join(d, "base", "boxes.csv")
        if os.path.exists(bp):
            bx = pd.read_csv(bp)
            bx = bx[bx["kind"] == "building"]
            rects = [mpatches.Rectangle((r.cx - r.sx / 2, r.cy - r.sy / 2), r.sx, r.sy) for r in bx.itertuples()]
            pcol = PatchCollection(rects, cmap="Greys", lw=0)
            pcol.set_array(np.clip(bx["z1"].to_numpy(), 0, 40))
            pcol.set_clim(-15, 45)
            ax.add_collection(pcol)
        g = best[(best["site"] == s["label"]) & (best["variant"] == v) & (best["model"] == model)]
        sc = ax.scatter(g["x"], g["y"], c=g["e"], cmap="coolwarm", vmin=-20, vmax=20, s=1.6, lw=0, zorder=3)
        ax.plot(0, 0, marker="^", color="k", ms=5, zorder=4)
        meta = json.load(open(os.path.join(d, "base", "site_meta.json"), encoding="utf-8"))
        for c in s["cells"]:
            if c.get("azimuth_deg") is None:
                continue
            yaw = math.radians((90.0 - c["azimuth_deg"]) - meta["frame"]["rotation_deg"])
            ax.annotate("", xy=(170 * math.cos(yaw), 170 * math.sin(yaw)), xytext=(0, 0),
                        arrowprops=dict(arrowstyle="->", lw=0.8, color="k"), zorder=4)
        h = 620
        ax.set_xlim(-h, h)
        ax.set_ylim(-h, h)
        ax.set_aspect("equal")
        ax.set_xticks([])
        ax.set_yticks([])
        ax.grid(False)
        ax.set_title(f"{s['label']} ({s['cls']})", fontsize=7.5, pad=2)
    for ax in axes.ravel()[n:]:
        ax.axis("off")
    fig.subplots_adjust(wspace=0.04, hspace=0.18, right=0.88)
    if sc is not None:
        cax = fig.add_axes([0.9, 0.2, 0.015, 0.6])
        cb = fig.colorbar(sc, cax=cax)
        cb.set_label(f"error $e$ (dB), {LABEL[model]}", fontsize=8)
    fig.savefig(path, dpi=300)
    plt.close(fig)


# --------------------------------------------------------------------------------------
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default="out/vienna")
    ap.add_argument("--map-model", default="3gpp_uma", help="model shown in the per-site error maps")
    a = ap.parse_args(argv)
    res = os.path.join(a.out, "results")
    tdir = os.path.join(a.out, "latex", "tables")
    fdir = os.path.join(a.out, "latex", "figures")
    for p in (res, tdir, fdir):
        os.makedirs(p, exist_ok=True)

    sel, best, cells = assemble(a.out)
    best.to_csv(os.path.join(res, "per_point_best.csv"), index=False, float_format="%.3f")
    cells.to_csv(os.path.join(res, "per_point_cell.csv"), index=False, float_format="%.3f")
    mt = pd.concat([metric_table(best, "best"), metric_table(cells, "cell")], ignore_index=True)
    mt.to_csv(os.path.join(res, "metrics.csv"), index=False, float_format="%.4f")
    dt = directivity_table(cells)
    dt.to_csv(os.path.join(res, "directivity.csv"), index=False, float_format="%.3f")
    psum = pd.read_csv(os.path.join(a.out, "points_summary.csv"))
    for s in sel["sites"]:
        mp = os.path.join(a.out, "sites", s["label"], "base", "site_meta.json")
        if os.path.exists(mp):
            s["boxes"] = json.load(open(mp, encoding="utf-8"))["counts"]["building_boxes"]
    xparts = [pd.read_csv(p) for p in sorted(glob.glob(os.path.join(a.out, "sites", "*", "crosscheck.csv")))]
    xc = pd.concat(xparts, ignore_index=True) if xparts else None
    if xc is not None:
        xc.to_csv(os.path.join(res, "crosscheck.csv"), index=False, float_format="%.6f")
    done = set(best["site"].unique())
    sel_done = dict(sel, sites=[s for s in sel["sites"] if s["label"] in done])

    tabs = {
        "vienna_sites": tex_sites(
            sel_done, psum, "Vienna n78 sites used for the validation and their Gazebo worlds. BCF: building coverage "
            "fraction within 300\\,m; $\\bar{h}_\\mathrm{b}$: mean building height; $\\Delta z$: terrain relief "
            "(95th minus 5th percentile of the ground height within 600\\,m); $h_\\mathrm{BS}$: antenna height; "
            "Cells: n78 sectors of the gNB (in brackets: sectors with an azimuth from the dataset); Boxes: AABB "
            "obstacles in the world; Bins: 10\\,m measurement bins; LOS: share of bins with geometric line of sight; "
            "$\\tilde{d}$: median gNB--bin distance.", "tab:vienna_sites"),
        "vienna_results": tex_results(
            mt, "Plugin path loss versus measured path loss in the thesis configuration (omnidirectional gNBs, "
            "original ray tracer), best-serving cell per 10\\,m bin, all sites pooled. Valid: share of bins with a "
            "prediction above the plugin's $-150$\\,dBm floor; $\\hat{C}$: effective antenna gain implied by the "
            "model; ME, MAE, RMSE, SD: mean, mean absolute, root-mean-square error and standard deviation of the "
            "error after a leave-one-site-out offset; Corr.: Pearson correlation; $\\pm$6\\,dB: share of bins within "
            "6\\,dB; Acc.: Eq.~(4.1).", "tab:vienna_results"),
        "vienna_losnlos": tex_losnlos(
            mt, "Error statistics of the thesis configuration split by geometric line of sight between the gNB "
            "antenna and the bin in the Gazebo world (best-serving cell, leave-one-site-out offset). A superscript "
            "gives the share of valid bins where it is below 100\\,\\%.", "tab:vienna_losnlos"),
        "vienna_variants": tex_variants(
            mt, "Effect of the opt-in plugin extensions (best-serving cell). Thesis: omnidirectional gNBs and the "
            "original single-bounce ray tracer; Strict refl.: reflections only from front faces with both legs "
            "unobstructed; Sector pattern: TR~38.901 pattern (HPBW 65$^\\circ$, 30\\,dB) at each cell's azimuth. "
            "A superscript gives the share of valid bins where it is below 100\\,\\%.", "tab:vienna_variants"),
        "vienna_cells": tex_cells(
            mt, "Antenna model: error SD (dB) and correlation for the best-serving cell and for every detected "
            "cell, with omnidirectional gNBs and with the TR~38.901 sector pattern (original ray tracer in both).",
            "tab:vienna_cells"),
        "vienna_persite": tex_persite(
            mt, sel_done, "Error SD (ME) in dB per site, thesis configuration, best-serving cell, leave-one-site-out "
            "offset. $^\\ast$: statistics over the valid bins only.", "tab:vienna_persite"),
    }
    for k, txt in tabs.items():
        with open(os.path.join(tdir, k + ".tex"), "w") as fh:
            fh.write(txt)

    plt = setup_mpl()
    fig_scatter(plt, best, "base", os.path.join(fdir, "vienna_scatter.pdf"))
    fig_cdf(plt, best, os.path.join(fdir, "vienna_error_cdf.pdf"),
            variants=[v for v in ("base", "ext") if (best["variant"] == v).any()])
    fig_distance(plt, best, "base", os.path.join(fdir, "vienna_error_distance.pdf"))
    fig_directivity(plt, dt, os.path.join(fdir, "vienna_directivity.pdf"))
    fig_site_maps(plt, a.out, sel_done, best, a.map_model, "base", os.path.join(fdir, "vienna_site_maps.pdf"))

    summ = {"sites": [{k: s.get(k) for k in ("label", "gnb_id", "cls", "bcf", "h_mean", "h_est", "h_used", "boxes",
                                             "relief_m")} for s in sel_done["sites"]],
            "dropped_sites": [s["label"] for s in sel["sites"] if s["label"] not in done] + [
                d.get("label") for d in sel.get("dropped", [])],
            "n_points_best": int(best[(best["variant"] == "base") & (best["model"] == "3gpp_uma")].shape[0]),
            "n_points_cell": int(cells[(cells["variant"] == "base") & (cells["model"] == "3gpp_uma")].shape[0]),
            "height_fixes": sel.get("height_fixes", []),
            "crosscheck_max_abs_diff_db": None if xc is None else float(xc["max_abs_diff_db"].max()),
            "crosscheck_rows": None if xc is None else int(xc["n"].sum())}
    with open(os.path.join(res, "summary.json"), "w") as fh:
        json.dump(summ, fh, indent=1, default=str)
    show = mt[(mt["group"].isin(["all", "LOS", "NLOS"]))][["aggregation", "variant", "model", "group", "n_all", "valid",
                                                           "C", "me", "mae", "rmse", "sd", "r", "w6", "acc"]]
    pd.set_option("display.width", 250)
    print(show.round(2).to_string(index=False))
    print(dt.round(2).to_string(index=False))
    print(json.dumps(summ, indent=1, default=str))


if __name__ == "__main__":
    main()
