#!/usr/bin/env python3
"""
analyze.py - metrics, LaTeX tables and figures for the Vienna drive-test validation.

  python3 validation/vienna/analyze.py --out out/vienna

Error definition (thesis Algorithm 1 / Eq. 4.1 convention, path-loss domain):
  e = PL_sim - PL_ref,   PL_sim = P_tx - P_RX(plugin),   PL_ref = L_meas + C
  L_meas = P_ref - RSRP is the measured coupling loss (it still contains the antenna gains),
  C = G_tx + G_rx is one unknown constant per model and configuration. C is estimated
  leave-one-site-out: the value used for a site is the mean of (PL_sim - L_meas) over all
  OTHER sites, so no site is scored with an offset fitted on its own data.
Two aggregations:
  best  - per 10 m bin, the strongest measured cell of the site versus the strongest predicted
          cell of the same site (what the heatmap shows: best-server coverage)
  cell  - every (bin, cell) local mean versus the prediction for that cell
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
VARIANT_LABEL = {"base": "Thesis configuration", "ext": "Extended configuration"}
DIST_EDGES = [50, 100, 150, 200, 300, 400, 500, 600]


# --------------------------------------------------------------------------------------
# assembly
# --------------------------------------------------------------------------------------
def assemble(out):
    sel = json.load(open(os.path.join(out, "sites_selected.json"), encoding="utf-8"))
    cells_all, best_all = [], []
    for s in sel["sites"]:
        d = os.path.join(out, "sites", s["label"])
        if not os.path.exists(os.path.join(d, "pred_base.csv")):
            print(f"  {s['label']}: no predictions, skipped")
            continue
        pts = pd.read_csv(os.path.join(d, "points.csv"))
        meas = pd.read_csv(os.path.join(d, "meas.csv"))
        prefs = {c["pci"]: c["pref_dbm"] for c in s["cells"] if c.get("pref_dbm") is not None}
        fill = float(np.median(list(prefs.values()))) if prefs else np.nan
        pref_of = {c["pci"]: prefs.get(c["pci"], fill) for c in s["cells"]}
        info = dict(site=s["label"], cls=s["cls"])
        for v in ("base", "ext"):
            p = os.path.join(d, f"pred_{v}.csv")
            if not os.path.exists(p):
                continue
            pred = pd.read_csv(p)
            pred["pl_sim"] = P_TX - pred["signal_dbm"]
            pred["floored"] = pred["signal_dbm"] <= -149.99
            # ---- per cell
            m = meas.merge(pred[["point_id", "model", "gnb_name", "pl_sim", "floored"]],
                           left_on=["point_id", f"gnb_{v}"], right_on=["point_id", "gnb_name"])
            m = m.merge(pts[["point_id", "x", "y", "d2d_m", "bearing_deg", "los", "walls"]], on="point_id")
            m["e_raw"] = m["pl_sim"] - m["L_db"]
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
            b = b.merge(pts[["point_id", "x", "y", "d2d_m", "bearing_deg", "los", "walls"]], on="point_id")
            b = b.assign(variant=v, **info)
            best_all.append(b)
    cells = pd.concat(cells_all, ignore_index=True)
    best = pd.concat(best_all, ignore_index=True)
    cells = cells.dropna(subset=["L_db", "pl_sim"])
    best = best.dropna(subset=["L_db", "pl_sim"])
    return sel, calibrate(best), calibrate(cells)


_NAME_CACHE = {}


def _plugin_name(site_dir, v, pci):
    key = (site_dir, v)
    if key not in _NAME_CACHE:
        meta = json.load(open(os.path.join(site_dir, v, "site_meta.json"), encoding="utf-8"))
        _NAME_CACHE[key] = {str(x["site_id"]): x["plugin_names"][0] for x in meta["sites"]}
    return _NAME_CACHE[key].get(f"c{pci}")


def calibrate(df):
    """Leave-one-site-out estimate of the constant C per (variant, model).

    Bins where the plugin returned its -150 dBm floor carry no path-loss value (the model predicts
    no usable signal); they are counted in `valid` but excluded from C and from the error metrics."""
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
    v = g[~g["floored"].astype(bool)]
    e = v["e"].to_numpy(float)
    n = len(e)
    if n_all < 3:
        return None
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


# --------------------------------------------------------------------------------------
# LaTeX
# --------------------------------------------------------------------------------------
def f1(v):
    return "--" if v is None or not np.isfinite(v) else f"{v:.1f}"


def f2(v):
    return "--" if v is None or not np.isfinite(v) else f"{v:.2f}"


def fs(v):
    return "--" if v is None or not np.isfinite(v) else f"{v:+.1f}"


def pick(mt, agg, v, model, group="all"):
    r = mt[(mt["aggregation"] == agg) & (mt["variant"] == v) & (mt["model"] == model) & (mt["group"] == group)]
    return None if r.empty else r.iloc[0]


def models_present(mt):
    have = set(mt["model"])
    return [m for m in MODEL_ORDER if m in have]


def tex_results(mt, agg, label, caption):
    L = ["\\begin{table}[htbp]", "\\centering", "\\small", "\\setlength{\\tabcolsep}{4pt}",
         f"\\caption{{{caption}}}", f"\\label{{{label}}}",
         "\\begin{tabular}{llrrrrrrrrr}", "\\toprule",
         "Configuration & Model & Valid & $\\hat{C}$ & ME & MAE & RMSE & SD & Corr. & $\\pm$6\\,dB & Acc. \\\\",
         " & & (\\%) & (dB) & (dB) & (dB) & (dB) & (dB) & & (\\%) & (\\%) \\\\", "\\midrule"]
    ms = models_present(mt)
    for vi, v in enumerate(("base", "ext")):
        if vi:
            L.append("\\midrule")
        first = True
        for model in ms:
            r = pick(mt, agg, v, model)
            if r is None:
                continue
            cfg = f"\\multirow{{{len(ms)}}}{{*}}{{\\shortstack[l]{{{VARIANT_LABEL[v].replace(' configuration', '')}\\\\configuration}}}}" if first else ""
            first = False
            w6 = "--" if not np.isfinite(r.w6) else f"{r.w6:.0f}"
            L.append(f"{cfg} & {LABEL[model]} & {r.valid:.0f} & {f1(r.C)} & {fs(r.me)} & {f1(r.mae)} & {f1(r.rmse)} & "
                     f"{f1(r.sd)} & {f2(r.r)} & {w6} & {f1(r.acc)} \\\\")
    L += ["\\bottomrule", "\\end{tabular}", "\\end{table}"]
    return "\n".join(L) + "\n"


def tex_losnlos(mt, agg, label, caption):
    ms = models_present(mt)
    L = ["\\begin{table}[htbp]", "\\centering", "\\small", "\\setlength{\\tabcolsep}{4pt}",
         f"\\caption{{{caption}}}", f"\\label{{{label}}}",
         "\\begin{tabular}{llrrrrrr}", "\\toprule",
         " & & \\multicolumn{3}{c}{LOS} & \\multicolumn{3}{c}{NLOS} \\\\",
         "\\cmidrule(lr){3-5}\\cmidrule(lr){6-8}",
         "Configuration & Model & ME (dB) & MAE (dB) & SD (dB) & ME (dB) & MAE (dB) & SD (dB) \\\\", "\\midrule"]
    for vi, v in enumerate(("base", "ext")):
        if vi:
            L.append("\\midrule")
        first = True
        for model in ms:
            a, b = pick(mt, agg, v, model, "LOS"), pick(mt, agg, v, model, "NLOS")
            if a is None and b is None:
                continue
            cfg = f"\\multirow{{{len(ms)}}}{{*}}{{\\shortstack[l]{{{VARIANT_LABEL[v].replace(' configuration', '')}\\\\configuration}}}}" if first else ""
            first = False
            ca = (fs(a.me), f1(a.mae), f1(a.sd)) if a is not None else ("--",) * 3
            cb = (fs(b.me), f1(b.mae), f1(b.sd)) if b is not None else ("--",) * 3
            L.append(f"{cfg} & {LABEL[model]} & {' & '.join(ca)} & {' & '.join(cb)} \\\\")
    L += ["\\bottomrule", "\\end{tabular}", "\\end{table}"]
    return "\n".join(L) + "\n"


def tex_persite(mt, agg, sel, label, caption, v):
    ms = models_present(mt)
    L = ["\\begin{table}[htbp]", "\\centering", "\\small", "\\setlength{\\tabcolsep}{4pt}",
         f"\\caption{{{caption}}}", f"\\label{{{label}}}",
         "\\begin{tabular}{ll r " + "r" * len(ms) + "}", "\\toprule",
         "Site & Morphology & $N$ & " + " & ".join(LABEL[m] for m in ms) + " \\\\", "\\midrule"]
    for s in sel["sites"]:
        cells = []
        n = None
        for model in ms:
            r = pick(mt, agg, v, model, f"site={s['label']}")
            cells.append("--" if r is None or not np.isfinite(r.sd) else f"{r.sd:.1f}/{r.me:+.1f}")
            n = n or (None if r is None else int(r.n_all))
        if n is None:
            continue
        L.append(f"{s['label']} & {s['cls']} & {n} & " + " & ".join(cells) + " \\\\")
    L.append("\\midrule")
    cells, n = [], None
    for model in ms:
        r = pick(mt, agg, v, model)
        cells.append("--" if r is None or not np.isfinite(r.sd) else f"{r.sd:.1f}/{r.me:+.1f}")
        n = n or (None if r is None else int(r.n_all))
    L.append(f"All & & {n} & " + " & ".join(cells) + " \\\\")
    L += ["\\bottomrule", "\\end{tabular}", "\\end{table}"]
    return "\n".join(L) + "\n"


def tex_cells(mt_cell, mt_best, label, caption):
    ms = models_present(mt_cell)
    L = ["\\begin{table}[htbp]", "\\centering", "\\small", "\\setlength{\\tabcolsep}{4pt}",
         f"\\caption{{{caption}}}", f"\\label{{{label}}}",
         "\\begin{tabular}{lrrrrrrrr}", "\\toprule",
         " & \\multicolumn{4}{c}{Best server per bin} & \\multicolumn{4}{c}{Every cell per bin} \\\\",
         "\\cmidrule(lr){2-5}\\cmidrule(lr){6-9}",
         " & \\multicolumn{2}{c}{Omni (thesis)} & \\multicolumn{2}{c}{Sector (ext.)} "
         "& \\multicolumn{2}{c}{Omni (thesis)} & \\multicolumn{2}{c}{Sector (ext.)} \\\\",
         "\\cmidrule(lr){2-3}\\cmidrule(lr){4-5}\\cmidrule(lr){6-7}\\cmidrule(lr){8-9}",
         "Model & SD & Corr. & SD & Corr. & SD & Corr. & SD & Corr. \\\\", "\\midrule"]
    for model in ms:
        vals = []
        for mt, agg in ((mt_best, "best"), (mt_cell, "cell")):
            for v in ("base", "ext"):
                r = pick(mt, agg, v, model)
                vals += ["--", "--"] if r is None else [f1(r.sd), f2(r.r)]
        L.append(f"{LABEL[model]} & " + " & ".join(vals) + " \\\\")
    L += ["\\bottomrule", "\\end{tabular}", "\\end{table}"]
    return "\n".join(L) + "\n"


def tex_sites(sel, psum, label, caption):
    ps = psum.set_index("site") if psum is not None else None
    L = ["\\begin{table}[htbp]", "\\centering", "\\small", "\\setlength{\\tabcolsep}{4pt}",
         f"\\caption{{{caption}}}", f"\\label{{{label}}}",
         "\\begin{tabular}{llrrrrrrrrr}", "\\toprule",
         "Site & Morphology & BCF & $\\bar{h}_\\mathrm{b}$ & $\\Delta z$ & $h_\\mathrm{BS}$ & Cells & Boxes & Bins & LOS & $\\tilde{d}$ \\\\",
         " & & (\\%) & (m) & (m) & (m) & & & & (\\%) & (m) \\\\", "\\midrule"]
    for s in sel["sites"]:
        if ps is None or s["label"] not in ps.index:
            continue
        p = ps.loc[s["label"]]
        h = f"{s['h_used']:.0f}" + ("$^\\dagger$" if abs(s["h_used"] - s["h_est"]) > 0.05 else "")
        L.append(f"{s['label']} & {s['cls']} & {100 * s['bcf']:.0f} & {s['h_mean']:.1f} & {s.get('relief_m') or 0:.0f} & {h} & "
                 f"{len(s['cells'])} & "
                 f"{int(s.get('boxes', 0))} & {int(p['points'])} & {100 * p['los_frac']:.0f} & {p['d_med']:.0f} \\\\")
    L += ["\\bottomrule", "\\end{tabular}", "\\end{table}"]
    return "\n".join(L) + "\n"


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


def fig_scatter(plt, df, v, path):
    ms = [m for m in MODEL_ORDER if m in set(df["model"])]
    fig, axes = plt.subplots(2, 3, figsize=(6.3, 4.4), sharex=True, sharey=True)
    df = df[~df["floored"].astype(bool)]
    lo = np.nanpercentile(np.r_[df["pl_ref"], df["pl_sim"]], 0.5) - 3
    hi = np.nanpercentile(np.r_[df["pl_ref"], df["pl_sim"]], 99.5) + 3
    for ax, model in zip(axes.ravel(), ms):
        g = df[(df["variant"] == v) & (df["model"] == model)]
        for los, col, lab in ((1, "#1f77b4", "LOS"), (0, "#d62728", "NLOS")):
            gg = g[g["los"] == los]
            ax.scatter(gg["pl_ref"], gg["pl_sim"], s=2, alpha=0.35, color=col, label=lab, rasterized=True)
        ax.plot([lo, hi], [lo, hi], "k-", lw=0.8)
        ax.plot([lo, hi], [lo + 6, hi + 6], "k:", lw=0.6)
        ax.plot([lo, hi], [lo - 6, hi - 6], "k:", lw=0.6)
        m = metrics(g)
        ax.set_title(f"{LABEL[model]}\nSD {m['sd']:.1f} dB, Corr. {m['r']:.2f}" if m else LABEL[model])
        ax.set_xlim(lo, hi)
        ax.set_ylim(lo, hi)
        ax.set_aspect("equal")
    for ax in axes[1]:
        ax.set_xlabel("measured PL (dB)")
    for ax in axes[:, 0]:
        ax.set_ylabel("simulated PL (dB)")
    axes[0, 0].legend(loc="upper left", markerscale=4, frameon=True)
    for ax in axes.ravel()[len(ms):]:
        ax.axis("off")
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def fig_cdf(plt, df, path):
    fig, ax = plt.subplots(1, 1, figsize=(6.3, 2.9))
    for model in [m for m in MODEL_ORDER if m in set(df["model"])]:
        for v, ls in (("base", "-"), ("ext", "--")):
            g = df[(df["variant"] == v) & (df["model"] == model)]
            if g.empty:
                continue
            e = np.sort(np.abs(g["e"].dropna().to_numpy()))
            if not len(e):
                continue
            # CDF over ALL bins: floor-clipped bins (no prediction) count as errors beyond the axis
            ax.plot(e, np.arange(1, len(e) + 1) / len(g), ls, color=COLORS[model], lw=1.2,
                    label=f"{LABEL[model]} ({'thesis' if v == 'base' else 'extended'})")
    ax.axvline(6, color="k", lw=0.7, ls=":")
    ax.set_xlim(0, 30)
    ax.set_xlabel("absolute error $|e|$ (dB)")
    ax.set_ylabel("CDF")
    ax.legend(ncol=2, loc="lower right")
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def fig_distance(plt, df, v, path):
    fig, ax = plt.subplots(1, 1, figsize=(6.3, 2.8))
    ms = [m for m in MODEL_ORDER if m in set(df["model"])]
    w = 0.8 / len(ms)
    for k, model in enumerate(ms):
        g = df[(df["variant"] == v) & (df["model"] == model)]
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
    ax.set_xlabel("2D distance to the gNB (m)")
    ax.set_ylabel("error $e$ (dB), mean $\\pm$ SD")
    ax.legend(ncol=3, loc="best")
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def fig_site_maps(plt, out, sel, best, model, v, path, ncols=3):
    sites = [s for s in sel["sites"] if (best["site"] == s["label"]).any()]
    n = len(sites)
    nrows = math.ceil(n / ncols)
    fig, axes = plt.subplots(nrows, ncols, figsize=(6.3, 2.25 * nrows + 0.3), squeeze=False)
    import matplotlib.patches as mpatches
    sc = None
    for ax, s in zip(axes.ravel(), sites):
        d = os.path.join(out, "sites", s["label"])
        bx = pd.read_csv(os.path.join(d, "base", "boxes.csv"))
        bx = bx[bx["kind"] == "building"]
        for _, b in bx.iterrows():
            ax.add_patch(mpatches.Rectangle((b.cx - b.sx / 2, b.cy - b.sy / 2), b.sx, b.sy, lw=0,
                                            color=plt.cm.Greys(0.25 + 0.6 * min(b.z1, 40) / 40)))
        g = best[(best["site"] == s["label"]) & (best["variant"] == v) & (best["model"] == model)]
        sc = ax.scatter(g["x"], g["y"], c=g["e"], cmap="coolwarm", vmin=-15, vmax=15, s=3, lw=0, zorder=3)
        ax.plot(0, 0, marker="^", color="k", ms=6, zorder=4)
        meta = json.load(open(os.path.join(d, "ext", "site_meta.json"), encoding="utf-8"))
        for c in s["cells"]:
            if c.get("azimuth_deg") is None:
                continue
            yaw = math.radians((90.0 - c["azimuth_deg"]) - meta["frame"]["rotation_deg"])
            ax.annotate("", xy=(120 * math.cos(yaw), 120 * math.sin(yaw)), xytext=(0, 0),
                        arrowprops=dict(arrowstyle="->", lw=0.9, color="k"), zorder=4)
        h = 620
        ax.set_xlim(-h, h)
        ax.set_ylim(-h, h)
        ax.set_aspect("equal")
        ax.set_xticks([])
        ax.set_yticks([])
        ax.grid(False)
        ax.set_title(f"{s['label']} ({s['cls']})", fontsize=8)
    for ax in axes.ravel()[n:]:
        ax.axis("off")
    if sc is not None:
        cb = fig.colorbar(sc, ax=axes.ravel().tolist(), shrink=0.8, pad=0.02)
        cb.set_label(f"error $e$ (dB), {LABEL[model]}")
    fig.savefig(path)
    plt.close(fig)


def fig_overview(plt, out, sel, path):
    rank = pd.read_csv(os.path.join(out, "site_ranking.csv"))
    fig, ax = plt.subplots(1, 1, figsize=(6.3, 4.6))
    ax.scatter(rank["lon"], rank["lat"], s=6 + rank["bins"] / 40.0, color="#bbbbbb", lw=0, label="estimated n78 gNBs")
    mk = {"dense urban": ("s", "#d62728"), "urban": ("o", "#ff7f0e"), "suburban": ("D", "#2ca02c")}
    done = set()
    for s in sel["sites"]:
        m, c = mk.get(s["cls"], ("o", "k"))
        ax.scatter([s["lon"]], [s["lat"]], marker=m, color=c, s=40, edgecolor="k", lw=0.6, zorder=3,
                   label=s["cls"] if s["cls"] not in done else None)
        done.add(s["cls"])
        ax.annotate(s["label"], (s["lon"], s["lat"]), xytext=(4, 4), textcoords="offset points", fontsize=8)
    ax.plot(16.37317, 48.20849, "k*", ms=8, label="Stephansplatz")
    ax.set_xlabel("longitude (deg)")
    ax.set_ylabel("latitude (deg)")
    ax.set_aspect(1.0 / math.cos(math.radians(48.2)))
    ax.legend(loc="best")
    fig.tight_layout()
    fig.savefig(path)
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
    mt_b = metric_table(best, "best")
    mt_c = metric_table(cells, "cell")
    mt = pd.concat([mt_b, mt_c], ignore_index=True)
    mt.to_csv(os.path.join(res, "metrics.csv"), index=False, float_format="%.4f")
    psum = pd.read_csv(os.path.join(a.out, "points_summary.csv")) if os.path.exists(
        os.path.join(a.out, "points_summary.csv")) else None
    for s in sel["sites"]:
        mp = os.path.join(a.out, "sites", s["label"], "base", "site_meta.json")
        if os.path.exists(mp):
            s["boxes"] = json.load(open(mp, encoding="utf-8"))["counts"]["building_boxes"]
    xparts = [pd.read_csv(p) for p in sorted(glob.glob(os.path.join(a.out, "sites", "*", "crosscheck.csv")))]
    xc = pd.concat(xparts, ignore_index=True) if xparts else None
    if xc is not None:
        xc.to_csv(os.path.join(res, "crosscheck.csv"), index=False, float_format="%.6f")

    with open(os.path.join(tdir, "vienna_sites.tex"), "w") as fh:
        fh.write(tex_sites(sel, psum, "tab:vienna_sites",
                           "Selected n78 sites of the Vienna drive-test dataset and their Gazebo worlds. BCF: building "
                           "coverage fraction within 300\\,m; $\\bar{h}_\\mathrm{b}$: mean building height; "
                           "$\\Delta z$: terrain relief (95th$-$5th percentile of the ground height within 600\\,m); "
                           "$h_\\mathrm{BS}$: antenna height used ($^\\dagger$raised to 3\\,m above the host roof); "
                           "Boxes: AABB obstacles in the world; Bins: 10\\,m local-mean measurement bins; "
                           "LOS: share of bins with geometric line of sight; $\\tilde{d}$: median 2D distance."))
    with open(os.path.join(tdir, "vienna_results.tex"), "w") as fh:
        fh.write(tex_results(mt, "best", "tab:vienna_results",
                             "Simulated versus measured path loss for the best-serving cell of each site (10\\,m "
                             "bins, all sites pooled). $\\hat{C}$: fitted effective antenna gain (mean of "
                             "PL$_\\mathrm{sim}-L_\\mathrm{meas}$); all other columns use a leave-one-site-out "
                             "estimate of $C$. ME: mean error; SD: standard deviation of the error; Corr.: Pearson "
                             "correlation; Acc.: Eq.~(4.1)."))
    with open(os.path.join(tdir, "vienna_losnlos.tex"), "w") as fh:
        fh.write(tex_losnlos(mt, "best", "tab:vienna_losnlos",
                             "Error statistics split by geometric line of sight between the gNB and the bin "
                             "(best-serving cell, leave-one-site-out offset)."))
    with open(os.path.join(tdir, "vienna_persite.tex"), "w") as fh:
        fh.write(tex_persite(mt, "best", sel, "tab:vienna_persite",
                             "Per-site error SD / ME (dB) of the thesis configuration (best-serving cell, "
                             "leave-one-site-out offset).", "base"))
    with open(os.path.join(tdir, "vienna_persite_ext.tex"), "w") as fh:
        fh.write(tex_persite(mt, "best", sel, "tab:vienna_persite_ext",
                             "Per-site error SD / ME (dB) of the extended configuration (best-serving cell, "
                             "leave-one-site-out offset).", "ext"))
    with open(os.path.join(tdir, "vienna_cells.tex"), "w") as fh:
        fh.write(tex_cells(mt, mt, "tab:vienna_cells",
                           "Effect of the antenna model: error SD (dB) and correlation for the best-serving cell "
                           "and for every detected cell, with omnidirectional antennas (thesis) and the "
                           "TR~38.901 sector pattern at the estimated azimuths (extended)."))

    plt = setup_mpl()
    fig_scatter(plt, best, "base", os.path.join(fdir, "vienna_scatter_base.pdf"))
    fig_scatter(plt, best, "ext", os.path.join(fdir, "vienna_scatter_ext.pdf"))
    fig_cdf(plt, best, os.path.join(fdir, "vienna_error_cdf.pdf"))
    fig_distance(plt, best, "base", os.path.join(fdir, "vienna_error_distance.pdf"))
    fig_site_maps(plt, a.out, sel, best, a.map_model, "base", os.path.join(fdir, "vienna_site_maps.pdf"))
    fig_overview(plt, a.out, sel, os.path.join(fdir, "vienna_overview.pdf"))

    summ = {"sites": [{k: s.get(k) for k in ("label", "gnb", "cls", "bcf", "h_mean", "h_est", "h_used", "boxes")}
                      for s in sel["sites"]],
            "n_points_best": int(best[(best["variant"] == "base") & (best["model"] == "3gpp_uma")].shape[0]),
            "n_points_cell": int(cells[(cells["variant"] == "base") & (cells["model"] == "3gpp_uma")].shape[0]),
            "height_fixes": sel.get("height_fixes", []),
            "crosscheck_max_abs_diff_db": None if xc is None else float(xc["max_abs_diff_db"].max()),
            "crosscheck_points": None if xc is None else int(xc.groupby(["site", "variant", "model"])["n"].max().sum())}
    with open(os.path.join(res, "summary.json"), "w") as fh:
        json.dump(summ, fh, indent=1, default=str)
    show = mt[(mt["group"].isin(["all", "LOS", "NLOS"]))][["aggregation", "variant", "model", "group", "n", "C", "me",
                                                           "mae", "rmse", "sd", "r", "w6", "acc", "valid"]]
    print(show.round(2).to_string(index=False))
    print(json.dumps(summ, indent=1, default=str))


if __name__ == "__main__":
    main()
