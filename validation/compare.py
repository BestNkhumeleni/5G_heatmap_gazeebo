#!/usr/bin/env python3
"""
compare.py - validation metrics: measured RSRP (local means from prepare_measurements.py) versus
HeatmapPlugin predictions (query_plugin.py or offline_models.py).

For every model it reports, overall / per site / LOS vs NLOS / per distance bin:
  bias (mean of pred - meas), MAE, RMSE, std of the error, Pearson r, Spearman rho,
  share within +-6 dB and +-10 dB, regression slope, and the same after removing the bias
  ("offset-calibrated": the unknown SSB EPRE + beam gain is one constant per site, so the
  calibrated std/RMSE is the fair measure of how well the model captures the spatial shape).
Optional --sector-pattern adds the 3GPP TR 38.901 horizontal sector pattern
  A(phi) = -min(12 (phi/HPBW)^2, Am)  (best of the site's sector azimuths)
to the plugin's omni prediction, since real macro sites are 3-sector.

  python3 compare.py --world-dir worlds/vienna_dense_core --pred worlds/vienna_dense_core/pred_plugin.csv
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import gnbs_from_plugin_params, load_meta, load_obstacles, load_plugin_params, obstacles_to_arrays  # noqa: E402
from offline_models import walls_and_los  # noqa: E402

DIST_BINS = [0, 100, 200, 400, 800, 1600, 1e9]


def rankdata(a):
    order = np.argsort(a, kind="mergesort")
    r = np.empty(len(a))
    r[order] = np.arange(len(a))
    vals = a[order]
    i = 0
    while i < len(a):
        j = i
        while j + 1 < len(a) and vals[j + 1] == vals[i]:
            j += 1
        if j > i:
            r[order[i:j + 1]] = 0.5 * (i + j)
        i = j + 1
    return r


def metrics(pred, meas):
    e = pred - meas
    n = len(e)
    if n == 0:
        return None
    m = {"n": n, "bias_db": e.mean(), "mae_db": np.abs(e).mean(), "rmse_db": math.sqrt((e ** 2).mean()),
         "std_db": e.std(ddof=1) if n > 1 else 0.0,
         "within6_pct": 100.0 * (np.abs(e) <= 6).mean(), "within10_pct": 100.0 * (np.abs(e) <= 10).mean()}
    ec = e - e.mean()
    m["mae_cal_db"] = np.abs(ec).mean()
    m["within6_cal_pct"] = 100.0 * (np.abs(ec) <= 6).mean()
    if n > 2 and pred.std() > 0 and meas.std() > 0:
        m["pearson_r"] = float(np.corrcoef(pred, meas)[0, 1])
        m["spearman_rho"] = float(np.corrcoef(rankdata(pred), rankdata(meas))[0, 1])
        m["slope"] = float(np.polyfit(pred, meas, 1)[0])
    else:
        m["pearson_r"] = m["spearman_rho"] = m["slope"] = float("nan")
    return m


def sector_gain(bearing, azimuths, hpbw=65.0, am=30.0):
    if not azimuths:
        return 0.0
    best = -am
    for az in azimuths:
        d = (bearing - az + 180.0) % 360.0 - 180.0
        best = max(best, -min(12.0 * (d / hpbw) ** 2, am))
    return best


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--world-dir", required=True)
    ap.add_argument("--points", help="default <world-dir>/query_points.csv")
    ap.add_argument("--pred", required=True, nargs="+", help="prediction CSV(s) (plugin and/or offline)")
    ap.add_argument("--label", nargs="+", help="labels for the prediction files")
    ap.add_argument("--sector-pattern", action="store_true",
                    help="post-apply the 3GPP sector pattern to OMNI predictions using site azimuths "
                         "(not needed for worlds built with make_world.py --sectors)")
    ap.add_argument("--hpbw", type=float, default=65.0)
    ap.add_argument("--am", type=float, default=30.0)
    ap.add_argument("--offset-db", type=float, default=0.0, help="constant added to all predictions")
    ap.add_argument("--min-meas", type=float, default=-140.0, help="ignore measured local means below this")
    ap.add_argument("--out", help="report folder (default <world-dir>/report)")
    a = ap.parse_args(argv)

    meta = load_meta(os.path.join(a.world_dir, "site_meta.json"))
    world = os.path.join(a.world_dir, meta["world_file"])
    out_dir = a.out or os.path.join(a.world_dir, "report")
    os.makedirs(out_dir, exist_ok=True)
    with open(a.points or os.path.join(a.world_dir, "query_points.csv"), newline="", encoding="utf-8") as fh:
        pts = [p for p in csv.DictReader(fh) if float(p["rsrp_dbm"]) >= a.min_meas]
    site_by_plugin = {s["plugin_name"]: s for s in meta["sites"]}
    site_by_id = {str(s["site_id"]): s for s in meta["sites"]}

    def names_for(p):
        """Plugin gNB names that belong to the point's site (several when the world has sectors)."""
        s = site_by_id.get(str(p["site_id"]))
        return (s.get("plugin_names") or [s["plugin_name"]]) if s else [p["plugin_name"]]

    # geometric LOS per point (same AABB test as the plugin)
    obs = load_obstacles(world)
    bmin, bmax = obstacles_to_arrays(obs)
    gnbs = {g["name"]: g for g in gnbs_from_plugin_params(load_plugin_params(world))}
    los_flag = {}
    for name, g in gnbs.items():
        sel = [p for p in pts if p["plugin_name"] == name]
        if not sel:
            continue
        rx = np.array([[float(p["x"]), float(p["y"]), float(p.get("rx_h") or meta.get("rx_height_m", 1.5))]
                       for p in sel])
        _w, los, _tr, _L, _pen = walls_and_los(np.array(g["pos"], float), rx, bmin, bmax)
        for p, l in zip(sel, los):
            los_flag[(p["x"], p["y"], name)] = bool(l)

    labels = a.label or [os.path.splitext(os.path.basename(f))[0] for f in a.pred]
    all_rows, summary = [], []
    for path, lab in zip(a.pred, labels):
        pred = {}
        with open(path, newline="", encoding="utf-8") as fh:
            for r in csv.DictReader(fh):
                v = float(r["signal_dbm"]) if r["signal_dbm"] not in ("", "nan") else float("nan")
                pred[(r["model"], f"{float(r['x']):.2f}", f"{float(r['y']):.2f}", r["gnb_name"])] = v
        models = sorted({k[0] for k in pred})
        for model in models:
            rec = []
            for p in pts:
                vals = [pred.get((model, f"{float(p['x']):.2f}", f"{float(p['y']):.2f}", nm)) for nm in names_for(p)]
                vals = [v for v in vals if v is not None and math.isfinite(v)]
                v = max(vals) if vals else None   # best sector of the site
                if v is None or v <= -149.9:
                    continue
                site = site_by_plugin.get(p["plugin_name"], {})
                g = sector_gain(float(p["bearing_deg"]), site.get("azimuths_deg", []), a.hpbw, a.am) \
                    if a.sector_pattern else 0.0
                rec.append(dict(site=p["site_id"], x=float(p["x"]), y=float(p["y"]), d=float(p["dist2d_m"]),
                                meas=float(p["rsrp_dbm"]), pred=v + g + a.offset_db, sector_db=g,
                                los=los_flag.get((p["x"], p["y"], p["plugin_name"]), None)))
            if not rec:
                continue
            P = np.array([r["pred"] for r in rec])
            M = np.array([r["meas"] for r in rec])
            groups = [("all", np.ones(len(rec), bool))]
            groups += [(f"site={s}", np.array([r["site"] == s for r in rec])) for s in sorted({r["site"] for r in rec})]
            groups += [("LOS", np.array([r["los"] is True for r in rec])),
                       ("NLOS", np.array([r["los"] is False for r in rec]))]
            D = np.array([r["d"] for r in rec])
            for lo, hi in zip(DIST_BINS[:-1], DIST_BINS[1:]):
                groups.append((f"d={lo:g}-{hi:g}m" if hi < 1e8 else f"d>{lo:g}m", (D >= lo) & (D < hi)))
            for gname, sel in groups:
                if sel.sum() < 2:
                    continue
                m = metrics(P[sel], M[sel])
                summary.append(dict(source=lab, model=model, group=gname, **{k: (round(v, 3) if isinstance(v, float)
                                                                                 else v) for k, v in m.items()}))
            for r in rec:
                all_rows.append(dict(source=lab, model=model, **r))

    if not summary:
        raise SystemExit("No overlapping points between measurements and predictions (check gnb names / x,y).")
    cols = ["source", "model", "group", "n", "bias_db", "mae_db", "rmse_db", "std_db", "mae_cal_db", "pearson_r",
            "spearman_rho", "slope", "within6_pct", "within10_pct", "within6_cal_pct"]
    with open(os.path.join(out_dir, "metrics.csv"), "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=cols)
        w.writeheader()
        w.writerows(summary)
    with open(os.path.join(out_dir, "per_point.csv"), "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(all_rows[0].keys()))
        w.writeheader()
        w.writerows(all_rows)

    lines = [f"# Validation report - {meta['name']}", "",
             f"Measurement bins: {len(pts)}  |  sector pattern: {'on (HPBW %g deg)' % a.hpbw if a.sector_pattern else 'off'}"
             f"  |  extra offset {a.offset_db:+g} dB", "",
             "bias = mean(pred - meas). Calibrated = after removing the bias (one constant per run).", "",
             "| source | model | n | bias dB | MAE dB | RMSE dB | std dB (=RMSE after calibration) | r | within 6 dB % |",
             "|---|---|---|---|---|---|---|---|---|"]
    for s in summary:
        if s["group"] == "all":
            lines.append(f"| {s['source']} | {s['model']} | {s['n']} | {s['bias_db']:+.1f} | {s['mae_db']:.1f} | "
                         f"{s['rmse_db']:.1f} | {s['std_db']:.1f} | {s['pearson_r']:.2f} | {s['within6_pct']:.0f} |")
    lines += ["", "Per-group breakdown (LOS/NLOS, distance, site) is in metrics.csv.", ""]
    with open(os.path.join(out_dir, "report.md"), "w", encoding="utf-8") as fh:
        fh.write("\n".join(lines))
    print("\n".join(lines))
    make_plots(all_rows, summary, out_dir, meta)
    print(f"wrote {out_dir}/metrics.csv, per_point.csv, report.md and plots")


def make_plots(rows, summary, out_dir, meta):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not installed - skipping plots")
        return
    keys = sorted({(r["source"], r["model"]) for r in rows})
    n = len(keys)
    cols = min(3, n)
    nrow = math.ceil(n / cols)
    fig, axes = plt.subplots(nrow, cols, figsize=(4.6 * cols, 4.3 * nrow), squeeze=False)
    for ax, k in zip(axes.ravel(), keys):
        rr = [r for r in rows if (r["source"], r["model"]) == k]
        P = np.array([r["pred"] for r in rr])
        M = np.array([r["meas"] for r in rr])
        L = np.array([r["los"] is True for r in rr])
        ax.scatter(M[L], P[L], s=8, alpha=0.6, label="LOS", color="#1f77b4")
        ax.scatter(M[~L], P[~L], s=8, alpha=0.6, label="NLOS", color="#d62728")
        lo, hi = min(M.min(), P.min()) - 3, max(M.max(), P.max()) + 3
        ax.plot([lo, hi], [lo, hi], "k--", lw=1)
        ax.plot([lo, hi], [lo + 6, hi + 6], "k:", lw=0.8)
        ax.plot([lo, hi], [lo - 6, hi - 6], "k:", lw=0.8)
        s = next(x for x in summary if x["source"] == k[0] and x["model"] == k[1] and x["group"] == "all")
        ax.set_title(f"{k[1]} ({k[0]})\nbias {s['bias_db']:+.1f}, RMSE {s['rmse_db']:.1f}, std {s['std_db']:.1f} dB",
                     fontsize=9)
        ax.set_xlabel("measured RSRP local mean (dBm)")
        ax.set_ylabel("predicted (dBm)")
        ax.set_xlim(lo, hi)
        ax.set_ylim(lo, hi)
        ax.legend(fontsize=7, loc="upper left")
        ax.grid(alpha=0.3)
    for ax in axes.ravel()[n:]:
        ax.axis("off")
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "scatter.png"), dpi=120)
    plt.close(fig)

    fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 4.2))
    for k in keys:
        rr = [r for r in rows if (r["source"], r["model"]) == k]
        e = np.sort(np.array([r["pred"] - r["meas"] for r in rr]))
        a1.plot(e, np.linspace(0, 1, len(e)), label=f"{k[1]} ({k[0]})")
        D = np.array([r["d"] for r in rr])
        E = np.array([r["pred"] - r["meas"] for r in rr])
        mids, means, stds = [], [], []
        for lo, hi in zip(DIST_BINS[:-1], DIST_BINS[1:]):
            sel = (D >= lo) & (D < hi)
            if sel.sum() >= 5:
                mids.append(np.median(D[sel]))
                means.append(E[sel].mean())
                stds.append(E[sel].std())
        if mids:
            a2.errorbar(mids, means, yerr=stds, marker="o", capsize=3, label=f"{k[1]} ({k[0]})")
    a1.axvline(0, color="k", lw=0.8)
    a1.set_xlabel("error pred - meas (dB)")
    a1.set_ylabel("CDF")
    a1.grid(alpha=0.3)
    a1.legend(fontsize=7)
    a2.axhline(0, color="k", lw=0.8)
    a2.set_xscale("log")
    a2.set_xlabel("2D distance to site (m)")
    a2.set_ylabel("mean error +- std (dB)")
    a2.grid(alpha=0.3, which="both")
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "error_cdf_distance.png"), dpi=120)
    plt.close(fig)

    best = min((s for s in summary if s["group"] == "all"), key=lambda s: s["std_db"])
    rr = [r for r in rows if r["source"] == best["source"] and r["model"] == best["model"]]
    E = np.array([r["pred"] - r["meas"] for r in rr])
    fig, ax = plt.subplots(figsize=(7, 6.4))
    sc = ax.scatter([r["x"] for r in rr], [r["y"] for r in rr], c=E - E.mean(), cmap="coolwarm", vmin=-15, vmax=15, s=10)
    for s in meta["sites"]:
        ax.plot(s["x"], s["y"], "k^", ms=9)
    h = meta["half_size_m"]
    ax.set_xlim(-h, h)
    ax.set_ylim(-h, h)
    ax.set_aspect("equal")
    fig.colorbar(sc, label="calibrated error (dB)")
    ax.set_title(f"{best['model']} ({best['source']}): calibrated error map")
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "error_map.png"), dpi=120)
    plt.close(fig)


if __name__ == "__main__":
    main()
