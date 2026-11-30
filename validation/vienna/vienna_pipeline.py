#!/usr/bin/env python3
"""
vienna_pipeline.py - validation of HeatmapPlugin against the Vienna 4G/5G Drive-Test Dataset
(TU Wien; Zenodo 10.5281/zenodo.21372657, CC BY 4.0).

Stages (each writes into --out, default out/vienna):
  select   rank the estimated n78 gNB sites by how much scanner data lies 50-500 m around them,
           describe the morphology around each site from the city model (BKM/GLM rasters) and
           pick a set of sites covering dense-urban, urban and suburban surroundings
  worlds   build two Gazebo worlds per site with validation/make_world.py
             base: the thesis configuration (omni antennas, original ray tracer)
             ext : the opt-in extensions (TR 38.901 sector pattern at the estimated azimuth,
                   strict reflections)
  points   bin the scanner samples (best SSB beam per time stamp) into 10 m local means per
           cell, write the query points, the measured values and the geometric LOS flags
  xcheck   recompute a random subset of the plugin's answers with the Python reference
           implementation (offline_models.py) and report the largest difference

Measured coupling loss per bin: L = P_ref - RSRP, where P_ref is the cell's SS/PBCH transmit
reference power (rsrp_dbm + pathloss_db in the dataset, constant per cell) and RSRP is the
linear-average local mean. The plugin is run with P_tx = 60 dBm and 0 dBi gains so that
PL_sim = 60 - P_RX is never clipped by its -150 dBm floor (thesis Algorithm 1: PL = EIRP - P_RX).
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import os
import subprocess
import sys

import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
VAL = os.path.dirname(HERE)
sys.path.insert(0, VAL)
import geo  # noqa: E402
from common import load_obstacles, obstacles_to_arrays  # noqa: E402

N78 = (620000, 653333)
P_TX_PLUGIN = 60.0          # dBm, keeps every prediction above the plugin's -150 dBm floor
RX_H = 1.5
MODELS = ["free_space", "3gpp_umi", "3gpp_uma", "3gpp_rma", "ray_tracing", "hybrid"]


# --------------------------------------------------------------------------------------
# dataset access
# --------------------------------------------------------------------------------------
def find_table(root, *words, exclude=()):
    """Path of the table whose file name contains all `words` (parquet preferred over CSV)."""
    cands = []
    for p in glob.glob(os.path.join(root, "**", "*"), recursive=True):
        b = os.path.basename(p).lower()
        if not b.endswith((".parquet", ".csv", ".csv.gz")):
            continue
        if all(w in b for w in words) and not any(x in b for x in exclude):
            cands.append(p)
    if not cands:
        raise SystemExit(f"No table with {words} under {root}")
    cands.sort(key=lambda p: (not p.endswith(".parquet"), len(p)))
    return cands[0]


def table_columns(path):
    if path.endswith(".parquet"):
        import pyarrow.parquet as pq
        return pq.read_schema(path).names
    return list(pd.read_csv(path, nrows=0).columns)


def read_table(path, want):
    have = table_columns(path)
    cols = [c for c in want if c in have]
    if path.endswith(".parquet"):
        return pd.read_parquet(path, columns=cols)
    return pd.read_csv(path, usecols=cols, low_memory=False)


def nrarfcn_to_hz(n):
    n = np.asarray(n, dtype=float)
    return np.where(n >= 600000, 3000e6 + 15e3 * (n - 600000),
                    np.where(n >= 0, np.where(n < 600000, 5e3 * n, np.nan), np.nan))


def load_cells(data):
    path = find_table(data, "cell")
    df = read_table(path, ["technology", "gnb_id_dummy", "cell_id_dummy", "sector_id", "pci", "channel_number",
                           "latitude", "longitude", "height_m", "azimuth_deg"])
    tech = df["technology"].astype(str).str.upper()
    df = df[tech.str.contains("NR") | tech.str.contains("5G")].copy()
    df = df[(df["channel_number"] >= N78[0]) & (df["channel_number"] <= N78[1])]
    df = df.dropna(subset=["gnb_id_dummy", "pci", "latitude", "longitude"])
    df["gnb_id_dummy"] = df["gnb_id_dummy"].astype("int64")
    df["pci"] = df["pci"].astype("int64")
    df["freq_hz"] = nrarfcn_to_hz(df["channel_number"])
    print(f"estimated n78 NR cells: {len(df)} cells at {df['gnb_id_dummy'].nunique()} gNBs ({os.path.basename(path)})")
    return df


def load_scanner(data, gnbs=None):
    """n78 scanner rows linked to an estimated gNB; one row per (time, channel, PCI) = best SSB beam."""
    path = find_table(data, "scanner", "5g")
    want = ["timestamp", "time", "latitude", "longitude", "operator", "channel_number", "pci", "gnb_id_dummy",
            "cell_id_dummy", "rsrp_dbm", "pathloss_db", "sinr_db", "beam_index", "beam_type"]
    df = read_table(path, want)
    tcol = "timestamp" if "timestamp" in df else "time"
    df = df[(df["channel_number"] >= N78[0]) & (df["channel_number"] <= N78[1])]
    df = df.dropna(subset=["gnb_id_dummy", "latitude", "longitude", "rsrp_dbm", "pci"])
    df = df[(df["latitude"].abs() > 1) & (df["longitude"].abs() > 1)]
    df["gnb_id_dummy"] = df["gnb_id_dummy"].astype("int64")
    df["pci"] = df["pci"].astype("int64")
    if gnbs is not None:
        df = df[df["gnb_id_dummy"].isin(set(gnbs))]
    n0 = len(df)
    df = df.sort_values("rsrp_dbm").drop_duplicates([tcol, "channel_number", "pci"], keep="last")
    df = df.rename(columns={tcol: "t"})
    print(f"scanner n78 rows linked to estimated gNBs: {n0} -> {len(df)} after best beam per time stamp "
          f"({os.path.basename(path)})")
    return df


def reference_power(scan):
    """Transmit reference power per cell = rsrp + pathloss (the dataset's path loss is P_ref - RSRP)."""
    x = scan.dropna(subset=["pathloss_db"]).copy()
    x["pref"] = x["rsrp_dbm"] + x["pathloss_db"]
    g = x.groupby(["gnb_id_dummy", "pci"])["pref"].agg(["median", "std", "count"]).reset_index()
    return g.rename(columns={"median": "pref_dbm", "std": "pref_std", "count": "pref_n"})


def local_xy(lat, lon, lat0, lon0):
    x = (np.asarray(lon, float) - lon0) * 111_320.0 * math.cos(math.radians(lat0))
    y = (np.asarray(lat, float) - lat0) * 111_132.0
    return x, y


# --------------------------------------------------------------------------------------
# city model
# --------------------------------------------------------------------------------------
class City:
    """Building heights above ground (BKM - GLM, or BKM if already relative) around a point."""

    def __init__(self, bkm, glm):
        import rasterio
        from pyproj import Transformer
        self.bkm, self.glm = rasterio.open(bkm), rasterio.open(glm) if glm else None
        self.tr = Transformer.from_crs("EPSG:4326", self.bkm.crs, always_xy=True)
        self.absolute = None

    def _win(self, ds, x, y, r):
        from rasterio.windows import from_bounds
        w = from_bounds(x - r, y - r, x + r, y + r, ds.transform).round_offsets().round_lengths()
        a = ds.read(1, window=w, boundless=True, fill_value=np.nan).astype(float)
        if ds.nodata is not None:
            a[a == ds.nodata] = np.nan
        return a

    def around(self, lat, lon, r):
        x, y = self.tr.transform(lon, lat)
        b = self._win(self.bkm, x, y, r)
        g = self._win(self.glm, x, y, r) if self.glm is not None else None
        if self.absolute is None:
            gm = np.nanmedian(g) if g is not None and np.isfinite(g).any() else np.nan
            bm = np.nanmedian(b) if np.isfinite(b).any() else np.nan
            self.absolute = bool(np.isfinite(gm) and np.isfinite(bm) and gm > 20 and bm > 0.5 * gm)
            print(f"  city model: BKM is {'absolute (minus GLM)' if self.absolute else 'relative'} "
                  f"(median BKM {bm:.1f} m, GLM {gm:.1f} m)")
        h = b - g if (self.absolute and g is not None) else b
        return h, g

    def morphology(self, lat, lon, r_build=300.0, r_terrain=500.0):
        h, g = self.around(lat, lon, r_terrain)
        n = h.shape[0]
        yy, xx = np.mgrid[0:n, 0:h.shape[1]]
        c = (n - 1) / 2.0
        rr = np.hypot(xx - c, yy - c) * abs(self.bkm.res[0])
        inner = rr <= r_build
        hb = np.where(np.isfinite(h), h, 0.0)
        bld = inner & (hb > 2.5)
        cov = float(bld.sum() / max(inner.sum(), 1))
        hmean = float(hb[bld].mean()) if bld.any() else 0.0
        h90 = float(np.percentile(hb[bld], 90)) if bld.any() else 0.0
        host = float(np.nanmax(np.where(rr <= 12.0, hb, np.nan))) if (rr <= 12.0).any() else 0.0
        relief = float(np.nanpercentile(g, 95) - np.nanpercentile(g, 5)) if g is not None and np.isfinite(g).any() else float("nan")
        ground = float(np.nanmedian(g[rr <= 12.0])) if g is not None and np.isfinite(g[rr <= 12.0]).any() else float("nan")
        return dict(bcf=cov, h_mean=hmean, h_p90=h90, host_roof_m=host, relief_m=relief, ground_m=ground)


def morph_class(m):
    if m["bcf"] >= 0.35 and m["h_mean"] >= 15.0:
        return "dense urban"
    if m["bcf"] >= 0.20 and m["h_mean"] >= 9.0:
        return "urban"
    return "suburban"


def find_rasters(city_dir):
    tifs = sorted(glob.glob(os.path.join(city_dir, "**", "*.tif"), recursive=True) +
                  glob.glob(os.path.join(city_dir, "**", "*.tiff"), recursive=True))
    bkm = [t for t in tifs if "bkm" in os.path.basename(t).lower()]
    glm = [t for t in tifs if "glm" in os.path.basename(t).lower()]
    if not bkm:
        raise SystemExit(f"No BKM GeoTIFF under {city_dir}: {tifs[:10]}")
    return mosaic(bkm, os.path.join(city_dir, "bkm_mosaic.vrt")), (
        mosaic(glm, os.path.join(city_dir, "glm_mosaic.vrt")) if glm else None)


def mosaic(paths, vrt):
    if len(paths) == 1:
        return paths[0]
    # several tiles -> one GDAL VRT (rasterio ships GDAL; gdalbuildvrt may not be installed)
    try:
        subprocess.run(["gdalbuildvrt", "-q", vrt] + paths, check=True)
        return vrt
    except (OSError, subprocess.CalledProcessError):
        import rasterio
        from rasterio.merge import merge
        arr, tr = merge(paths)
        with rasterio.open(paths[0]) as ds:
            prof = ds.profile
        prof.update(driver="GTiff", height=arr.shape[1], width=arr.shape[2], transform=tr, compress="deflate",
                    tiled=True, bigtiff="IF_SAFER")
        out = vrt.replace(".vrt", ".tif")
        with rasterio.open(out, "w", **prof) as dst:
            dst.write(arr)
        return out


# --------------------------------------------------------------------------------------
# stage: select
# --------------------------------------------------------------------------------------
def stage_select(a):
    os.makedirs(a.out, exist_ok=True)
    cells = load_cells(a.data)
    scan = load_scanner(a.data, gnbs=cells["gnb_id_dummy"].unique())
    pref = reference_power(scan)
    print("transmit reference power per cell (rsrp + pathloss):")
    print(pref.describe().to_string())
    sites = cells.groupby("gnb_id_dummy").agg(lat=("latitude", "median"), lon=("longitude", "median"),
                                               h_est=("height_m", "median"), n_cells=("pci", "nunique"),
                                               freq_hz=("freq_hz", "median"))
    rows = []
    for gid, g in scan.groupby("gnb_id_dummy"):
        if gid not in sites.index:
            continue
        s = sites.loc[gid]
        x, y = local_xy(g["latitude"], g["longitude"], s.lat, s.lon)
        d = np.hypot(x, y)
        sel = (d >= a.min_dist) & (d <= a.max_dist)
        gg = g[sel]
        bx, by = np.floor(x[sel] / a.bin), np.floor(y[sel] / a.bin)
        key = pd.DataFrame({"bx": bx, "by": by, "pci": gg["pci"].values})
        per = key.groupby(["bx", "by", "pci"]).size()
        good = per[per >= a.min_samples].reset_index()
        nb = good[["bx", "by"]].drop_duplicates().shape[0]
        rows.append(dict(gnb=int(gid), lat=s.lat, lon=s.lon, h_est=s.h_est, n_cells=int(s.n_cells),
                         freq_mhz=s.freq_hz / 1e6, samples=int(sel.sum()), bins=int(nb),
                         cells_measured=int(good["pci"].nunique()), days=int(pd.to_datetime(gg["t"]).dt.date.nunique()),
                         d_med=float(np.median(d[sel])) if sel.any() else float("nan")))
    rank = pd.DataFrame(rows).sort_values("bins", ascending=False).reset_index(drop=True)
    bkm, glm = find_rasters(a.city)
    city = City(bkm, glm)
    morph = []
    for _, r in rank.iterrows():
        if r["bins"] < a.min_bins:
            morph.append({})
            continue
        m = city.morphology(r["lat"], r["lon"])
        m["class"] = morph_class(m)
        morph.append(m)
    rank = pd.concat([rank, pd.DataFrame(morph)], axis=1)
    rank.to_csv(os.path.join(a.out, "site_ranking.csv"), index=False, float_format="%.4f")
    print(rank.head(40).to_string())

    cand = rank[(rank["bins"] >= a.min_bins) & (rank["relief_m"].fillna(0) <= a.max_relief)].copy()
    chosen = []

    def far_enough(r):
        for c in chosen:
            x, y = local_xy(r["lat"], r["lon"], c["lat"], c["lon"])
            if math.hypot(float(x), float(y)) < a.min_separation:
                return False
        return True
    for cls in ["dense urban", "urban", "suburban"]:
        k = 0
        for _, r in cand[cand["class"] == cls].iterrows():
            if k >= a.per_class:
                break
            if far_enough(r):
                chosen.append(r.to_dict())
                k += 1
    for _, r in cand.iterrows():          # fill up with the best remaining sites
        if len(chosen) >= a.max_sites:
            break
        if int(r["gnb"]) not in {int(c["gnb"]) for c in chosen} and far_enough(r):
            chosen.append(r.to_dict())
    order = {"dense urban": 0, "urban": 1, "suburban": 2}
    chosen.sort(key=lambda c: (order.get(c["class"], 3), -c["bins"]))
    out = []
    for i, c in enumerate(chosen, 1):
        cc = cells[cells["gnb_id_dummy"] == int(c["gnb"])]
        pp = pref[pref["gnb_id_dummy"] == int(c["gnb"])].set_index("pci")
        cl = []
        for _, r in cc.sort_values("pci").iterrows():
            pr = pp.loc[int(r["pci"])] if int(r["pci"]) in pp.index else None
            cl.append(dict(pci=int(r["pci"]), cell_id_dummy=None if pd.isna(r.get("cell_id_dummy")) else int(r["cell_id_dummy"]),
                           azimuth_deg=None if pd.isna(r["azimuth_deg"]) else float(r["azimuth_deg"]),
                           height_m=None if pd.isna(r["height_m"]) else float(r["height_m"]),
                           lat=float(r["latitude"]), lon=float(r["longitude"]),
                           channel_number=int(r["channel_number"]), freq_hz=float(r["freq_hz"]),
                           pref_dbm=None if pr is None else float(pr["pref_dbm"]),
                           pref_std=None if pr is None or pd.isna(pr["pref_std"]) else float(pr["pref_std"]),
                           pref_n=0 if pr is None else int(pr["pref_n"])))
        out.append(dict(label=f"S{i}", gnb=int(c["gnb"]), lat=float(c["lat"]), lon=float(c["lon"]),
                        h_est=float(c["h_est"]), cls=c["class"], bins=int(c["bins"]), samples=int(c["samples"]),
                        days=int(c["days"]), bcf=float(c["bcf"]), h_mean=float(c["h_mean"]), h_p90=float(c["h_p90"]),
                        host_roof_m=float(c["host_roof_m"]), relief_m=float(c["relief_m"]),
                        ground_m=float(c["ground_m"]), cells=cl))
    with open(os.path.join(a.out, "sites_selected.json"), "w", encoding="utf-8") as fh:
        json.dump({"bkm": bkm, "glm": glm, "city_absolute": city.absolute, "sites": out,
                   "params": vars(a) | {"func": None}}, fh, indent=1, default=str)
    print("\nselected sites:")
    for s in out:
        print(f"  {s['label']} gNB {s['gnb']:>6d} {s['cls']:<12s} bins {s['bins']:5d} BCF {s['bcf']:.2f} "
              f"h_mean {s['h_mean']:.1f} m h_est {s['h_est']:.0f} m host roof {s['host_roof_m']:.1f} m "
              f"relief {s['relief_m']:.1f} m cells {[c['pci'] for c in s['cells']]}")


# --------------------------------------------------------------------------------------
# stage: worlds
# --------------------------------------------------------------------------------------
def load_selected(out):
    with open(os.path.join(out, "sites_selected.json"), encoding="utf-8") as fh:
        return json.load(fh)


def site_dir(out, s):
    return os.path.join(out, "sites", s["label"])


def world_cfg(s, sel, variant, h_used, half):
    gn = []
    for c in s["cells"]:
        gn.append({"site_id": f"c{c['pci']}", "lat": s["lat"], "lon": s["lon"], "height_m": h_used,
                   "azimuths_deg": [c["azimuth_deg"]] if c["azimuth_deg"] is not None else [],
                   "pcis": [c["pci"]], "freq_hz": c["freq_hz"], "tx_power_dbm": P_TX_PLUGIN, "tx_gain_dbi": 0.0,
                   "note": f"gNB {s['gnb']} PCI {c['pci']} (estimated position/height/azimuth)"})
    return {
        "name": f"vienna_{s['label']}_{variant}",
        "description": f"Vienna drive-test site {s['label']} (gNB {s['gnb']}, {s['cls']}) - {variant}",
        "center": {"lat": s["lat"], "lon": s["lon"]},
        "half_size_m": half, "align": "auto", "max_boxes_per_building": 4, "min_coverage": 0.9,
        "default_height_m": 15.0, "level_height_m": 3.0, "vegetation": False,
        "frequency_hz": s["cells"][0]["freq_hz"], "tx_power_dbm": P_TX_PLUGIN, "tx_gain_dbi": 0.0,
        "rx_height_m": RX_H, "propagation_model": "3gpp_uma", "grid": 128,
        "height_raster": sel["bkm"], "ground_raster": sel["glm"], "raster_stat": "median",
        "raster_mode": "absolute" if sel.get("city_absolute") else "relative",
        "gnbs": gn, "max_gnbs": 20,
        "sectors": variant == "ext", "sector_hpbw_deg": 65.0,
        "rt_strict_reflections": variant == "ext", "use_sdf_materials": False,
        "data_links": {"dataset": "Vienna 4G/5G Drive-Test Dataset, TU Wien, https://doi.org/10.5281/zenodo.21372657 (CC BY 4.0)"},
    }


def host_roof(world_dir, h):
    """Highest building box over the antenna position (x=y=0) - the antenna must be above it."""
    b = pd.read_csv(os.path.join(world_dir, "boxes.csv"))
    b = b[b["kind"] == "building"]
    over = b[(np.abs(b["cx"]) <= b["sx"] / 2 + 2.0) & (np.abs(b["cy"]) <= b["sy"] / 2 + 2.0)]
    return float(over["z1"].max()) if len(over) else 0.0


def stage_worlds(a):
    import make_world
    sel = load_selected(a.out)
    fixes = []
    for s in sel["sites"]:
        d = site_dir(a.out, s)
        os.makedirs(d, exist_ok=True)
        h = float(s["h_est"])
        osm = None
        for attempt in range(2):
            for variant in ("base", "ext"):
                cfg = world_cfg(s, sel, variant, h, a.half_size)
                cp = os.path.join(d, f"{variant}.json")
                with open(cp, "w", encoding="utf-8") as fh:
                    json.dump(cfg, fh, indent=1)
                argv = ["--site", cp, "--out", os.path.join(d, variant)]
                if osm:
                    argv += ["--osm-file", osm]
                make_world.main(argv)
                if variant == "base":
                    osm = os.path.join(d, "base", "osm_raw.json")
            roof = host_roof(os.path.join(d, "base"), h)
            if attempt == 0 and roof > h - 1.0:
                new_h = round(roof + 3.0, 1)
                fixes.append(dict(site=s["label"], h_est=h, host_roof=roof, h_used=new_h))
                print(f"  {s['label']}: estimated antenna height {h:.1f} m is not above the host roof "
                      f"({roof:.1f} m) -> {new_h:.1f} m (roof + 3 m); rebuilding")
                h = new_h
                continue
            break
        s["h_used"] = h
        s["host_roof_box_m"] = host_roof(os.path.join(d, "base"), h)
    sel["height_fixes"] = fixes
    with open(os.path.join(a.out, "sites_selected.json"), "w", encoding="utf-8") as fh:
        json.dump(sel, fh, indent=1, default=str)


# --------------------------------------------------------------------------------------
# stage: points
# --------------------------------------------------------------------------------------
def stage_points(a):
    from offline_models import walls_and_los
    sel = load_selected(a.out)
    scan = load_scanner(a.data, gnbs=[s["gnb"] for s in sel["sites"]])
    summary = []
    for s in sel["sites"]:
        d = site_dir(a.out, s)
        meta = json.load(open(os.path.join(d, "base", "site_meta.json"), encoding="utf-8"))
        meta_e = json.load(open(os.path.join(d, "ext", "site_meta.json"), encoding="utf-8"))
        fr = meta["frame"]
        frame = geo.LocalFrame(fr["lat0"], fr["lon0"], fr.get("h0", 0.0), fr["rotation_deg"])
        half = float(meta["half_size_m"])
        g = scan[scan["gnb_id_dummy"] == s["gnb"]].copy()
        pcis = {c["pci"] for c in s["cells"]}
        n_all = len(g)
        g = g[g["pci"].isin(pcis)]
        x, y = frame.to_local(g["latitude"].values, g["longitude"].values)
        g["x"], g["y"] = x, y
        g["d"] = np.hypot(x, y)
        g = g[(np.abs(g["x"]) <= half - 2) & (np.abs(g["y"]) <= half - 2) & (g["d"] >= a.min_dist) & (g["d"] <= a.max_dist)]
        g["bi"] = np.floor((g["x"] + half) / a.bin).astype(int)
        g["bj"] = np.floor((g["y"] + half) / a.bin).astype(int)
        g["lin"] = 10 ** (g["rsrp_dbm"] / 10.0)
        per = g.groupby(["bi", "bj", "pci"]).agg(n=("lin", "size"), lin=("lin", "mean"),
                                                  rsrp_med=("rsrp_dbm", "median"), rsrp_std=("rsrp_dbm", "std"),
                                                  sinr=("sinr_db", "median")).reset_index()
        per = per[per["n"] >= a.min_samples]
        pos = g.groupby(["bi", "bj"]).agg(x=("x", "mean"), y=("y", "mean"), n_total=("x", "size")).reset_index()
        pos = pos.merge(per[["bi", "bj"]].drop_duplicates(), on=["bi", "bj"])
        obs = load_obstacles(os.path.join(d, "base", meta["world_file"]))
        bmin, bmax = obstacles_to_arrays(obs)
        P = np.column_stack([pos["x"], pos["y"], np.full(len(pos), RX_H)])
        if len(bmin):
            inside = ((bmin[None, :, :] <= P[:, None, :]) & (P[:, None, :] <= bmax[None, :, :])).all(axis=2).any(axis=1)
        else:
            inside = np.zeros(len(pos), bool)
        pos["inside"] = inside.astype(int)
        n_inside = int(inside.sum())
        pos = pos[~inside].reset_index(drop=True)
        pos["point_id"] = np.arange(len(pos))
        la, lo = frame.to_latlon(pos["x"].values, pos["y"].values)
        pos["lat"], pos["lon"] = la, lo
        pos["rx_h"] = RX_H
        pos["d2d_m"] = np.hypot(pos["x"], pos["y"])
        pos["bearing_deg"] = frame.local_to_compass(pos["x"].values, pos["y"].values)
        tx = np.array([0.0, 0.0, float(s["h_used"])])
        _w, los, _tr, _L, _pen = walls_and_los(tx, np.column_stack([pos["x"], pos["y"], np.full(len(pos), RX_H)]),
                                               bmin, bmax)
        pos["los"] = los.astype(int)
        pos["walls"] = _w
        pos[["point_id", "x", "y", "rx_h", "lat", "lon", "d2d_m", "bearing_deg", "n_total", "los", "walls"]].to_csv(
            os.path.join(d, "points.csv"), index=False, float_format="%.3f")
        m = per.merge(pos[["bi", "bj", "point_id"]], on=["bi", "bj"])
        m["rsrp_dbm"] = 10 * np.log10(m["lin"])
        pref = {c["pci"]: c["pref_dbm"] for c in s["cells"]}
        m["pref_dbm"] = m["pci"].map(pref)
        m["L_db"] = m["pref_dbm"] - m["rsrp_dbm"]
        best = m.loc[m.groupby("point_id")["rsrp_dbm"].idxmax(), ["point_id", "pci"]]
        m = m.merge(best.rename(columns={"pci": "best_pci"}), on="point_id")
        m["is_best"] = (m["pci"] == m["best_pci"]).astype(int)
        names_b = {str(x["site_id"]): x["plugin_names"][0] for x in meta["sites"]}
        names_e = {str(x["site_id"]): x["plugin_names"][0] for x in meta_e["sites"]}
        m["gnb_base"] = m["pci"].map(lambda p: names_b.get(f"c{p}"))
        m["gnb_ext"] = m["pci"].map(lambda p: names_e.get(f"c{p}"))
        m[["point_id", "pci", "n", "rsrp_dbm", "rsrp_med", "rsrp_std", "sinr", "pref_dbm", "L_db", "is_best",
           "gnb_base", "gnb_ext"]].to_csv(os.path.join(d, "meas.csv"), index=False, float_format="%.3f")
        info = dict(site=s["label"], gnb=s["gnb"], rows_gnb=n_all, rows_used=len(g), points=len(pos),
                    cell_bins=len(m), dropped_inside=n_inside, los_frac=float(pos["los"].mean()) if len(pos) else 0.0,
                    d_med=float(pos["d2d_m"].median()) if len(pos) else 0.0)
        summary.append(info)
        print(f"  {s['label']}: {info}")
    pd.DataFrame(summary).to_csv(os.path.join(a.out, "points_summary.csv"), index=False, float_format="%.3f")


# --------------------------------------------------------------------------------------
# stage: xcheck (plugin vs Python reference implementation on a random subset)
# --------------------------------------------------------------------------------------
def stage_xcheck(a):
    sel = load_selected(a.out)
    rows = []
    rng = np.random.default_rng(7)
    for s in sel["sites"]:
        d = site_dir(a.out, s)
        pts = pd.read_csv(os.path.join(d, "points.csv"))
        sub = pts.iloc[np.sort(rng.choice(len(pts), size=min(a.n, len(pts)), replace=False))]
        sp = os.path.join(d, "xcheck_points.csv")
        sub.to_csv(sp, index=False)
        for variant in ("base", "ext"):
            meta = json.load(open(os.path.join(d, variant, "site_meta.json"), encoding="utf-8"))
            world = os.path.join(d, variant, meta["world_file"])
            out = os.path.join(d, f"xcheck_{variant}.csv")
            subprocess.run([sys.executable, os.path.join(VAL, "offline_models.py"), "--world", world, "--points", sp,
                            "--models", ",".join(MODELS), "--out", out], check=True)
            po = pd.read_csv(out)
            pl = pd.read_csv(os.path.join(d, f"pred_{variant}.csv"))
            k = ["point_id", "model", "gnb_name"]
            mm = po.merge(pl, on=k, suffixes=("_ref", "_plugin"))
            for model, g in mm.groupby("model"):
                diff = (g["signal_dbm_ref"] - g["signal_dbm_plugin"]).abs()
                rows.append(dict(site=s["label"], variant=variant, model=model, n=len(g),
                                 max_abs_diff_db=float(diff.max()), mean_abs_diff_db=float(diff.mean())))
    df = pd.DataFrame(rows)
    df.to_csv(os.path.join(a.out, "crosscheck.csv"), index=False, float_format="%.6f")
    print(df.groupby(["variant", "model"])["max_abs_diff_db"].max().to_string())


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("stage", choices=["select", "worlds", "points", "xcheck"])
    ap.add_argument("--data", default="data/vienna", help="unpacked dataset")
    ap.add_argument("--city", default="data/city", help="unpacked city model (BKM/GLM GeoTIFFs)")
    ap.add_argument("--out", default="out/vienna")
    ap.add_argument("--bin", type=float, default=10.0, help="local-mean bin size (m)")
    ap.add_argument("--min-samples", type=int, default=3, help="samples per cell and bin")
    ap.add_argument("--min-dist", type=float, default=50.0, help="drop bins closer to the site (m)")
    ap.add_argument("--max-dist", type=float, default=500.0, help="drop bins farther from the site (m)")
    ap.add_argument("--half-size", type=float, default=520.0, help="half side of each world (m)")
    ap.add_argument("--min-bins", type=int, default=150, help="site needs this many bins with data")
    ap.add_argument("--max-relief", type=float, default=25.0, help="max terrain relief p95-p5 within 500 m")
    ap.add_argument("--per-class", type=int, default=3)
    ap.add_argument("--max-sites", type=int, default=9)
    ap.add_argument("--min-separation", type=float, default=350.0, help="between selected sites (m)")
    ap.add_argument("--n", type=int, default=120, help="xcheck: points per site")
    a = ap.parse_args(argv)
    {"select": stage_select, "worlds": stage_worlds, "points": stage_points, "xcheck": stage_xcheck}[a.stage](a)


if __name__ == "__main__":
    main()
