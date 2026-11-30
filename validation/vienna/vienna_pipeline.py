#!/usr/bin/env python3
"""
vienna_pipeline.py - validation of HeatmapPlugin against the Vienna 4G/5G Drive-Test Dataset
(TU Wien; Zenodo 10.5281/zenodo.21372657, CC BY 4.0).

Stages (each writes into --out, default out/vienna):
  select   map every estimated n78 gNB (gnb_id_dummy) onto the network gNB id the scanner decoded,
           collect ALL its n78 cells (sectors) seen by the scanner, count the 10 m bins with data at
           50-600 m, describe the surroundings from the dataset's city model (BKM building heights,
           GLM terrain) and keep every site with enough data
  worlds   four Gazebo worlds per site with validation/make_world.py (OSM footprints, BKM heights)
             base  : thesis configuration - omnidirectional gNB, original ray tracer
             strict: omnidirectional, strict reflections
             sector: TR 38.901 sector pattern per cell, original ray tracer
             ext   : sector pattern and strict reflections
  points   10 m local means of the scanner's SS-RSRP (best SSB beam per snapshot) per cell, the
           query points, and geometric LOS flags
  xcheck   recompute a random subset of the plugin's answers with the Python reference
           implementation (offline_models.py) and report the largest difference

Measured coupling loss per bin: L = P_ref - RSRP, with P_ref = SS/PBCH block EPRE. The scanner
table has no path loss, but the handset table does (pathloss = P_ref - RSRP), and rsrp + pathloss
is 18 dBm for the operator's n78 cells; that value is used for every cell.
The plugin runs with P_tx = 60 dBm and 0 dBi gains so that PL_sim = 60 - P_RX is never clipped by
its -150 dBm floor (thesis Algorithm 1: PL = EIRP - P_RX).
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import os
import shutil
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
RX_H = 1.5                  # scanner antennas on the car roof
MODELS = ["free_space", "3gpp_umi", "3gpp_uma", "3gpp_rma", "ray_tracing", "hybrid"]
# world variants: name -> (TR 38.901 sector pattern per cell, strict reflections)
VARIANTS = {"base": (False, False),      # thesis configuration
            "strict": (False, True),
            "sector": (True, False),
            "ext": (True, True)}


# --------------------------------------------------------------------------------------
# dataset access
# --------------------------------------------------------------------------------------
def find_file(root, name):
    p = sorted(glob.glob(os.path.join(root, "**", name), recursive=True))
    if not p:
        raise SystemExit(f"{name} not found under {root}")
    return p[0]


def read_table(root, stem, columns=None):
    """<stem>.parquet from the dataset (or <stem>.csv, used by the local tests)."""
    pq = sorted(glob.glob(os.path.join(root, "**", stem + ".parquet"), recursive=True))
    if pq:
        return pd.read_parquet(pq[0], columns=columns)
    df = pd.read_csv(find_file(root, stem + ".csv"), usecols=columns)
    if "time" in df:
        df["time"] = pd.to_datetime(df["time"])
    return df


def nrarfcn_to_hz(n):
    n = np.asarray(n, dtype=float)
    return np.where(n >= 600000, 3000e6 + 15e3 * (n - 600000), 5e3 * n)


def load_cells(data):
    df = read_table(data, "cell_info_final_5g")
    df = df[(df["channel_number"] >= N78[0]) & (df["channel_number"] <= N78[1])].copy()
    for c in ("gnb_id_dummy", "cell_id_dummy", "pci", "channel_number"):
        df[c] = df[c].astype("int64")
    return df


def load_scanner(data, channels):
    cols = ["measurement_id", "time", "latitude", "longitude", "beam_index", "rsrp_dbm", "sinr_db", "channel_number",
            "pci", "cell_id", "gnb_id", "sector_id", "cell_id_dummy", "gnb_id_dummy"]
    s = read_table(data, "scanner_data_5g", cols)
    s = s[s["channel_number"].isin(channels)]
    s = s.dropna(subset=["latitude", "longitude", "rsrp_dbm", "pci", "gnb_id"])
    s = s[(s["latitude"].abs() > 1) & (s["longitude"].abs() > 1)]
    return s


def best_beam(s):
    """One row per (snapshot, PCI): the strongest SSB beam (cell-level SS-RSRP)."""
    return s.sort_values("rsrp_dbm").drop_duplicates(["measurement_id", "pci"], keep="last")


def reference_power(data, channels):
    p = read_table(data, "phone_data_5g", ["channel_number", "beam_type", "rsrp_dbm", "pathloss_db", "pci"])
    p = p[p["channel_number"].isin(channels) & p["pathloss_db"].notna()]
    p = p[p["beam_type"].astype(str).str.startswith("Serving")]
    pref = p["rsrp_dbm"].astype(float) + p["pathloss_db"].astype(float)
    per = pd.DataFrame({"pci": p["pci"], "pref": pref}).groupby("pci")["pref"].agg(["median", "count"])
    per = per[per["count"] >= 50]
    return dict(pref_dbm=float(np.median(pref)), n=int(len(pref)), pci_median_min=float(per["median"].min()),
                pci_median_max=float(per["median"].max()), pci_median_p10=float(per["median"].quantile(0.1)),
                pci_median_p90=float(per["median"].quantile(0.9)), n_pci=int(len(per)))


def local_xy(lat, lon, lat0, lon0):
    x = (np.asarray(lon, float) - lon0) * 111_320.0 * math.cos(math.radians(lat0))
    y = (np.asarray(lat, float) - lat0) * 111_132.0
    return x, y


def circ_diff(a, b):
    return abs((a - b + 180.0) % 360.0 - 180.0)


def azimuth_from_data(x, y, rsrp):
    """RSRP-weighted centroid direction (compass deg) - the method the dataset uses for NR azimuths."""
    w = 10 ** ((rsrp - np.max(rsrp)) / 10.0)
    return float(np.degrees(np.arctan2((w * x).sum(), (w * y).sum())) % 360.0)


# --------------------------------------------------------------------------------------
# city model (BKM = building height above ground, nodata 0; GLM = terrain, nodata -9999)
# --------------------------------------------------------------------------------------
class City:
    def __init__(self, bkm, glm):
        import rasterio
        from pyproj import Transformer
        self.bkm = rasterio.open(bkm)
        self.glm = rasterio.open(glm) if glm else None
        self.tr = Transformer.from_crs("EPSG:4326", self.bkm.crs, always_xy=True)

    @staticmethod
    def _win(ds, x, y, r):
        from rasterio.windows import from_bounds
        w = from_bounds(x - r, y - r, x + r, y + r, ds.transform).round_offsets().round_lengths()
        a = ds.read(1, window=w, boundless=True, fill_value=np.nan).astype(float)
        if ds.nodata is not None:
            a[a == ds.nodata] = np.nan
        return a

    def morphology(self, lat, lon, r_build=300.0, r_terrain=600.0):
        x, y = self.tr.transform(lon, lat)
        h = self._win(self.bkm, x, y, r_build)
        n0, n1 = h.shape
        yy, xx = np.mgrid[0:n0, 0:n1]
        rr = np.hypot(xx - (n1 - 1) / 2.0, yy - (n0 - 1) / 2.0) * abs(self.bkm.res[0])
        inner = rr <= r_build
        hb = np.where(np.isfinite(h), h, 0.0)
        bld = inner & (hb > 2.5)
        out = dict(bcf=float(bld.sum() / max(inner.sum(), 1)),
                   h_mean=float(hb[bld].mean()) if bld.any() else 0.0,
                   h_p90=float(np.percentile(hb[bld], 90)) if bld.any() else 0.0,
                   host_roof_m=float(hb[rr <= 12.0].max()) if (rr <= 12.0).any() else 0.0)
        if self.glm is not None:
            g = self._win(self.glm, x, y, r_terrain)
            m0, m1 = g.shape
            yy, xx = np.mgrid[0:m0, 0:m1]
            rg = np.hypot(xx - (m1 - 1) / 2.0, yy - (m0 - 1) / 2.0) * abs(self.glm.res[0])
            gv = g[(rg <= r_terrain) & np.isfinite(g)]
            gc = g[(rg <= 15.0) & np.isfinite(g)]
            out["relief_m"] = float(np.percentile(gv, 95) - np.percentile(gv, 5)) if gv.size else float("nan")
            out["ground_m"] = float(np.median(gc)) if gc.size else float("nan")
        return out


def morph_class(m):
    if m["bcf"] >= 0.35 and m["h_mean"] >= 15.0:
        return "dense urban"
    if m["bcf"] >= 0.20:
        return "urban"
    return "suburban"


def find_rasters(city_dir):
    bkm = sorted(glob.glob(os.path.join(city_dir, "**", "bkm*.tif"), recursive=True))
    glm = sorted(glob.glob(os.path.join(city_dir, "**", "glm*.tif"), recursive=True))
    if not bkm:
        raise SystemExit(f"No BKM GeoTIFF under {city_dir}")
    return bkm[0], (glm[0] if glm else None)


# --------------------------------------------------------------------------------------
# stage: select
# --------------------------------------------------------------------------------------
def stage_select(a):
    os.makedirs(a.out, exist_ok=True)
    cells = load_cells(a.data)
    channels = sorted(cells["channel_number"].unique().tolist())
    scan = load_scanner(a.data, channels)
    pref = reference_power(a.data, channels)
    print(f"estimated n78 cells: {len(cells)} at {cells['gnb_id_dummy'].nunique()} gNBs, channels {channels}")
    print(f"SS/PBCH reference power from handset rsrp+pathloss: {pref}")
    linked = scan[scan["gnb_id_dummy"].notna()]
    real_of = linked.groupby("gnb_id_dummy")["gnb_id"].agg(lambda x: x.value_counts().index[0]).astype("int64")
    shared = set(real_of[real_of.duplicated(keep=False)].index)
    bb = best_beam(scan)
    if a.no_city:                          # local tests only: no rasterio, no city model
        bkm, glm = None, None
        city = type("NoCity", (), {"morphology": staticmethod(lambda *x, **k: dict(
            bcf=0.3, h_mean=14.0, h_p90=20.0, host_roof_m=12.0, relief_m=5.0, ground_m=20.0))})()
    else:
        bkm, glm = find_rasters(a.city)
        city = City(bkm, glm)
    rows, sites = [], []
    for gd, cg in cells.groupby("gnb_id_dummy"):
        lat, lon = float(cg["latitude"].median()), float(cg["longitude"].median())
        base = dict(gnb_dummy=int(gd), lat=lat, lon=lon, h_est=float(cg["height_m"].median()),
                    est_cells=len(cg), est_pcis=" ".join(map(str, sorted(cg["pci"]))))
        if gd not in real_of.index:
            rows.append(dict(base, status="no scanner rows linked to this gNB"))
            continue
        real = int(real_of[gd])
        base["gnb_id"] = real
        if gd in shared:
            rows.append(dict(base, status=f"network gNB {real} has two different position estimates"))
            continue
        g = bb[(bb["gnb_id"] == real)].copy()
        x, y = local_xy(g["latitude"], g["longitude"], lat, lon)
        g["x"], g["y"], g["d"] = x, y, np.hypot(x, y)
        near = g[(g["d"] >= a.min_dist) & (g["d"] <= a.max_dist)]
        nb = near.assign(bx=np.floor(near["x"] / a.bin), by=np.floor(near["y"] / a.bin))[["bx", "by"]].drop_duplicates()
        m = city.morphology(lat, lon, r_terrain=a.max_dist)
        r = dict(base, **m, cls=morph_class(m), samples=int(len(near)), bins=int(len(nb)),
                 pcis_seen=int(near["pci"].nunique()), days=int(near["time"].dt.date.nunique()),
                 d_med=float(near["d"].median()) if len(near) else float("nan"))
        ok = r["bins"] >= a.min_bins and (not np.isfinite(r.get("relief_m", 0)) or r["relief_m"] <= a.max_relief)
        r["status"] = "selected" if ok else ("too few bins" if r["bins"] < a.min_bins else "terrain relief too large")
        rows.append(r)
        if not ok:
            continue
        # cells = every n78 PCI of the network gNB with data near the site
        cl = []
        est = {int(p): row for p, row in cg.set_index("pci").iterrows()}
        for pci, gp in near.groupby("pci"):
            if len(gp) < a.min_cell_samples:
                continue
            az_data = azimuth_from_data(gp["x"].values, gp["y"].values, gp["rsrp_dbm"].values)
            e = est.get(int(pci))
            cl.append(dict(pci=int(pci), sector_id=int(gp["sector_id"].mode().iloc[0]),
                           cell_id=int(gp["cell_id"].mode().iloc[0]), samples=int(len(gp)),
                           channel_number=int(gp["channel_number"].mode().iloc[0]),
                           freq_hz=float(nrarfcn_to_hz(gp["channel_number"].mode().iloc[0])),
                           azimuth_est=None if e is None else float(e["azimuth_deg"]),
                           azimuth_data=round(az_data, 1),
                           azimuth_deg=float(e["azimuth_deg"]) if e is not None else round(az_data, 1),
                           azimuth_src="dataset" if e is not None else "scanner centroid",
                           pref_dbm=pref["pref_dbm"]))
        sites.append(dict(gnb_dummy=int(gd), gnb_id=real, lat=lat, lon=lon, h_est=r["h_est"], cls=r["cls"],
                          bins=r["bins"], samples=r["samples"], days=r["days"], bcf=r["bcf"], h_mean=r["h_mean"],
                          h_p90=r["h_p90"], host_roof_m=r["host_roof_m"], relief_m=r.get("relief_m"),
                          ground_m=r.get("ground_m"), cells=cl))
    rank = pd.DataFrame(rows).sort_values(["status", "bins"], ascending=[True, False])
    rank.to_csv(os.path.join(a.out, "site_ranking.csv"), index=False, float_format="%.4f")
    print(rank.to_string(index=False))
    order = {"dense urban": 0, "urban": 1, "suburban": 2}
    sites.sort(key=lambda s: (order[s["cls"]], -s["bins"]))
    sites = sites[:a.max_sites]
    for i, s in enumerate(sites, 1):
        s["label"] = f"S{i}"
    # azimuth check: scanner-centroid estimate versus the dataset's estimate
    diffs = [circ_diff(c["azimuth_data"], c["azimuth_est"]) for s in sites for c in s["cells"]
             if c["azimuth_est"] is not None]
    az_check = dict(n=len(diffs), median_abs_diff=float(np.median(diffs)) if diffs else None,
                    mean_abs_diff=float(np.mean(diffs)) if diffs else None)
    sel = {"bkm": bkm, "glm": glm, "reference_power": pref, "azimuth_check": az_check, "sites": sites,
           "params": {k: v for k, v in vars(a).items() if k != "stage"}}
    with open(os.path.join(a.out, "sites_selected.json"), "w", encoding="utf-8") as fh:
        json.dump(sel, fh, indent=1, default=str)
    print(f"\nazimuth check (scanner centroid vs dataset): {az_check}")
    print("selected sites:")
    for s in sites:
        print(f"  {s['label']} gNB {s['gnb_dummy']:>3d}/{s['gnb_id']} {s['cls']:<12s} bins {s['bins']:5d} "
              f"BCF {s['bcf']:.2f} h_mean {s['h_mean']:.1f} m h_est {s['h_est']:.0f} m roof {s['host_roof_m']:.1f} m "
              f"relief {s['relief_m']:.1f} m cells " +
              ", ".join(f"{c['pci']}@{c['azimuth_deg']:.0f}({c['azimuth_src'][0]})" for c in s["cells"]))


# --------------------------------------------------------------------------------------
# stage: worlds
# --------------------------------------------------------------------------------------
def load_selected(out):
    with open(os.path.join(out, "sites_selected.json"), encoding="utf-8") as fh:
        return json.load(fh)


def site_dir(out, s):
    return os.path.join(out, "sites", s["label"])


def world_cfg(s, sel, variant, h_used, half):
    gn = [{"site_id": f"c{c['pci']}", "lat": s["lat"], "lon": s["lon"], "height_m": h_used,
           "azimuths_deg": [c["azimuth_deg"]], "pcis": [c["pci"]], "freq_hz": c["freq_hz"],
           "tx_power_dbm": P_TX_PLUGIN, "tx_gain_dbi": 0.0,
           "note": f"network gNB {s['gnb_id']} PCI {c['pci']} (azimuth: {c['azimuth_src']})"} for c in s["cells"]]
    return {
        "name": f"vienna_{s['label']}_{variant}",
        "description": f"Vienna drive-test site {s['label']} (gNB {s['gnb_id']}, {s['cls']}) - {variant}",
        "center": {"lat": s["lat"], "lon": s["lon"]},
        "half_size_m": half, "align": "auto", "max_boxes_per_building": 4, "min_coverage": 0.9,
        "default_height_m": 12.0, "level_height_m": 3.0, "vegetation": False,
        "frequency_hz": s["cells"][0]["freq_hz"], "tx_power_dbm": P_TX_PLUGIN, "tx_gain_dbi": 0.0,
        "rx_height_m": RX_H, "propagation_model": "3gpp_uma", "grid": 128,
        "height_raster": sel.get("bkm"), "ground_raster": sel.get("glm"), "raster_stat": "median",
        "raster_mode": "relative",
        "gnbs": gn, "max_gnbs": 20,
        "sectors": VARIANTS[variant][0], "sector_hpbw_deg": 65.0,
        "rt_strict_reflections": VARIANTS[variant][1], "use_sdf_materials": False,
        "data_links": {"dataset": "Vienna 4G/5G Drive-Test Dataset, TU Wien, https://doi.org/10.5281/zenodo.21372657 (CC BY 4.0)",
                       "heights": "Stadtvermessung Wien - Baukoerpermodell (LOD1.4), Open Government Data Wien (CC BY 4.0)"},
    }


def host_roof(world_dir):
    """Highest building box over the antenna position (x = y = 0)."""
    b = pd.read_csv(os.path.join(world_dir, "boxes.csv"))
    b = b[b["kind"] == "building"]
    over = b[(np.abs(b["cx"]) <= b["sx"] / 2 + 2.0) & (np.abs(b["cy"]) <= b["sy"] / 2 + 2.0)]
    return float(over["z1"].max()) if len(over) else 0.0


def stage_worlds(a):
    import time
    sel = load_selected(a.out)
    fixes, built = [], []
    for s in sel["sites"]:
        try:
            build_site_worlds(a, sel, s, fixes)
            built.append(s)
        except (Exception, SystemExit) as exc:  # noqa: BLE001 - one failed download must not stop the rest
            print(f"  {s['label']}: world build FAILED ({exc}); site dropped")
            sel.setdefault("dropped", []).append(dict(label=s["label"], gnb_id=s["gnb_id"], reason=str(exc)[:300]))
        time.sleep(3.0)                    # be gentle with the public Overpass server
    sel["sites"] = built
    sel["height_fixes"] = fixes
    with open(os.path.join(a.out, "sites_selected.json"), "w", encoding="utf-8") as fh:
        json.dump(sel, fh, indent=1, default=str)


def build_site_worlds(a, sel, s, fixes):
    import time
    import make_world
    d = site_dir(a.out, s)
    os.makedirs(d, exist_ok=True)
    h = float(s["h_est"])
    osm = a.osm_file
    cached = os.path.join(a.osm_cache, f"gnb{s['gnb_id']}_half{a.half_size:.0f}.json") if a.osm_cache else None
    if osm is None and cached and os.path.exists(cached):
        osm = cached
        print(f"  {s['label']}: OSM data from cache {cached}")
    for attempt in range(2):
        for variant in VARIANTS:
            cfg = world_cfg(s, sel, variant, h, a.half_size)
            cp = os.path.join(d, f"{variant}.json")
            with open(cp, "w", encoding="utf-8") as fh:
                json.dump(cfg, fh, indent=1)
            argv = ["--site", cp, "--out", os.path.join(d, variant)]
            if osm:
                argv += ["--osm-file", osm]
            make_world.main(argv)
            if variant == "base" and osm is None:
                osm = os.path.join(d, "base", "osm_raw.json")
                if cached:
                    os.makedirs(a.osm_cache, exist_ok=True)
                    shutil.copyfile(osm, cached)
                time.sleep(2.0)            # be gentle with the public Overpass server
        roof = host_roof(os.path.join(d, "base"))
        if attempt == 0 and roof > h - 1.0:
            new_h = round(roof + 3.0, 1)
            fixes.append(dict(site=s["label"], h_est=h, host_roof=roof, h_used=new_h))
            print(f"  {s['label']}: antenna {h:.1f} m is not above the host roof ({roof:.1f} m) -> {new_h:.1f} m")
            h = new_h
            continue
        break
    s["h_used"] = h
    meta = json.load(open(os.path.join(d, "base", "site_meta.json"), encoding="utf-8"))
    s["boxes"] = meta["counts"]["building_boxes"]
    s["buildings"] = meta["counts"]["buildings"]
    s["align_yaw_deg"] = meta["align"]["yaw_deg"]
    s["height_sources"] = meta["counts"]["height_sources"]


# --------------------------------------------------------------------------------------
# stage: points
# --------------------------------------------------------------------------------------
def stage_points(a):
    from offline_models import walls_and_los
    sel = load_selected(a.out)
    channels = sorted({c["channel_number"] for s in sel["sites"] for c in s["cells"]})
    bb = best_beam(load_scanner(a.data, channels))
    summary = []
    for s in sel["sites"]:
        d = site_dir(a.out, s)
        meta = json.load(open(os.path.join(d, "base", "site_meta.json"), encoding="utf-8"))
        metas = {v: json.load(open(os.path.join(d, v, "site_meta.json"), encoding="utf-8")) for v in VARIANTS}
        fr = meta["frame"]
        frame = geo.LocalFrame(fr["lat0"], fr["lon0"], fr.get("h0", 0.0), fr["rotation_deg"])
        half = float(meta["half_size_m"])
        pcis = {c["pci"] for c in s["cells"]}
        g = bb[(bb["gnb_id"] == s["gnb_id"]) & bb["pci"].isin(pcis)].copy()
        x, y = frame.to_local(g["latitude"].values, g["longitude"].values)
        g["x"], g["y"] = x, y
        g["d"] = np.hypot(x, y)
        g = g[(np.abs(g["x"]) <= half - 2) & (np.abs(g["y"]) <= half - 2) &
              (g["d"] >= a.min_dist) & (g["d"] <= a.max_dist)]
        g["bi"] = np.floor((g["x"] + half) / a.bin).astype(int)
        g["bj"] = np.floor((g["y"] + half) / a.bin).astype(int)
        g["lin"] = 10 ** (g["rsrp_dbm"] / 10.0)
        per = g.groupby(["bi", "bj", "pci"]).agg(n=("lin", "size"), lin=("lin", "mean"),
                                                  rsrp_med=("rsrp_dbm", "median"), rsrp_std=("rsrp_dbm", "std"),
                                                  sinr=("sinr_db", "median")).reset_index()
        per = per[per["n"] >= a.min_samples]
        pos = g.groupby(["bi", "bj"]).agg(x=("x", "mean"), y=("y", "mean"), n_total=("x", "size"),
                                          days=("time", lambda t: t.dt.date.nunique())).reset_index()
        pos = pos.merge(per[["bi", "bj"]].drop_duplicates(), on=["bi", "bj"])
        obs = load_obstacles(os.path.join(d, "base", meta["world_file"]))
        bmin, bmax = obstacles_to_arrays(obs)
        P = np.column_stack([pos["x"], pos["y"], np.full(len(pos), RX_H)])
        inside = (((bmin[None, :, :] <= P[:, None, :]) & (P[:, None, :] <= bmax[None, :, :])).all(axis=2).any(axis=1)
                  if len(bmin) else np.zeros(len(pos), bool))
        n_inside = int(inside.sum())
        pos = pos[~inside].reset_index(drop=True)
        pos["point_id"] = np.arange(len(pos))
        la, lo = frame.to_latlon(pos["x"].values, pos["y"].values)
        pos["lat"], pos["lon"] = la, lo
        pos["rx_h"] = RX_H
        pos["d2d_m"] = np.hypot(pos["x"], pos["y"])
        pos["bearing_deg"] = frame.local_to_compass(pos["x"].values, pos["y"].values)
        tx = np.array([0.0, 0.0, float(s["h_used"])])
        walls, los, _tr, _L, _pen = walls_and_los(tx, np.column_stack([pos["x"], pos["y"], np.full(len(pos), RX_H)]),
                                                  bmin, bmax)
        pos["los"] = los.astype(int)
        pos["walls"] = walls
        pos[["point_id", "x", "y", "rx_h", "lat", "lon", "d2d_m", "bearing_deg", "n_total", "days", "los", "walls"]].to_csv(
            os.path.join(d, "points.csv"), index=False, float_format="%.3f")
        m = per.merge(pos[["bi", "bj", "point_id"]], on=["bi", "bj"])
        m["rsrp_dbm"] = 10 * np.log10(m["lin"])
        pref = {c["pci"]: c["pref_dbm"] for c in s["cells"]}
        m["pref_dbm"] = m["pci"].map(pref)
        m["L_db"] = m["pref_dbm"] - m["rsrp_dbm"]
        best = m.loc[m.groupby("point_id")["rsrp_dbm"].idxmax(), ["point_id", "pci"]]
        m = m.merge(best.rename(columns={"pci": "best_pci"}), on="point_id")
        m["is_best"] = (m["pci"] == m["best_pci"]).astype(int)
        for v, mv in metas.items():
            names = {str(x["site_id"]): x["plugin_names"][0] for x in mv["sites"]}
            m[f"gnb_{v}"] = m["pci"].map(lambda p, names=names: names.get(f"c{p}"))
        m[["point_id", "pci", "n", "rsrp_dbm", "rsrp_med", "rsrp_std", "sinr", "pref_dbm", "L_db", "is_best"] +
          [f"gnb_{v}" for v in metas]].to_csv(os.path.join(d, "meas.csv"), index=False, float_format="%.3f")
        info = dict(site=s["label"], samples=len(g), points=len(pos), cell_bins=len(m), dropped_inside=n_inside,
                    los_frac=float(pos["los"].mean()) if len(pos) else 0.0,
                    d_med=float(pos["d2d_m"].median()) if len(pos) else 0.0,
                    samples_per_bin=float(m[m["is_best"] == 1]["n"].mean()) if len(m) else 0.0,
                    rsrp_best_med=float(m[m["is_best"] == 1]["rsrp_dbm"].median()) if len(m) else 0.0)
        summary.append(info)
        print(f"  {s['label']}: {info}")
    pd.DataFrame(summary).to_csv(os.path.join(a.out, "points_summary.csv"), index=False, float_format="%.3f")


# --------------------------------------------------------------------------------------
# stage: xcheck (plugin vs Python reference implementation on a random subset)
# --------------------------------------------------------------------------------------
def stage_xcheck(a):
    sel = load_selected(a.out)
    rows = []
    for s in sel["sites"]:
        if a.only and s["label"] != a.only:
            continue
        rng = np.random.default_rng(7)
        d = site_dir(a.out, s)
        pts = pd.read_csv(os.path.join(d, "points.csv"))
        sub = pts.iloc[np.sort(rng.choice(len(pts), size=min(a.n, len(pts)), replace=False))]
        sp = os.path.join(d, "xcheck_points.csv")
        sub.to_csv(sp, index=False)
        for variant in VARIANTS:
            pp = os.path.join(d, f"pred_{variant}.csv")
            if not os.path.exists(pp):
                continue
            meta = json.load(open(os.path.join(d, variant, "site_meta.json"), encoding="utf-8"))
            world = os.path.join(d, variant, meta["world_file"])
            out = os.path.join(d, f"xcheck_{variant}.csv")
            subprocess.run([sys.executable, os.path.join(VAL, "offline_models.py"), "--world", world, "--points", sp,
                            "--models", ",".join(MODELS), "--out", out], check=True)
            po = pd.read_csv(out)
            pl = pd.read_csv(pp)
            mm = po.merge(pl, on=["point_id", "model", "gnb_name"], suffixes=("_ref", "_plugin"))
            for model, g in mm.groupby("model"):
                diff = (g["signal_dbm_ref"] - g["signal_dbm_plugin"]).abs()
                rows.append(dict(site=s["label"], variant=variant, model=model, n=len(g),
                                 max_abs_diff_db=float(diff.max()), mean_abs_diff_db=float(diff.mean())))
    df = pd.DataFrame(rows)
    target = os.path.join(site_dir(a.out, {"label": a.only}), "crosscheck.csv") if a.only else \
        os.path.join(a.out, "crosscheck.csv")
    df.to_csv(target, index=False, float_format="%.6f")
    print(df.groupby(["variant", "model"])[["n", "max_abs_diff_db"]].agg({"n": "sum", "max_abs_diff_db": "max"}).to_string())


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("stage", choices=["select", "worlds", "points", "xcheck"])
    ap.add_argument("--data", default="data/vienna", help="unpacked dataset")
    ap.add_argument("--city", default="data/city", help="decompressed city model (BKM/GLM GeoTIFFs)")
    ap.add_argument("--out", default="out/vienna")
    ap.add_argument("--bin", type=float, default=10.0, help="local-mean bin size (m)")
    ap.add_argument("--min-samples", type=int, default=1, help="snapshots per cell and bin")
    ap.add_argument("--min-cell-samples", type=int, default=30, help="a sector needs this many samples near the site")
    ap.add_argument("--min-dist", type=float, default=50.0, help="drop bins closer to the site (m)")
    ap.add_argument("--max-dist", type=float, default=600.0, help="drop bins farther from the site (m)")
    ap.add_argument("--half-size", type=float, default=620.0, help="half side of each world (m)")
    ap.add_argument("--min-bins", type=int, default=150, help="a site needs this many 10 m bins with data")
    ap.add_argument("--max-relief", type=float, default=40.0, help="max terrain relief (p95-p5) around a site (m)")
    ap.add_argument("--max-sites", type=int, default=14)
    ap.add_argument("--n", type=int, default=40, help="xcheck: points per site")
    ap.add_argument("--only", help="xcheck: only this site label (writes sites/<label>/crosscheck.csv)")
    ap.add_argument("--osm-cache", help="worlds: keep/reuse the Overpass downloads here (one file per site)")
    ap.add_argument("--no-city", action="store_true", help=argparse.SUPPRESS)
    ap.add_argument("--osm-file", help=argparse.SUPPRESS)
    a = ap.parse_args(argv)
    {"select": stage_select, "worlds": stage_worlds, "points": stage_points, "xcheck": stage_xcheck}[a.stage](a)


if __name__ == "__main__":
    main()
