#!/usr/bin/env python3
"""Inventory of the dataset: how scanner detections map onto the estimated n78 gNBs, beams per
snapshot, transmit reference power (from the handset's path loss) and the city-model rasters.

  python3 validation/vienna/inventory.py --data data/vienna --city data/city
"""
from __future__ import annotations

import argparse
import glob
import math
import os
import sys
import traceback

import numpy as np
import pandas as pd

pd.set_option("display.width", 250)
pd.set_option("display.max_columns", 60)
pd.set_option("display.max_rows", 400)


def hdr(t):
    print("\n" + "=" * 100 + f"\n{t}\n" + "=" * 100, flush=True)


def safe(fn):
    def w(*a, **k):
        try:
            return fn(*a, **k)
        except Exception:  # noqa: BLE001
            traceback.print_exc(file=sys.stdout)
    return w


def find(root, name):
    p = glob.glob(os.path.join(root, "**", name), recursive=True)
    return p[0] if p else None


def lxy(lat, lon, lat0, lon0):
    return ((np.asarray(lon, float) - lon0) * 111_320.0 * math.cos(math.radians(lat0)),
            (np.asarray(lat, float) - lat0) * 111_132.0)


@safe
def scanner(data):
    cells = pd.read_parquet(find(data, "cell_info_final_5g.parquet"))
    cells = cells[cells["channel_number"] == 636000]
    s = pd.read_parquet(find(data, "scanner_data_5g.parquet"))
    hdr("SCANNER n78 operator A (636000)")
    a = s[s["channel_number"] == 636000].copy()
    print(f"rows {len(a)}  snapshots {a['measurement_id'].nunique()}  days {a['time'].dt.date.nunique()}  "
          f"dummy notna {a['gnb_id_dummy'].notna().mean():.3f}")
    k = a.groupby(["measurement_id", "pci"]).size()
    print("rows per (snapshot, pci) [= beams]:", k.describe().round(2).to_dict())
    k2 = a.groupby("measurement_id")["pci"].nunique()
    print("PCIs per snapshot:", k2.describe().round(2).to_dict())
    dt = a.drop_duplicates("measurement_id").sort_values("time")["time"].diff().dt.total_seconds()
    print("time between snapshots (s):", dt.describe(percentiles=[0.1, 0.5, 0.9]).round(3).to_dict())
    # dummy -> real ids
    lk = a[a["gnb_id_dummy"].notna()]
    m = lk.groupby(["gnb_id_dummy", "cell_id_dummy", "pci"]).agg(
        rows=("rsrp_dbm", "size"), gnb_ids=("gnb_id", lambda x: dict(x.value_counts().head(3))),
        cell_ids=("cell_id", lambda x: dict(x.value_counts().head(3))),
        sector_ids=("sector_id", lambda x: dict(x.value_counts().head(3)))).reset_index()
    print("\ndummy -> real ids (linked rows):")
    print(m.to_string(index=False))
    # all detections of the real gNBs behind each estimated site
    hdr("REAL gNBs BEHIND THE ESTIMATED SITES (all detections on 636000)")
    real_of = lk.groupby("gnb_id_dummy")["gnb_id"].agg(lambda x: x.value_counts().index[0])
    site = cells.groupby("gnb_id_dummy").agg(lat=("latitude", "median"), lon=("longitude", "median"),
                                              h=("height_m", "median"), az=("azimuth_deg", list), pcis=("pci", list))
    rows = []
    best = a.sort_values("rsrp_dbm").drop_duplicates(["measurement_id", "pci"], keep="last")
    for gd, sv in site.iterrows():
        rg = real_of.get(gd)
        if rg is None:
            rows.append(dict(dummy=gd, real=None))
            continue
        g = best[best["gnb_id"] == rg]
        x, y = lxy(g["latitude"], g["longitude"], sv.lat, sv.lon)
        d = np.hypot(x, y)
        cnt = {}
        for lo, hi in ((0, 50), (50, 100), (100, 200), (200, 400), (400, 600), (600, 1000), (1000, 99999)):
            cnt[f"{lo}-{hi}"] = int(((d >= lo) & (d < hi)).sum())
        bins = {}
        for R in (500, 600, 800):
            sel = (d >= 50) & (d <= R)
            gg = pd.DataFrame({"bx": np.floor(x[sel] / 10), "by": np.floor(y[sel] / 10), "pci": g["pci"].values[sel]})
            per = gg.groupby(["bx", "by", "pci"]).size()
            bins[R] = per[per >= 3].reset_index()[["bx", "by"]].drop_duplicates().shape[0]
        pc = g.groupby("pci").agg(n=("rsrp_dbm", "size"), sec=("sector_id", "first"), cell=("cell_id", "first"),
                                  rmed=("rsrp_dbm", "median"))
        rows.append(dict(dummy=gd, real=int(rg), est_pcis=sv.pcis, est_az=sv.az, h=sv.h, n=len(g),
                         pcis_seen=dict(pc["n"]), sectors=dict(pc["sec"]), d_med=float(np.median(d)) if len(d) else None,
                         **cnt, bins500=bins[500], bins600=bins[600], bins800=bins[800]))
    r = pd.DataFrame(rows)
    print(r.to_string(index=False))
    # do several dummies share one real gNB?
    print("\nreal gNB shared by several dummies:", real_of.value_counts()[real_of.value_counts() > 1].to_dict())
    # PCI -> real cell consistency across the whole campaign (PCI reuse)
    hdr("PCI REUSE on 636000 (cell_ids per PCI)")
    pr = a.groupby("pci")["cell_id"].nunique()
    print(pr.describe().round(2).to_dict(), "PCIs with >1 cell_id:", int((pr > 1).sum()), "of", len(pr))
    for gd, sv in site.iterrows():
        for p in sv.pcis:
            cid = a[a["pci"] == p]["cell_id"].value_counts().head(4).to_dict()
            print(f"  dummy {gd} PCI {p}: cell_ids {cid}")


@safe
def phone(data):
    hdr("PHONE n78: transmit reference power rsrp + pathloss (serving beam)")
    p = pd.read_parquet(find(data, "phone_data_5g.parquet"))
    p = p[(p["channel_number"] == 636000) & p["pathloss_db"].notna()]
    p["pref"] = p["rsrp_dbm"].astype(float) + p["pathloss_db"].astype(float)
    print("beam_type:", p["beam_type"].value_counts().to_dict())
    sv = p[p["beam_type"].astype(str).str.startswith("Serving")]
    print("all serving rows:", sv["pref"].describe(percentiles=[0.05, 0.25, 0.5, 0.75, 0.95]).round(2).to_dict())
    g = sv.groupby("pci")["pref"].agg(["count", "median", "std"]).sort_values("count", ascending=False)
    print(g.head(40).round(2).to_string())
    print("per-PCI median spread (PCIs with >=50 rows):", g[g["count"] >= 50]["median"].describe().round(2).to_dict())
    print("rounded pref value counts:", sv["pref"].round(0).value_counts().head(15).to_dict())
    gd = sv[sv["gnb_id_dummy"].notna()].groupby(["gnb_id_dummy", "pci"])["pref"].agg(["count", "median", "std"])
    print(gd.round(2).to_string())


@safe
def city(data, city_dir):
    hdr("CITY MODEL")
    import subprocess
    os.makedirs(city_dir, exist_ok=True)
    for xz in glob.glob(os.path.join(data, "**", "*.tif.xz"), recursive=True):
        out = os.path.join(city_dir, os.path.basename(xz)[:-3])
        if not os.path.exists(out):
            with open(out, "wb") as fo:
                subprocess.run(["xz", "-dc", "-T0", xz], stdout=fo, check=True)
        print(f"{out}: {os.path.getsize(out) / 1e6:.1f} MB")
    import rasterio
    from pyproj import Transformer
    probes = {"Stephansplatz": (48.20849, 16.37317), "Reumannplatz": (48.17410, 16.37810),
              "site11": (48.190033, 16.367520), "site6": (48.185547, 16.358582), "site20": (48.188141, 16.379495),
              "site12": (48.152770, 16.271742), "site8": (48.201165, 16.312696)}
    for t in sorted(glob.glob(os.path.join(city_dir, "*.tif"))):
        with rasterio.open(t) as ds:
            print(f"\n{os.path.basename(t)} crs={ds.crs} size={ds.width}x{ds.height} res={ds.res} dtype={ds.dtypes[0]} "
                  f"nodata={ds.nodata} bounds={tuple(round(v, 1) for v in ds.bounds)} blocks={ds.block_shapes[0]} "
                  f"compress={ds.compression} tiled={ds.profile.get('tiled')}")
            f = max(1, int(max(ds.width, ds.height) / 3000))
            arr = ds.read(1, out_shape=(ds.height // f, ds.width // f)).astype(float)
            if ds.nodata is not None:
                arr[arr == ds.nodata] = np.nan
            v = arr[np.isfinite(arr)]
            print("  decimated: " + " ".join(f"p{q}={np.percentile(v, q):.2f}" for q in (0, 1, 5, 25, 50, 75, 95, 99, 100))
                  + f" nan={1 - v.size / arr.size:.3f} zero={np.mean(v == 0):.3f}")
            tr = Transformer.from_crs("EPSG:4326", ds.crs, always_xy=True)
            for nm, (la, lo) in probes.items():
                xx, yy = tr.transform(lo, la)
                r, c = ds.index(xx, yy)
                w = ds.read(1, window=((r - 40, r + 40), (c - 40, c + 40)), boundless=True, fill_value=np.nan).astype(float)
                if ds.nodata is not None:
                    w[w == ds.nodata] = np.nan
                print(f"  {nm:14s} centre {w[40, 40]:8.2f}  80x80 m: min {np.nanmin(w):7.2f} p50 {np.nanmedian(w):7.2f} "
                      f"p90 {np.nanpercentile(w, 90):7.2f} max {np.nanmax(w):7.2f} frac>2.5 {np.mean(w > 2.5):.2f}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default="data/vienna")
    ap.add_argument("--city", default="data/city")
    a = ap.parse_args()
    scanner(a.data)
    phone(a.data)
    city(a.data, a.city)


if __name__ == "__main__":
    main()
