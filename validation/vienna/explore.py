#!/usr/bin/env python3
"""Inventory of the unpacked Vienna 4G/5G Drive-Test Dataset (run on CI before the pipeline).

  python3 validation/vienna/explore.py <unpacked_dataset_dir> [--city-dir data/city]

Prints the file tree, the dataset's own documentation, every table's schema, and the checks
the validation pipeline depends on (n78 channels, operator coverage, links to the estimated
cells, beam rows, transmit reference power, city-model rasters).
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import os
import subprocess
import sys
import traceback
import urllib.parse
import urllib.request

import numpy as np
import pandas as pd

pd.set_option("display.width", 250)
pd.set_option("display.max_columns", 60)
pd.set_option("display.max_colwidth", 40)

N78 = (620000, 653333)


def hdr(t):
    print("\n" + "=" * 100 + f"\n{t}\n" + "=" * 100, flush=True)


def section(fn):
    def wrap(*a, **k):
        try:
            return fn(*a, **k)
        except Exception:  # noqa: BLE001 - keep going, the log is the deliverable
            print(f"!! section {fn.__name__} failed:")
            traceback.print_exc(file=sys.stdout)
            return None
    return wrap


@section
def tree(root):
    hdr(f"FILE TREE {root}")
    for dirpath, _dirs, files in sorted(os.walk(root)):
        for f in sorted(files):
            p = os.path.join(dirpath, f)
            print(f"{os.path.getsize(p) / 1e6:12.3f} MB  {os.path.relpath(p, root)}")


@section
def docs(root):
    hdr("DOCUMENTATION FILES")
    for p in sorted(glob.glob(os.path.join(root, "**", "*"), recursive=True)):
        if os.path.isfile(p) and p.lower().endswith((".md", ".txt", ".rst", ".yaml", ".yml", ".json", ".cff")):
            if os.path.getsize(p) > 400_000:
                print(f"--- {p}: {os.path.getsize(p)} bytes (skipped, large)")
                continue
            print(f"--- {os.path.relpath(p, root)}")
            with open(p, "r", encoding="utf-8", errors="replace") as fh:
                txt = fh.read()
            lines = txt.splitlines()
            print("\n".join(lines[:400]))
            if len(lines) > 400:
                print(f"... ({len(lines)} lines)")


def tables(root):
    out = {}
    for p in sorted(glob.glob(os.path.join(root, "**", "*"), recursive=True)):
        if p.lower().endswith((".csv", ".parquet", ".csv.gz")):
            stem = os.path.basename(p).split(".")[0]
            # prefer parquet over csv for the same table
            if stem in out and out[stem].endswith(".parquet"):
                continue
            out[stem] = p
    return out


def load(p, columns=None):
    if p.endswith(".parquet"):
        return pd.read_parquet(p, columns=columns)
    return pd.read_csv(p, usecols=columns, low_memory=False)


@section
def schema(name, path):
    hdr(f"TABLE {name}: {path}")
    df = load(path)
    print(f"shape {df.shape}")
    info = pd.DataFrame({"dtype": df.dtypes.astype(str), "null_frac": df.isna().mean().round(4),
                         "n_unique": df.nunique(dropna=True)})
    print(info.to_string())
    print("\nhead(5):")
    print(df.head(5).to_string())
    for c in df.columns:
        if df[c].dtype == object or str(df[c].dtype).startswith("category") or df[c].nunique() <= 12:
            vc = df[c].value_counts(dropna=False)
            if len(vc) <= 40:
                print(f"\nvalue counts {c}:\n{vc.to_string()}")
    num = df.select_dtypes("number")
    if not num.empty:
        print("\ndescribe:")
        print(num.describe(percentiles=[0.01, 0.5, 0.99]).T.to_string())
    return df


def local_xy(lat, lon, lat0, lon0):
    x = (np.asarray(lon) - lon0) * 111_320.0 * math.cos(math.radians(lat0))
    y = (np.asarray(lat) - lat0) * 111_132.0
    return x, y


@section
def cells_checks(ec):
    hdr("ESTIMATED CELLS: NR rows")
    tech = ec["technology"].astype(str).str.upper()
    nr = ec[tech.str.contains("NR") | tech.str.contains("5G")].copy()
    print(f"NR rows {len(nr)}  unique gnb_id_dummy {nr['gnb_id_dummy'].nunique()}  "
          f"unique cell_id_dummy {nr['cell_id_dummy'].nunique() if 'cell_id_dummy' in nr else 'n/a'}")
    print(nr["channel_number"].value_counts().to_string())
    print(nr.sort_values(["gnb_id_dummy", "pci"]).to_string())
    per = nr.groupby("gnb_id_dummy").agg(n=("pci", "size"), lat_std=("latitude", "std"), lon_std=("longitude", "std"),
                                          h=("height_m", "median"), az=("azimuth_deg", lambda s: list(s)))
    print(per.to_string())
    return nr


@section
def scanner_checks(s, nr):
    hdr("SCANNER NR: n78 / operator / links / beams / reference power")
    print("operators:\n", s["operator"].value_counts(dropna=False).to_string())
    print("\nchannel_number (top 30):\n", s["channel_number"].value_counts().head(30).to_string())
    print("\nfrequency_khz (top 15):\n", s["frequency_khz"].value_counts().head(15).to_string()
          if "frequency_khz" in s else "")
    m = s[(s["channel_number"] >= N78[0]) & (s["channel_number"] <= N78[1])].copy()
    print(f"\nn78 rows {len(m)}")
    for op, g in m.groupby("operator", dropna=False):
        print(f"  operator {op}: rows {len(g)}  gnb_id_dummy notna {g['gnb_id_dummy'].notna().mean():.3f}  "
              f"cell_id_dummy notna {g['cell_id_dummy'].notna().mean() if 'cell_id_dummy' in g else float('nan'):.3f}  "
              f"pathloss notna {g['pathloss_db'].notna().mean():.3f}  channels {sorted(g['channel_number'].unique())[:8]}")
    for c in ("beam_type", "beam_index", "sector_id"):
        if c in m:
            print(f"\n{c}:\n", m[c].value_counts(dropna=False).head(20).to_string())
    tcol = "timestamp" if "timestamp" in m else ("time" if "time" in m else None)
    if tcol:
        t = pd.to_datetime(m[tcol])
        print(f"\ntime range {t.min()} .. {t.max()}  days {t.dt.date.nunique()}")
        k = m.groupby([tcol, "channel_number", "pci"]).size()
        print("rows per (time, channel, pci):\n", k.describe().to_string(), "\nfrac>1", (k > 1).mean())
        k2 = m.groupby([tcol]).size()
        print("rows per time stamp:\n", k2.describe().to_string())
    x = m.dropna(subset=["pathloss_db", "rsrp_dbm"]).copy()
    if len(x):
        x["pref"] = x["rsrp_dbm"] + x["pathloss_db"]
        g = x.groupby(["operator", "channel_number", "pci"])["pref"].agg(["count", "median", "std", "min", "max"])
        print("\nreference power rsrp+pathloss per (operator, channel, pci):\n", g.describe().to_string())
        print(g.sort_values("count", ascending=False).head(25).to_string())
        print("\nrsrp+pathloss rounded value counts:\n", x["pref"].round(1).value_counts().head(20).to_string())
    print("\nrsrp_dbm by operator:\n", m.groupby("operator")["rsrp_dbm"].describe().to_string())
    lk = m[m["gnb_id_dummy"].notna()].copy()
    print(f"\nlinked n78 rows {len(lk)}  gNBs {lk['gnb_id_dummy'].nunique()}  operators {lk['operator'].unique()}")
    print(lk.head(12).to_string())
    if nr is None or not len(lk):
        return m
    # how do scanner rows map onto the estimated NR cells?
    keyA = set(map(tuple, nr[["gnb_id_dummy", "pci"]].dropna().astype("int64").values))
    a = lk[["gnb_id_dummy", "pci"]].dropna().astype("int64")
    print(f"(gnb_id_dummy, pci) of linked rows found in estimated cells: "
          f"{np.mean([tuple(v) in keyA for v in a.values]):.3f}")
    if "cell_id_dummy" in lk and "cell_id_dummy" in nr:
        keyB = set(nr["cell_id_dummy"].dropna().astype("int64"))
        b = lk["cell_id_dummy"].dropna().astype("int64")
        print(f"cell_id_dummy of linked rows found in estimated cells: {b.isin(keyB).mean():.3f} "
              f"(notna {lk['cell_id_dummy'].notna().mean():.3f})")
    # rank gNBs by data volume near their estimated position
    site = nr.groupby("gnb_id_dummy").agg(lat=("latitude", "median"), lon=("longitude", "median"),
                                           h=("height_m", "median"), ncell=("pci", "size"))
    rows = []
    for gid, g in lk.groupby("gnb_id_dummy"):
        if gid not in site.index:
            continue
        sv = site.loc[gid]
        xx, yy = local_xy(g["latitude"], g["longitude"], sv.lat, sv.lon)
        d = np.hypot(xx, yy)
        sel = (d >= 50) & (d <= 500)
        bins = set(zip((xx[sel] // 10).astype(int), (yy[sel] // 10).astype(int)))
        rows.append(dict(gnb=int(gid), lat=sv.lat, lon=sv.lon, h=sv.h, ncell=int(sv.ncell), rows=len(g),
                         rows_50_500=int(sel.sum()), bins10_50_500=len(bins), pcis=g["pci"].nunique(),
                         d_med=float(np.median(d)), d_p90=float(np.percentile(d, 90)),
                         rsrp_med=float(g["rsrp_dbm"].median())))
    r = pd.DataFrame(rows).sort_values("bins10_50_500", ascending=False)
    print("\ngNB ranking (10 m bins with data at 50-500 m):")
    print(r.to_string(index=False))
    return m


@section
def phone_checks(p):
    hdr("PHONE NR quick look")
    print(p["operator"].value_counts(dropna=False).to_string())
    m = p[(p["channel_number"] >= N78[0]) & (p["channel_number"] <= N78[1])]
    print(f"n78 rows {len(m)}; gnb_id_dummy notna {m['gnb_id_dummy'].notna().mean() if len(m) else 0:.3f}")


@section
def city(root, city_dir):
    hdr("CITY MODEL")
    arcs = sorted(glob.glob(os.path.join(root, "**", "*.7z"), recursive=True) +
                  glob.glob(os.path.join(root, "**", "*.7z.*"), recursive=True))
    print("archives:", arcs)
    os.makedirs(city_dir, exist_ok=True)
    for a in arcs:
        print(subprocess.run(["7z", "l", a], capture_output=True, text=True).stdout[-4000:])
        r = subprocess.run(["7z", "x", "-y", f"-o{city_dir}", a], capture_output=True, text=True)
        print(f"extract {os.path.basename(a)}: rc={r.returncode} {r.stderr[-500:]}")
    tifs = sorted(glob.glob(os.path.join(city_dir, "**", "*.tif*"), recursive=True) +
                  glob.glob(os.path.join(root, "**", "*.tif*"), recursive=True))
    print(f"{len(tifs)} GeoTIFF files")
    import rasterio
    from pyproj import Transformer
    probes = {"Stephansplatz": (48.20849, 16.37317), "Reumannplatz": (48.17410, 16.37810),
              "Donaustadt": (48.2330, 16.4600), "Hietzing": (48.1870, 16.2990)}
    for t in tifs[:60]:
        with rasterio.open(t) as ds:
            print(f"\n{os.path.relpath(t, city_dir)}  crs={ds.crs}  size={ds.width}x{ds.height}  res={ds.res}  "
                  f"dtype={ds.dtypes[0]}  nodata={ds.nodata}  bounds={tuple(round(v, 1) for v in ds.bounds)}  "
                  f"blocks={ds.block_shapes[0]}  overviews={ds.overviews(1)}")
            f = max(1, int(max(ds.width, ds.height) / 2000))
            arr = ds.read(1, out_shape=(max(1, ds.height // f), max(1, ds.width // f))).astype(float)
            if ds.nodata is not None:
                arr[arr == ds.nodata] = np.nan
            v = arr[np.isfinite(arr)]
            if v.size:
                print("   decimated stats: " + "  ".join(f"p{q}={np.percentile(v, q):.2f}" for q in (0, 1, 5, 25, 50, 75, 95, 99, 100))
                      + f"  frac_nan={1 - v.size / arr.size:.3f}  frac_zero={np.mean(v == 0):.3f}")
            tr = Transformer.from_crs("EPSG:4326", ds.crs, always_xy=True)
            for nm, (la, lo) in probes.items():
                xx, yy = tr.transform(lo, la)
                if ds.bounds.left <= xx <= ds.bounds.right and ds.bounds.bottom <= yy <= ds.bounds.top:
                    rr, cc = ds.index(xx, yy)
                    win = ds.read(1, window=((max(0, rr - 30), rr + 30), (max(0, cc - 30), cc + 30))).astype(float)
                    print(f"   probe {nm}: centre {win[min(30, rr), min(30, cc)]:.2f}  60x60 m window "
                          f"min {np.nanmin(win):.1f} med {np.nanmedian(win):.1f} max {np.nanmax(win):.1f}")


@section
def overpass():
    hdr("OVERPASS CONNECTIVITY")
    q = '[out:json][timeout:60];way["building"](48.2079,16.3720,48.2090,16.3740);out tags 3;'
    for url in ["https://overpass-api.de/api/interpreter", "https://overpass.private.coffee/api/interpreter"]:
        try:
            req = urllib.request.Request(url, data=urllib.parse.urlencode({"data": q}).encode(),
                                         headers={"User-Agent": "gazebo-5g-validation/1.0 (thesis tooling)"})
            with urllib.request.urlopen(req, timeout=90) as r:
                d = json.loads(r.read().decode())
            print(f"{url}: {len(d.get('elements', []))} elements, base {d.get('osm3s', {}).get('timestamp_osm_base')}")
            for e in d.get("elements", [])[:3]:
                print("  ", {k: v for k, v in e.get("tags", {}).items() if k.startswith(("building", "height", "roof"))})
        except Exception as exc:  # noqa: BLE001
            print(f"{url}: FAILED {exc}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("root")
    ap.add_argument("--city-dir", default="data/city")
    a = ap.parse_args()
    print(f"cpus {os.cpu_count()}  python {sys.version.split()[0]}  pandas {pd.__version__}")
    tree(a.root)
    docs(a.root)
    tabs = tables(a.root)
    hdr("TABLES FOUND")
    for k, v in tabs.items():
        print(f"{k:40s} {v}")
    dfs = {}
    for k, v in tabs.items():
        dfs[k] = schema(k, v)
    ec_key = next((k for k in tabs if "cell" in k.lower() and ("estim" in k.lower() or "info" in k.lower())), None)
    ec_key = ec_key or next((k for k in tabs if "cell" in k.lower()), None)
    nr = cells_checks(dfs[ec_key]) if ec_key and dfs.get(ec_key) is not None else None
    sc_key = next((k for k in tabs if "scanner" in k.lower() and "5g" in k.lower()), None)
    if sc_key and dfs.get(sc_key) is not None:
        scanner_checks(dfs[sc_key], nr)
    ph_key = next((k for k in tabs if "phone" in k.lower() and "5g" in k.lower()), None)
    if ph_key and dfs.get(ph_key) is not None:
        phone_checks(dfs[ph_key])
    city(a.root, a.city_dir)
    overpass()


if __name__ == "__main__":
    main()
