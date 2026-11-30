#!/usr/bin/env python3
"""
prepare_measurements.py - turn a measurement CSV (lat, lon, RSRP, ...) into query points in
the Gazebo frame of a world made by make_world.py.

Steps
  1. read rows, apply --filter expressions (e.g. keep n78 only), parse lat/lon/RSRP
  2. assign every row to a gNB site of the world:
       site    - a site-id column (e.g. gnb_id_dummy in the Vienna dataset)
       pci     - PCI column matched against the PCIs of each site
       nearest - nearest site (single-site rural data without IDs)
       primary - everything to the primary site (single-gNB comparisons)
  3. bin to --bin metre squares and compute the local mean (linear average in mW, which
     removes fast fading) per bin, per site and per PCI; the best PCI (sector) per site wins
  4. drop bins outside the modelled square and bins whose position lies inside an obstacle
     box at receiver height (HeatmapPlugin returns -150 dBm there)
  5. write query_points.csv (+ optionally a copy of the world with the points drawn in it)

Examples
  # Vienna drive-test scanner, n78 only, site ids present
  python3 prepare_measurements.py --world-dir worlds/vienna_dense_core --csv <scanner_nr.csv> \\
      --preset vienna_scanner_nr --bin 10 --overlay-world
  # ARA rural (no ids, nearest site)
  python3 prepare_measurements.py --world-dir worlds/ara_rural --csv <ara.csv> --assign nearest --bin 20
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import geo  # noqa: E402
from common import (RowFilter, find_col, load_meta, load_obstacles, obstacles_to_arrays,  # noqa: E402
                    read_csv_rows, to_float)

CANDIDATES = {
    "lat": ["latitude", "lat", "gps_lat", "Latitude", "LAT"],
    "lon": ["longitude", "lon", "lng", "gps_lon", "Longitude", "LON"],
    "rsrp": ["rsrp_dbm", "ss_rsrp", "ss-rsrp", "ss_rsrp_dbm", "nr_ss_rsrp", "nr5g_rsrp", "nr_rsrp",
             "RSRP (NR SpCell)", "rsrp", "RSRP"],
    "pci": ["pci", "nr_pci", "nr5g_pcid", "pcid", "Physical cell identity (NR)", "physical_cell_id"],
    "site": ["gnb_id_dummy", "gnb_id", "site_id"],
    "alt": ["altitude_agl", "alt_agl", "agl", "height_agl"],
    "elev": ["ground_elevation", "ground_elev", "elevation", "elev"],
}

PRESETS = {
    # Vienna 4G/5G Drive-Test Dataset (TU Wien), scanner or phone NR tables. n78 NR-ARFCN 620000-653333.
    "vienna_scanner_nr": {"lat": "latitude", "lon": "longitude", "rsrp": "rsrp_dbm", "pci": "pci",
                          "site": "gnb_id_dummy", "assign": "auto",
                          "filters": ["channel_number>=620000", "channel_number<=653333"]},
    "vienna_phone_nr": {"lat": "latitude", "lon": "longitude", "rsrp": "rsrp_dbm", "pci": "pci",
                        "site": "gnb_id_dummy", "assign": "auto",
                        "filters": ["channel_number>=620000", "channel_number<=653333"]},
    # ARA (Iowa State) COTS 5G RSRP dataset: column names are matched from the candidate lists
    "ara_rsrp": {"assign": "nearest"},
    # AERPAW Ericsson NSA (Quectel): NR5G_RSRP / NR5G_PCID; positions are in the flight log
    "aerpaw_nr": {"rsrp": "NR5G_RSRP", "pci": "NR5G_PCID", "assign": "nearest"},
    # Ofcom 5G NR scanner files: SS-RSRP per strongest cell per MNO
    "ofcom_nr": {"rsrp": ["SS-RSRP", "ss_rsrp", "SSRSRP"], "pci": ["PCI", "pci"], "assign": "pci"},
}


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--world-dir", required=True, help="folder with site_meta.json and the .sdf")
    ap.add_argument("--csv", required=True, nargs="+", help="measurement file(s) (CSV or parquet)")
    ap.add_argument("--preset", choices=sorted(PRESETS), help="column names / filters for known datasets")
    ap.add_argument("--lat-col"), ap.add_argument("--lon-col"), ap.add_argument("--rsrp-col")
    ap.add_argument("--pci-col"), ap.add_argument("--site-col")
    ap.add_argument("--alt-col", help="receiver height above ground (m), e.g. UAV altitude AGL")
    ap.add_argument("--alt-round", type=float, default=5.0, help="round receiver heights to this step (m)")
    ap.add_argument("--elev-col", help="ground elevation column, carried through for terrain diagnostics")
    ap.add_argument("--filter", action="append", default=[], help="row filter, e.g. 'channel_number>=620000'")
    ap.add_argument("--assign", choices=["auto", "site", "pci", "nearest", "primary"], help="row -> site rule")
    ap.add_argument("--bin", type=float, default=10.0, help="bin size in metres (0 = no binning)")
    ap.add_argument("--min-samples", type=int, default=3, help="min samples per bin")
    ap.add_argument("--min-dist", type=float, default=20.0, help="drop points closer than this to the site (m)")
    ap.add_argument("--max-dist", type=float, default=0.0, help="drop points farther than this from the site (0 = off)")
    ap.add_argument("--rsrp-min", type=float, default=-156.0)
    ap.add_argument("--rsrp-max", type=float, default=-20.0)
    ap.add_argument("--keep-inside", action="store_true", help="keep bins that fall inside obstacle boxes")
    ap.add_argument("--out", help="output CSV (default <world-dir>/query_points.csv)")
    ap.add_argument("--overlay-world", action="store_true",
                    help="also write <world>_with_points.sdf with the points drawn (visual only)")
    return ap.parse_args(argv)


def choose(colnames, explicit, preset_val, key, required):
    for c in (explicit, preset_val):
        if c:
            return find_col(colnames, c, required=required)
    return find_col(colnames, CANDIDATES[key], required=required)


def main(argv=None):
    a = parse_args(argv)
    meta = load_meta(os.path.join(a.world_dir, "site_meta.json"))
    world_path = os.path.join(a.world_dir, meta["world_file"])
    fr = meta["frame"]
    frame = geo.LocalFrame(fr["lat0"], fr["lon0"], fr.get("h0", 0.0), fr["rotation_deg"])
    half = float(meta["half_size_m"])
    rx_h_default = float(meta.get("rx_height_m", 1.5))
    sites = meta["sites"]
    preset = PRESETS.get(a.preset, {})
    filters = [RowFilter(e) for e in (preset.get("filters", []) + a.filter)]
    assign = a.assign or preset.get("assign", "auto")

    lat_l, lon_l, rsrp_l, pci_l, site_l, alt_l, elev_l = [], [], [], [], [], [], []
    n_rows = n_kept = 0
    for path in a.csv:
        rows = read_csv_rows(path)
        first = next(rows, None)
        if first is None:
            continue
        names = list(first.keys())
        c_lat = choose(names, a.lat_col, preset.get("lat"), "lat", True)
        c_lon = choose(names, a.lon_col, preset.get("lon"), "lon", True)
        c_rsrp = choose(names, a.rsrp_col, preset.get("rsrp"), "rsrp", True)
        c_pci = choose(names, a.pci_col, preset.get("pci"), "pci", False)
        c_site = choose(names, a.site_col, preset.get("site"), "site", False)
        c_alt = find_col(names, a.alt_col, required=True) if a.alt_col else None
        c_elev = choose(names, a.elev_col, None, "elev", False)
        print(f"{os.path.basename(path)}: lat={c_lat} lon={c_lon} rsrp={c_rsrp} pci={c_pci} site={c_site}"
              + (f" alt={c_alt}" if c_alt else "") + (f" elev={c_elev}" if c_elev else ""))
        colmap = {}

        def take(r):
            nonlocal n_kept
            if filters and not all(f(r, colmap) for f in filters):
                return
            la, lo, rs = to_float(r.get(c_lat)), to_float(r.get(c_lon)), to_float(r.get(c_rsrp))
            if la is None or lo is None or rs is None or not (a.rsrp_min <= rs <= a.rsrp_max):
                return
            if abs(la) < 1e-6 and abs(lo) < 1e-6:
                return
            lat_l.append(la), lon_l.append(lo), rsrp_l.append(rs)
            pci_l.append(str(r.get(c_pci, "")).strip() if c_pci else "")
            site_l.append(str(r.get(c_site, "")).strip() if c_site else "")
            alt_l.append(to_float(r.get(c_alt)) if c_alt else None)
            elev_l.append(to_float(r.get(c_elev)) if c_elev else None)
            n_kept += 1

        n_rows += 1
        take(first)
        for r in rows:
            n_rows += 1
            take(r)
    print(f"rows read {n_rows}, valid after filters {n_kept}")
    if not n_kept:
        raise SystemExit("No usable rows. Check --filter / column names.")

    x, y = frame.to_local(np.array(lat_l), np.array(lon_l))
    rsrp = np.array(rsrp_l)
    inside_area = (np.abs(x) <= half) & (np.abs(y) <= half)
    print(f"inside the {2 * half:.0f} m modelled square: {int(inside_area.sum())}")

    # ---- site assignment -----------------------------------------------------------
    sx = np.array([s["x"] for s in sites])
    sy = np.array([s["y"] for s in sites])
    sid = [str(s["site_id"]) for s in sites]
    site_pcis = [set(map(str, s.get("pcis", []))) for s in sites]
    have_site_col = any(site_l)
    have_pci = any(pci_l) and any(site_pcis)
    if assign == "auto":
        if have_site_col and any(v in sid for v in set(site_l)):
            assign = "site"
        elif have_pci:
            assign = "pci"
        else:
            assign = "nearest"
    print(f"site assignment rule: {assign}")
    d_all = np.hypot(x[:, None] - sx[None, :], y[:, None] - sy[None, :])
    idx = np.full(len(x), -1)
    if assign == "site":
        lut = {s: i for i, s in enumerate(sid)}
        idx = np.array([lut.get(v, -1) for v in site_l])
    elif assign == "pci":
        for k, p in enumerate(pci_l):
            cand = [i for i, ps in enumerate(site_pcis) if p in ps]
            if cand:
                idx[k] = min(cand, key=lambda i: d_all[k, i])
    elif assign == "nearest":
        idx = np.argmin(d_all, axis=1)
    else:
        idx = np.zeros(len(x), dtype=int)
    ok = inside_area & (idx >= 0)
    print(f"assigned to a site of this world: {int(ok.sum())}")
    if not ok.any():
        raise SystemExit("No rows could be assigned to the world's sites. Try --assign nearest or check PCIs.")

    # receiver heights
    if a.alt_col:
        rxh = np.array([v if v is not None else rx_h_default for v in alt_l], dtype=float)
        if a.alt_round > 0:
            rxh = np.round(rxh / a.alt_round) * a.alt_round
    else:
        rxh = np.full(len(x), rx_h_default)
    elev = np.array([np.nan if v is None else v for v in elev_l], dtype=float)

    # ---- binning --------------------------------------------------------------------
    b = a.bin if a.bin > 0 else 1e-6
    bi = np.floor((x + half) / b).astype(np.int64)
    bj = np.floor((y + half) / b).astype(np.int64)
    groups = {}
    for k in np.nonzero(ok)[0]:
        key = (int(bi[k]), int(bj[k]), int(idx[k]), float(rxh[k]))
        groups.setdefault(key, {}).setdefault(pci_l[k], []).append(k)
    obs = load_obstacles(world_path)
    bmin, bmax = obstacles_to_arrays(obs)

    out_rows, dropped_inside, dropped_few, dropped_dist = [], 0, 0, 0
    for (i, j, s, h), by_pci in groups.items():
        best = None
        for pci, ks in by_pci.items():
            ks = np.array(ks)
            if len(ks) < a.min_samples and a.bin > 0:
                continue
            lin = 10 ** (rsrp[ks] / 10.0)
            lm = 10 * math.log10(lin.mean())
            if best is None or lm > best[0]:
                best = (lm, pci, ks)
        if best is None:
            dropped_few += 1
            continue
        lm, pci, ks = best
        px, py = float(x[ks].mean()), float(y[ks].mean())
        if bmin.size:
            ins = ((bmin[:, 0] <= px) & (px <= bmax[:, 0]) & (bmin[:, 1] <= py) & (py <= bmax[:, 1]) &
                   (bmin[:, 2] <= h) & (h <= bmax[:, 2])).any()
        else:
            ins = False
        if ins and not a.keep_inside:
            dropped_inside += 1
            continue
        d = math.hypot(px - sx[s], py - sy[s])
        if d < a.min_dist or (a.max_dist and d > a.max_dist):
            dropped_dist += 1
            continue
        la, lo = frame.to_latlon(px, py)
        brg = float(frame.local_to_compass(px - sx[s], py - sy[s]))
        out_rows.append({
            "site_id": sid[s], "plugin_name": sites[s].get("plugin_name", sid[s]),
            "x": round(px, 2), "y": round(py, 2), "lat": round(float(la), 7), "lon": round(float(lo), 7),
            "rx_h": h, "dist2d_m": round(d, 1), "bearing_deg": round(brg, 1),
            "rsrp_dbm": round(lm, 2), "rsrp_median_dbm": round(float(np.median(rsrp[ks])), 2),
            "rsrp_std_db": round(float(np.std(rsrp[ks])), 2), "n": int(len(ks)), "best_pci": pci,
            "ground_elev": (round(float(np.nanmean(elev[ks])), 1) if np.isfinite(elev[ks]).any() else ""),
            "inside_obstacle": int(bool(ins)),
        })
    out_rows.sort(key=lambda r: (r["site_id"], r["dist2d_m"]))
    for n, r in enumerate(out_rows):
        r["point_id"] = n
    out = a.out or os.path.join(a.world_dir, "query_points.csv")
    cols = ["point_id", "site_id", "plugin_name", "x", "y", "lat", "lon", "rx_h", "dist2d_m", "bearing_deg",
            "rsrp_dbm", "rsrp_median_dbm", "rsrp_std_db", "n", "best_pci", "ground_elev", "inside_obstacle"]
    with open(out, "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=cols)
        w.writeheader()
        w.writerows(out_rows)
    print(f"bins kept {len(out_rows)}; dropped: inside obstacle {dropped_inside}, too few samples {dropped_few}, "
          f"distance limits {dropped_dist}")
    per_site = {}
    for r in out_rows:
        per_site[r["site_id"]] = per_site.get(r["site_id"], 0) + 1
    for k, v in sorted(per_site.items(), key=lambda t: -t[1]):
        print(f"   site {k:<16s} {v:6d} points")
    print(f"wrote {out}")
    if a.overlay_world:
        write_overlay(world_path, out_rows)


def write_overlay(world_path, rows):
    """Copy of the world with the measurement bins drawn as small coloured posts (visual only;
    the model name contains 'gnb' so HeatmapPlugin never treats it as an obstacle)."""
    with open(world_path, "r", encoding="utf-8") as fh:
        xml = fh.read()
    vis = []
    for r in rows:
        t = min(max((r["rsrp_dbm"] + 120.0) / 60.0, 0.0), 1.0)
        cr, cg, cb = (t, 1 - abs(t - 0.5) * 2, 1 - t)
        vis.append(f'        <visual name="p{r["point_id"]}"><pose>{r["x"]} {r["y"]} 0.6 0 0 0</pose>'
                   f"<geometry><box><size>1.6 1.6 1.2</size></box></geometry><material>"
                   f"<ambient>{cr:.2f} {cg:.2f} {cb:.2f} 1</ambient><diffuse>{cr:.2f} {cg:.2f} {cb:.2f} 1</diffuse>"
                   f"<emissive>{cr * 0.5:.2f} {cg * 0.5:.2f} {cb * 0.5:.2f} 1</emissive></material></visual>\n")
    model = ('    <model name="gnb_measurement_overlay">\n      <static>true</static>\n      <link name="link">\n'
             + "".join(vis) + "      </link>\n    </model>\n")
    xml = xml.replace("  </world>", model + "  </world>")
    out = world_path.replace(".sdf", "_with_points.sdf")
    with open(out, "w", encoding="utf-8") as fh:
        fh.write(xml)
    print(f"wrote {out} (blue = weak ... red = strong; points must sit on streets/open ground)")


if __name__ == "__main__":
    main()
