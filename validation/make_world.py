#!/usr/bin/env python3
"""
make_world.py - build a Gazebo Fortress (SDF 1.8) world of a real area for the
5G HeatmapPlugin (github.com/BestNkhumeleni/5g_heatmap_gazeebo).

What it does
  1. Downloads OpenStreetMap buildings (and optionally woods/tree rows) for the area
     through the Overpass API, or reads a local Overpass-JSON / GeoJSON file.
  2. Projects everything into a local metric frame (x = East, y = North, origin at the
     site centre). With --align auto the frame is yawed so the street grid lines up
     with the x/y axes.
  3. Converts every footprint into a few AXIS-ALIGNED <box> collisions. This matters:
     HeatmapPlugin builds each obstacle's AABB from the <box><size> only and ignores
     rotation, so a rotated box would be read with the wrong footprint.
  4. Writes the HeatmapPlugin block with the real gNB sites (legacy <gnb_pose> for the
     primary site so the single-gNB `main` branch works, plus indexed <gnb_N_*> entries
     for the multi-gNB branch), a ground plane, visual-only mast markers and the GUI.
  5. Writes site_meta.json (frame definition, sites in local coordinates, provenance)
     used by prepare_measurements.py, offline_models.py and compare.py.

Model naming follows the plugin rules: obstacle models never contain "ground", "gnb"
or "sun"; markers do contain "gnb" so they are never treated as obstacles.

Examples
  python3 make_world.py --site sites/vienna_dense_core.json
  python3 make_world.py --name my_area --center -33.9249,18.4241 --half-size 400 \\
          --gnb "-33.9240,18.4230,30,site_A" --align auto
  python3 make_world.py --site sites/vienna_midrise.json --cells-csv <estimated_cells.csv> \\
          --height-raster BKM.tif --ground-raster GLM.tif

Building data (c) OpenStreetMap contributors, ODbL 1.0 - keep the attribution that
site_meta.json records if you publish figures made from these worlds.
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import math
import os
import re
import sys
import time
import urllib.parse
import urllib.request
from xml.sax.saxutils import escape

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import geo  # noqa: E402
from common import Site, load_sites_from_cells  # noqa: E402

OVERPASS_ENDPOINTS = [
    "https://overpass-api.de/api/interpreter",
    "https://overpass.private.coffee/api/interpreter",
    "https://maps.mail.ru/osm/tools/overpass/api/interpreter",
]

MATERIALS = {
    #            diffuse rgb            specular  alpha   (thesis convention: grey=concrete,
    "concrete": ((0.62, 0.62, 0.62), 0.20, 1.0),   #      blue tint=glass, high specular=reflective,
    "brick":    ((0.66, 0.46, 0.38), 0.15, 1.0),   #      semi-transparent=penetrable)
    "glass":    ((0.55, 0.68, 0.86), 0.90, 1.0),
    "metal":    ((0.56, 0.58, 0.62), 0.90, 1.0),
    "wood":     ((0.60, 0.50, 0.35), 0.10, 1.0),
    "vegetation": ((0.25, 0.55, 0.25), 0.05, 0.5),
}

DEFAULTS = {
    "name": "site",
    "half_size_m": 400.0,
    "align": "auto",
    "max_boxes_per_building": 4,
    "min_coverage": 0.9,
    "default_height_m": 10.0,
    "level_height_m": 3.0,
    "vegetation": False,
    "vegetation_height_m": 12.0,
    "tree_row_width_m": 8.0,
    "frequency_hz": 3.5e9,
    "tx_power_dbm": 18.0,
    "tx_gain_dbi": 21.0,
    "rx_height_m": 1.5,
    "propagation_model": "3gpp_uma",
    "combine_mode": "best_server",
    "wall_loss_db": 15.0,
    "reflection_coeff": 0.7,
    "grid": 128,
    "max_gnbs": 20,
    "raster_stat": "median",
    "sectors": False,
    "sector_hpbw_deg": 65.0,
    "rt_strict_reflections": False,
    "use_sdf_materials": False,
}


# --------------------------------------------------------------------------------------
# configuration
# --------------------------------------------------------------------------------------
def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--site", help="site preset JSON (see sites/)")
    ap.add_argument("--name", help="world name (also output folder name)")
    ap.add_argument("--center", help="lat,lon of the world origin")
    ap.add_argument("--half-size", type=float, help="half side of the square area in metres")
    ap.add_argument("--out", help="output folder (default worlds/<name>)")
    ap.add_argument("--osm-file", help="use a local Overpass JSON or GeoJSON instead of downloading")
    ap.add_argument("--refresh", action="store_true", help="re-download OSM even if a cache exists")
    ap.add_argument("--overpass-url", help="custom Overpass endpoint")
    ap.add_argument("--align", help="'auto', 'none' or a yaw in degrees (CCW from East)")
    ap.add_argument("--max-boxes", type=int, help="max axis-aligned boxes per building (default 4)")
    ap.add_argument("--default-height", type=float, help="height for buildings without height/levels")
    ap.add_argument("--vegetation", action="store_true", default=None, help="add woods/tree rows as semi-transparent boxes")
    ap.add_argument("--no-vegetation", dest="vegetation", action="store_false")
    ap.add_argument("--gnb", action="append", default=[],
                    help="lat,lon,height_m[,name[,tx_dbm[,gain_dbi[,freq_hz]]]] (repeatable)")
    ap.add_argument("--cells-csv", help="cell table (e.g. Vienna 'estimated cells') to take gNB sites from")
    ap.add_argument("--cells-tech", help="regex on the technology column (default 'nr|5g')")
    ap.add_argument("--cells-band", help="keep cells in this band: n78, n77, n41, n1 ... or min-max MHz")
    ap.add_argument("--primary", help="site_id of the primary gNB (default: nearest to centre)")
    ap.add_argument("--height-raster", help="GeoTIFF with building heights (nDSM/BKM) to override OSM heights")
    ap.add_argument("--ground-raster", help="GeoTIFF terrain model (subtracted if the height raster is absolute; "
                                           "also used to report terrain relief)")
    ap.add_argument("--raster-epsg", type=int, help="EPSG of the rasters if not embedded")
    ap.add_argument("--raster-stat", choices=["median", "p75", "p90", "max"], help="per-building height statistic")
    ap.add_argument("--raster-mode", choices=["auto", "absolute", "relative"],
                    help="height raster holds absolute elevations (ground raster subtracted) or heights above ground")
    ap.add_argument("--freq", type=float, help="carrier frequency in Hz for all gNBs")
    ap.add_argument("--tx-dbm", type=float, help="plugin tx power (see README: per-RE EPRE for RSRP)")
    ap.add_argument("--tx-gain", type=float, help="plugin tx antenna gain dBi")
    ap.add_argument("--model", help="initial propagation model: 3gpp_uma, 3gpp_umi, free_space, ray_tracing, hybrid")
    ap.add_argument("--grid", type=int, help="heatmap grid size (cells per side)")
    ap.add_argument("--sectors", action="store_true", default=None,
                    help="one plugin gNB per sector (site azimuths) with the TR 38.901 sector pattern")
    ap.add_argument("--sector-hpbw", type=float, help="sector horizontal beamwidth in degrees (default 65)")
    ap.add_argument("--strict-reflections", action="store_true", default=None,
                    help="write <rt_strict_reflections>true (opt-in ray-tracing fix)")
    ap.add_argument("--sdf-materials", action="store_true", default=None,
                    help="write <use_sdf_materials>true (per-obstacle materials from <material>)")
    argv = list(sys.argv[1:] if argv is None else argv)
    # allow southern/western coordinates without '=': --center -33.92,18.42  ->  --center=-33.92,18.42
    fixed, i = [], 0
    while i < len(argv):
        if argv[i] in ("--center", "--gnb") and i + 1 < len(argv) and re.match(r"^-\d", argv[i + 1]):
            fixed.append(f"{argv[i]}={argv[i + 1]}")
            i += 2
        else:
            fixed.append(argv[i])
            i += 1
    return ap.parse_args(fixed)


def load_config(args):
    cfg = dict(DEFAULTS)
    base_dir = os.getcwd()
    if args.site:
        with open(args.site, "r", encoding="utf-8") as fh:
            cfg.update(json.load(fh))
        base_dir = os.path.dirname(os.path.abspath(args.site))
    over = {
        "name": args.name, "half_size_m": args.half_size, "align": args.align,
        "max_boxes_per_building": args.max_boxes, "default_height_m": args.default_height,
        "vegetation": args.vegetation, "frequency_hz": args.freq, "tx_power_dbm": args.tx_dbm,
        "tx_gain_dbi": args.tx_gain, "propagation_model": args.model, "grid": args.grid,
        "height_raster": args.height_raster, "ground_raster": args.ground_raster,
        "raster_stat": args.raster_stat, "raster_mode": args.raster_mode, "cells_csv": args.cells_csv,
        "primary_site": args.primary, "sectors": args.sectors, "sector_hpbw_deg": args.sector_hpbw,
        "rt_strict_reflections": args.strict_reflections, "use_sdf_materials": args.sdf_materials,
    }
    cfg.update({k: v for k, v in over.items() if v is not None})
    if args.center:
        lat, lon = [float(t) for t in args.center.split(",")]
        cfg["center"] = {"lat": lat, "lon": lon}
    if args.cells_tech:
        cfg.setdefault("cells", {})["tech_regex"] = args.cells_tech
    if args.cells_band:
        cfg.setdefault("cells", {})["band"] = args.cells_band
    if args.gnb:
        gl = []
        for i, g in enumerate(args.gnb):
            t = [s.strip() for s in g.split(",")]
            d = {"lat": float(t[0]), "lon": float(t[1]), "height_m": float(t[2]),
                 "site_id": t[3] if len(t) > 3 and t[3] else f"site_{i}"}
            if len(t) > 4 and t[4]:
                d["tx_power_dbm"] = float(t[4])
            if len(t) > 5 and t[5]:
                d["tx_gain_dbi"] = float(t[5])
            if len(t) > 6 and t[6]:
                d["freq_hz"] = float(t[6])
            gl.append(d)
        cfg["gnbs"] = gl
    if "center" not in cfg and not cfg.get("gnbs"):
        raise SystemExit("Give --center or a --site preset (or at least one --gnb).")
    todo = []
    gn = cfg.get("gnbs") or []
    if "TODO" in json.dumps(cfg.get("center", "")) and gn and "TODO" not in json.dumps(gn):
        cfg["center"] = {"lat": sum(float(g["lat"]) for g in gn) / len(gn),
                         "lon": sum(float(g["lon"]) for g in gn) / len(gn)}
        print(f"  centre taken from the gNB site(s): {cfg['center']['lat']:.6f},{cfg['center']['lon']:.6f}")
    if "TODO" in json.dumps(cfg.get("center", "")):
        todo.append("center (or pass --center lat,lon)")
    if "TODO" in json.dumps(cfg.get("gnbs", [])):
        todo.append("gnbs (or pass --gnb lat,lon,height[,name] per site)")
    if str(cfg.get("cells_csv", "")).startswith("TODO"):
        todo.append("cells_csv (or pass --cells-csv <file>)")
    if todo:
        raise SystemExit("This preset is a template - fill in: " + "; ".join(todo) +
                         (f"\nHint: {cfg['todo_hint']}" if cfg.get("todo_hint") else ""))
    for key in ("cells_csv", "height_raster", "ground_raster", "osm_file"):
        v = cfg.get(key)
        if v and not os.path.isabs(v) and not os.path.exists(v):
            alt = os.path.join(base_dir, v)
            if os.path.exists(alt):
                cfg[key] = alt
    if args.osm_file:
        cfg["osm_file"] = args.osm_file
    if args.freq:
        cfg["frequency_hz_override"] = args.freq
    return cfg


def band_limits(band):
    if not band:
        return None, None
    table = {"n78": (3300e6, 3800e6), "n77": (3300e6, 4200e6), "n41": (2496e6, 2690e6),
             "n1": (2110e6, 2170e6), "n3": (1805e6, 1880e6), "n28": (758e6, 803e6)}
    if band in table:
        return table[band]
    lo, hi = band.split("-")
    return float(lo) * 1e6, float(hi) * 1e6


# --------------------------------------------------------------------------------------
# OSM download
# --------------------------------------------------------------------------------------
def overpass_query(s, w, n, e, vegetation):
    bb = f"({s:.7f},{w:.7f},{n:.7f},{e:.7f})"
    parts = [f'way["building"]{bb};', f'relation["building"]["type"="multipolygon"]{bb};']
    if vegetation:
        parts += [f'way["natural"="wood"]{bb};', f'relation["natural"="wood"]{bb};',
                  f'way["landuse"="forest"]{bb};', f'relation["landuse"="forest"]{bb};',
                  f'way["natural"="tree_row"]{bb};', f'way["natural"="scrub"]{bb};']
    return "[out:json][timeout:240];\n(\n  " + "\n  ".join(parts) + "\n);\nout body geom;\n"


def download_overpass(query, endpoints, retries=2):
    body = urllib.parse.urlencode({"data": query}).encode()
    last = None
    for url in endpoints:
        for attempt in range(retries):
            try:
                req = urllib.request.Request(url, data=body, headers={
                    "User-Agent": "gazebo-5g-validation/1.0 (thesis tooling)",
                    "Content-Type": "application/x-www-form-urlencoded"})
                with urllib.request.urlopen(req, timeout=300) as resp:
                    return json.loads(resp.read().decode("utf-8")), url
            except Exception as exc:  # noqa: BLE001 - report and try the next mirror
                last = exc
                print(f"  Overpass {url} failed ({exc}); retrying...")
                time.sleep(3 * (attempt + 1))
    raise SystemExit(f"Could not download OSM data: {last}\n"
                     "Save the query below at https://overpass-turbo.eu (Export > raw OSM data JSON) and "
                     f"pass the file with --osm-file:\n{query}")


def get_features(cfg, out_dir, frame, half):
    src = {}
    if cfg.get("osm_file"):
        with open(cfg["osm_file"], "r", encoding="utf-8") as fh:
            data = json.load(fh)
        src["file"] = os.path.abspath(cfg["osm_file"])
    else:
        r = half * math.sqrt(2.0) + 30.0          # covers the square for any yaw
        s, w, n, e = geo.bbox_from_center(frame.lat0, frame.lon0, r)
        cache = os.path.join(out_dir, "osm_raw.json")
        query = overpass_query(s, w, n, e, cfg.get("vegetation"))
        if os.path.exists(cache) and not cfg.get("_refresh"):
            with open(cache, "r", encoding="utf-8") as fh:
                data = json.load(fh)
            if data.get("_query") != query:
                data = None
        else:
            data = None
        if data is None:
            print("  downloading OSM data from Overpass ...")
            eps = [cfg["overpass_url"]] if cfg.get("overpass_url") else OVERPASS_ENDPOINTS
            data, url = download_overpass(query, eps)
            data["_query"] = query
            data["_endpoint"] = url
            data["_downloaded_utc"] = dt.datetime.now(dt.timezone.utc).isoformat(timespec="seconds")
            with open(cache, "w", encoding="utf-8") as fh:
                json.dump(data, fh)
        else:
            print(f"  using cached {cache}")
        src.update({"overpass_endpoint": data.get("_endpoint"), "downloaded_utc": data.get("_downloaded_utc"),
                    "bbox_swne": [s, w, n, e], "cache_file": "osm_raw.json"})
    if "elements" in data:
        feats = geo.parse_overpass(data)
        src["osm_base_timestamp"] = (data.get("osm3s") or {}).get("timestamp_osm_base")
    elif data.get("type") == "FeatureCollection":
        feats = geo.parse_geojson(data)
    else:
        raise SystemExit("Unrecognised OSM file: expected Overpass JSON ('elements') or a GeoJSON FeatureCollection")
    return feats, src


# --------------------------------------------------------------------------------------
# geometry building
# --------------------------------------------------------------------------------------
def to_local_polys(feat, frame):
    out = []
    for poly in feat.polygons:
        rings = []
        for ring in poly:
            a = np.asarray(ring, dtype=float)
            x, y = frame.to_local(a[:, 0], a[:, 1])
            rings.append(np.column_stack([x, y]))
        out.append(rings)
    return out


def buffer_polyline(pts, width):
    """Rectangles around each segment of a polyline (for tree rows)."""
    polys = []
    for (x1, y1), (x2, y2) in zip(pts[:-1], pts[1:]):
        dx, dy = x2 - x1, y2 - y1
        length = math.hypot(dx, dy)
        if length < 0.1:
            continue
        nx, ny = -dy / length * width / 2, dx / length * width / 2
        polys.append([np.array([[x1 + nx, y1 + ny], [x2 + nx, y2 + ny], [x2 - nx, y2 - ny],
                                [x1 - nx, y1 - ny], [x1 + nx, y1 + ny]])])
    return polys


def clip_rect(cx, cy, sx, sy, half):
    x0, x1 = max(cx - sx / 2, -half), min(cx + sx / 2, half)
    y0, y1 = max(cy - sy / 2, -half), min(cy + sy / 2, half)
    if x1 - x0 < 0.2 or y1 - y0 < 0.2:
        return None
    return 0.5 * (x0 + x1), 0.5 * (y0 + y1), x1 - x0, y1 - y0


def sample_points_in_polys(polys, spacing, max_pts=400):
    pts = np.vstack([r for rings in polys for r in rings])
    xmin, ymin = pts.min(axis=0)
    xmax, ymax = pts.max(axis=0)
    sp = max(spacing, math.sqrt(max((xmax - xmin) * (ymax - ymin), 1e-6) / max_pts))
    nx = max(1, int((xmax - xmin) / sp))
    ny = max(1, int((ymax - ymin) / sp))
    mask = geo.rasterize(polys, xmin, ymin, sp, nx, ny)
    jj, ii = np.nonzero(mask)
    xs = xmin + (ii + 0.5) * sp
    ys = ymin + (jj + 0.5) * sp
    if len(xs) == 0:
        c = pts.mean(axis=0)
        xs, ys = np.array([c[0]]), np.array([c[1]])
    return xs, ys


def raster_height(polys, frame, hr, gr, stat, mode="auto"):
    """Building height from a raster. mode: 'relative' (nDSM: values are heights above ground),
    'absolute' (DSM/BKM in metres above sea level: the ground raster is subtracted) or 'auto'."""
    xs, ys = sample_points_in_polys(polys, max(hr.pixel_size, 1.0))
    lat, lon = frame.to_latlon(xs, ys)
    v = hr.sample(lat, lon)
    if gr is not None and mode != "relative":
        g = gr.sample(lat, lon)
        absolute = mode == "absolute"
        if mode == "auto":
            gm, vm = np.nanmedian(g) if np.isfinite(g).any() else np.nan, np.nanmedian(v) if np.isfinite(v).any() else np.nan
            absolute = bool(np.isfinite(gm) and np.isfinite(vm) and gm > 20.0 and vm > 0.5 * gm)
        if absolute:
            v = v - g
    v = v[np.isfinite(v)]
    if v.size == 0:
        return None
    q = {"median": 50, "p75": 75, "p90": 90, "max": 100}[stat]
    h = float(np.percentile(v, q))
    return h if h >= 2.0 else None


def build_boxes(feats, frame, cfg, half, hr=None, gr=None):
    boxes, stats = [], {"buildings": 0, "skipped": 0, "outside": 0, "height_src": {}, "veg_features": 0}
    lvl_h, def_h = cfg["level_height_m"], cfg["default_height_m"]
    th = dict(geo.TYPE_HEIGHTS)
    th.update(cfg.get("type_heights", {}))
    maxb, mincov = int(cfg["max_boxes_per_building"]), float(cfg["min_coverage"])
    coverage = []
    for f in feats:
        polys = to_local_polys(f, frame) if f.kind != "tree_row" else None
        if f.kind == "building":
            pts = np.vstack([r for rings in polys for r in rings])
            if pts[:, 0].max() < -half or pts[:, 0].min() > half or pts[:, 1].max() < -half or pts[:, 1].min() > half:
                stats["outside"] += 1
                continue
            hh = geo.building_height(f.tags, def_h, lvl_h, th)
            if hh is None:
                stats["skipped"] += 1
                continue
            h, hmin, src = hh
            if hr is not None:
                rh = raster_height(polys, frame, hr, gr, cfg["raster_stat"], cfg.get("raster_mode", "auto"))
                if rh is not None:
                    h, src = rh, "raster"
                    if h < hmin + 1.0:      # raster roof below the OSM min_height (overhang/bridge part):
                        hmin = 0.0          # model it as a solid block from the ground
            if h - hmin < 0.5:              # degenerate part - a zero-height box crashes DART
                stats["skipped"] += 1
                continue
            rects, cov, _area = geo.footprint_to_rects(polys, max_boxes=maxb, min_coverage=mincov)
            if not rects:
                stats["skipped"] += 1
                continue
            coverage.append(cov)
            mat = geo.classify_material(f.tags)
            kept = 0
            for (cx, cy, sx, sy) in rects:
                c = clip_rect(cx, cy, sx, sy, half)
                if c:
                    boxes.append(geo.Box(*c, z0=hmin, z1=h, kind="building", src_id=f.fid, material=mat))
                    kept += 1
            if kept:
                stats["buildings"] += 1
                stats["height_src"][src] = stats["height_src"].get(src, 0) + 1
        elif cfg.get("vegetation"):
            if f.kind == "tree_row":
                ring = np.asarray(f.polygons[0][0], dtype=float)
                x, y = frame.to_local(ring[:, 0], ring[:, 1])
                pieces = [[p] for p in buffer_polyline(np.column_stack([x, y]), cfg["tree_row_width_m"])]
                maxv, mincv = 4, 0.8          # each segment separately
            else:
                pieces, maxv, mincv = [polys], 12, 0.85
            if not pieces:
                continue
            pts = np.vstack([r for piece in pieces for rings in piece for r in rings])
            if not ((np.abs(pts[:, 0]) <= half) & (np.abs(pts[:, 1]) <= half)).any():
                continue
            h = geo.parse_length_m(f.tags.get("height")) or (
                3.0 if f.tags.get("natural") == "scrub" else cfg["vegetation_height_m"])
            rects = []
            for piece in pieces:
                r_, _cov, _ = geo.footprint_to_rects(piece, max_boxes=maxv, min_coverage=mincv,
                                                     res_min=1.0, res_max=6.0, cells_long_side=60)
                rects += r_
            for (cx, cy, sx, sy) in rects:
                c = clip_rect(cx, cy, sx, sy, half)
                if c:
                    boxes.append(geo.Box(*c, z0=0.0, z1=h, kind="vegetation", src_id=f.fid, material="vegetation"))
            stats["veg_features"] += 1
    stats["mean_footprint_coverage"] = float(np.mean(coverage)) if coverage else None
    return boxes, stats


# --------------------------------------------------------------------------------------
# gNB sites
# --------------------------------------------------------------------------------------
def collect_sites(cfg, frame, half):
    sites = []
    for i, g in enumerate(cfg.get("gnbs", []) or []):
        sites.append(Site(site_id=str(g.get("site_id", g.get("name", f"site_{i}"))), lat=float(g["lat"]),
                          lon=float(g["lon"]), height_m=float(g.get("height_m", 25.0)),
                          freq_hz=float(g.get("freq_hz", cfg["frequency_hz"])),
                          tx_power_dbm=g.get("tx_power_dbm"), tx_gain_dbi=g.get("tx_gain_dbi"),
                          azimuths_deg=list(g.get("azimuths_deg", [])), pcis=[str(p) for p in g.get("pcis", [])],
                          note=g.get("note", "from config")))
    if cfg.get("cells_csv"):
        cc = cfg.get("cells", {})
        lo, hi = band_limits(cc.get("band"))
        found = load_sites_from_cells(cfg["cells_csv"], tech_regex=cc.get("tech_regex", r"(?i)nr|5g"),
                                      freq_min_hz=lo, freq_max_hz=hi,
                                      default_height=float(cc.get("default_height_m", 25.0)),
                                      overrides=cc.get("columns"))
        radius = float(cc.get("search_half_size_m", half))
        for s in found:
            x, y = frame.to_local(s.lat, s.lon)
            if abs(float(x)) <= radius and abs(float(y)) <= radius:
                sites.append(s)
        print(f"  {len(found)} sites in cell table, {len(sites)} inside the area")
    if not sites:
        print("  WARNING: no gNB sites given; a placeholder gNB is put at the origin (10 m).")
        sites = [Site(site_id="placeholder", lat=frame.lat0, lon=frame.lon0, height_m=10.0,
                      note="placeholder - replace with the real site")]
    for s in sites:
        x, y = frame.to_local(s.lat, s.lon)
        s.x, s.y = float(x), float(y)
    prim = cfg.get("primary_site")
    if prim:
        sites.sort(key=lambda s: (s.site_id != str(prim), math.hypot(s.x, s.y)))
        if sites[0].site_id != str(prim):
            print(f"  WARNING: primary site {prim} not found; using nearest to centre")
    else:
        sites.sort(key=lambda s: math.hypot(s.x, s.y))
    maxg = int(cfg["max_gnbs"])
    if len(sites) > maxg:
        print(f"  keeping the {maxg} sites nearest to the primary (of {len(sites)})")
        p = sites[0]
        sites = [p] + sorted(sites[1:], key=lambda s: math.hypot(s.x - p.x, s.y - p.y))[:maxg - 1]
    return sites


def host_building_check(sites, boxes):
    warn = []
    for s in sites:
        for b in boxes:
            if b.kind != "building":
                continue
            if abs(s.x - b.cx) <= b.sx / 2 + 3.0 and abs(s.y - b.cy) <= b.sy / 2 + 3.0 and b.z1 > s.height_m:
                warn.append(f"site {s.site_id}: antenna {s.height_m:.1f} m is below roof {b.z1:.1f} m of "
                            f"building {b.src_id} within 3 m - check heights (estimated heights are approximate)")
                break
    return warn


# --------------------------------------------------------------------------------------
# SDF writing
# --------------------------------------------------------------------------------------
def fmt(v):
    return f"{v:.3f}".rstrip("0").rstrip(".") if abs(v) < 1e6 else f"{v:.1f}"


def material_xml(name, indent):
    (r, g, b), spec, alpha = MATERIALS.get(name, MATERIALS["concrete"])
    p = " " * indent
    t = f"{p}<material>\n"
    t += f"{p}  <ambient>{r:.2f} {g:.2f} {b:.2f} {alpha:.2f}</ambient>\n"
    t += f"{p}  <diffuse>{r:.2f} {g:.2f} {b:.2f} {alpha:.2f}</diffuse>\n"
    t += f"{p}  <specular>{spec:.2f} {spec:.2f} {spec:.2f} 1</specular>\n"
    t += f"{p}</material>\n"
    if alpha < 1.0:
        t += f"{p}<transparency>{1.0 - alpha:.2f}</transparency>\n"
    return t


_SAFE = re.compile(r"[^A-Za-z0-9_-]")


def safe_name(s):
    """SDFormat names: no '::', no spaces; keep it to [A-Za-z0-9_-]."""
    return _SAFE.sub("_", str(s))[:40]


def boxes_model_xml(model_name, boxes):
    out = [f'    <model name="{model_name}">\n      <static>true</static>\n      <link name="link">\n']
    for i, b in enumerate(boxes):
        pose = f"{fmt(b.cx)} {fmt(b.cy)} {fmt(b.cz)} 0 0 0"
        size = f"{fmt(b.sx)} {fmt(b.sy)} {fmt(b.sz)}"
        tag = safe_name(b.src_id)
        out.append(f'        <collision name="c{i}_{tag}">\n'
                   f"          <pose>{pose}</pose>\n"
                   f"          <geometry><box><size>{size}</size></box></geometry>\n"
                   f"        </collision>\n"
                   f'        <visual name="v{i}_{tag}">\n'
                   f"          <pose>{pose}</pose>\n"
                   f"          <geometry><box><size>{size}</size></box></geometry>\n"
                   + material_xml(b.material, 10) +
                   "        </visual>\n")
    out.append("      </link>\n    </model>\n")
    return "".join(out)


def gnb_marker_xml(i, s, frame):
    name = f"gnb_site_{i}"
    h = max(s.height_m, 1.0)
    t = [f'    <model name="{name}">\n      <static>true</static>\n'
         f"      <pose>{fmt(s.x)} {fmt(s.y)} 0 0 0 0</pose>\n      <link name=\"link\">\n"
         f'        <visual name="mast"><pose>0 0 {fmt(h / 2)} 0 0 0</pose>'
         f"<geometry><cylinder><radius>0.4</radius><length>{fmt(h)}</length></cylinder></geometry>"
         f"<material><ambient>0.8 0.1 0.1 1</ambient><diffuse>0.8 0.1 0.1 1</diffuse></material></visual>\n"
         f'        <visual name="antenna"><pose>0 0 {fmt(h)} 0 0 0</pose>'
         f"<geometry><sphere><radius>1.5</radius></sphere></geometry>"
         f"<material><ambient>1 0.2 0.2 1</ambient><diffuse>1 0.2 0.2 1</diffuse>"
         f"<emissive>0.6 0 0 1</emissive></material></visual>\n"]
    for k, az in enumerate(s.azimuths_deg[:6]):
        # compass azimuth -> local yaw (visual only; markers never become obstacles)
        e, n = math.sin(math.radians(az)), math.cos(math.radians(az))
        yaw_enu = math.atan2(n, e)
        yaw = yaw_enu - math.radians(frame.rotation_deg)
        dx, dy = 6.0 * math.cos(yaw), 6.0 * math.sin(yaw)
        t.append(f'        <visual name="sector_{k}"><pose>{fmt(dx)} {fmt(dy)} {fmt(h)} 0 0 {yaw:.4f}</pose>'
                 f"<geometry><box><size>12 0.4 0.4</size></box></geometry>"
                 f"<material><ambient>1 0.6 0 1</ambient><diffuse>1 0.6 0 1</diffuse></material></visual>\n")
    t.append("      </link>\n    </model>\n")
    return "".join(t)


def compass_to_world_yaw(az_deg, rotation_deg):
    """Compass azimuth (0 = N, clockwise) -> world-frame yaw (deg, CCW from +x), in [-180, 180)."""
    yaw = (90.0 - az_deg) - rotation_deg
    return (yaw + 180.0) % 360.0 - 180.0


def plugin_entries(sites, cfg, frame):
    """List of (site, plugin_name, boresight_yaw_or_None). Legacy gNB_0 is always entry 0."""
    out = []
    for si, s in enumerate(sites):
        azs = s.azimuths_deg if cfg.get("sectors") else []
        if not azs:
            out.append((s, None))
        else:
            for az in azs:
                out.append((s, compass_to_world_yaw(float(az), frame.rotation_deg)))
    named = []
    for k, (s, yaw) in enumerate(out):
        if k == 0:
            name = "gNB_0"
        elif yaw is None:
            name = s.site_id
        else:
            idx = sum(1 for (s2, y2) in out[:k] if s2 is s)
            name = f"{s.site_id}_s{idx}"
        named.append((s, name, yaw))
    return named


def plugin_xml(cfg, sites, size, entries):
    grid = int(cfg["grid"])
    p = sites[0]
    tx = float(p.tx_power_dbm if p.tx_power_dbm is not None else cfg["tx_power_dbm"])
    gain = float(p.tx_gain_dbi if p.tx_gain_dbi is not None else cfg["tx_gain_dbi"])
    freq = float(cfg.get("frequency_hz_override") or p.freq_hz or cfg["frequency_hz"])
    L = ['    <plugin filename="libHeatmapPlugin.so" name="heatmap_plugin::HeatmapPlugin">\n',
         f"      <!-- heatmap covers the whole {fmt(size)} m area at zoom 1 -->\n",
         f"      <grid_w>{grid}</grid_w>\n      <grid_h>{grid}</grid_h>\n",
         f"      <cell_size>{fmt(size / grid)}</cell_size>\n",
         f"      <world_width>{fmt(size)}</world_width>\n      <world_height>{fmt(size)}</world_height>\n",
         "      <view_center_x>0</view_center_x>\n      <view_center_y>0</view_center_y>\n",
         "      <initial_zoom>1.0</initial_zoom>\n      <min_zoom>0.25</min_zoom>\n      <max_zoom>32</max_zoom>\n",
         f"      <frequency_hz>{freq:.0f}</frequency_hz>\n",
         "      <!-- tx_dbm/tx_gain_dbi: per-resource-element EPRE + beam gain so that the output reads\n"
         "           like SS-RSRP. They are ASSUMPTIONS; compare.py also reports offset-calibrated errors. -->\n",
         f"      <tx_dbm>{fmt(tx)}</tx_dbm>\n      <tx_gain_dbi>{fmt(gain)}</tx_gain_dbi>\n",
         "      <rx_gain_dbi>0.0</rx_gain_dbi>\n",
         f"      <tx_height>{fmt(p.height_m)}</tx_height>\n      <rx_height>{fmt(cfg['rx_height_m'])}</rx_height>\n",
         f"      <!-- primary site '{escape(p.site_id)}' = legacy gNB_0 -->\n",
         f"      <gnb_pose>{fmt(p.x)} {fmt(p.y)} {fmt(p.height_m)} 0 0 0</gnb_pose>\n"]
    if entries[0][2] is not None:
        L.append(f"      <gnb_boresight_deg>{entries[0][2]:.2f}</gnb_boresight_deg>\n")
    if any(e[2] is not None for e in entries):
        L.append("      <!-- sectors: TR 38.901 pattern, boresight = world yaw (deg CCW from +x) -->\n"
                 f"      <sector_hpbw_deg>{fmt(float(cfg['sector_hpbw_deg']))}</sector_hpbw_deg>\n"
                 "      <sector_max_atten_db>30</sector_max_atten_db>\n")
    others = entries[1:]
    if others:
        L.append("      <!-- further gNBs / sectors (the legacy gnb_pose above is gNB_0) -->\n")
        L.append(f"      <gnb_count>{len(others)}</gnb_count>\n")
        for i, (s, name, yaw) in enumerate(others):
            stx = s.tx_power_dbm if s.tx_power_dbm is not None else cfg["tx_power_dbm"]
            sg = s.tx_gain_dbi if s.tx_gain_dbi is not None else cfg["tx_gain_dbi"]
            L.append(f"      <gnb_{i}_pose>{fmt(s.x)} {fmt(s.y)} {fmt(s.height_m)} 0 0 0</gnb_{i}_pose>\n"
                     f"      <gnb_{i}_name>{escape(name)}</gnb_{i}_name>\n"
                     f"      <gnb_{i}_tx_power>{fmt(float(stx))}</gnb_{i}_tx_power>\n"
                     f"      <gnb_{i}_tx_gain>{fmt(float(sg))}</gnb_{i}_tx_gain>\n"
                     f"      <gnb_{i}_frequency>{(s.freq_hz or freq):.0f}</gnb_{i}_frequency>\n")
            if yaw is not None:
                L.append(f"      <gnb_{i}_boresight_deg>{yaw:.2f}</gnb_{i}_boresight_deg>\n")
    L += [f"      <propagation_model>{cfg['propagation_model']}</propagation_model>\n",
          f"      <combine_mode>{cfg['combine_mode']}</combine_mode>\n",
          f"      <wall_loss_db>{fmt(cfg['wall_loss_db'])}</wall_loss_db>\n",
          f"      <reflection_coeff>{fmt(cfg['reflection_coeff'])}</reflection_coeff>\n",
          "      <include_shadowing>false</include_shadowing>\n",
          "      <max_reflections>1</max_reflections>\n",
          "      <enable_click_query>true</enable_click_query>\n",
          "      <!-- opt-in fixes (false = original thesis behaviour) -->\n",
          f"      <rt_strict_reflections>{'true' if cfg.get('rt_strict_reflections') else 'false'}</rt_strict_reflections>\n",
          f"      <use_sdf_materials>{'true' if cfg.get('use_sdf_materials') else 'false'}</use_sdf_materials>\n",
          "    </plugin>\n"]
    return "".join(L)


GUI_XML = """    <gui fullscreen="0">
      <plugin filename="GzScene3D" name="3D View">
        <ignition-gui>
          <title>3D View</title>
          <property type="bool" key="showTitleBar">true</property>
          <property type="string" key="state">docked</property>
        </ignition-gui>
        <engine>ogre2</engine>
        <scene>scene</scene>
        <ambient_light>0.4 0.4 0.4</ambient_light>
        <background_color>0.8 0.8 0.8</background_color>
        <camera_pose>{cx} {cy} {cz} 0 0.6 2.35</camera_pose>
        <camera_clip><near>0.5</near><far>{far}</far></camera_clip>
      </plugin>
      <plugin filename="WorldControl" name="World control">
        <ignition-gui>
          <title>World control</title>
          <property type="bool" key="showTitleBar">false</property>
          <property type="bool" key="resizable">false</property>
          <property type="double" key="height">72</property>
          <property type="double" key="width">121</property>
          <property type="double" key="z">1</property>
          <property type="string" key="state">floating</property>
          <anchors target="3D View"><line own="left" target="left"/><line own="bottom" target="bottom"/></anchors>
        </ignition-gui>
        <play_pause>true</play_pause>
        <step>true</step>
        <start_paused>false</start_paused>
      </plugin>
      <plugin filename="WorldStats" name="World stats">
        <ignition-gui>
          <title>World stats</title>
          <property type="bool" key="showTitleBar">false</property>
          <property type="bool" key="resizable">false</property>
          <property type="double" key="height">110</property>
          <property type="double" key="width">290</property>
          <property type="double" key="z">1</property>
          <property type="string" key="state">floating</property>
          <anchors target="3D View"><line own="right" target="right"/><line own="bottom" target="bottom"/></anchors>
        </ignition-gui>
        <sim_time>true</sim_time>
        <real_time>true</real_time>
        <real_time_factor>true</real_time_factor>
        <iterations>true</iterations>
      </plugin>
      <plugin filename="ImageDisplay" name="RF Heatmap">
        <ignition-gui>
          <title>RF Signal Heatmap</title>
          <property type="bool" key="showTitleBar">true</property>
          <property type="string" key="state">docked</property>
        </ignition-gui>
        <topic>/gnb/heatmap</topic>
      </plugin>
      <plugin filename="EntityTree" name="Entity tree">
        <ignition-gui>
          <title>Entity tree</title>
          <property type="bool" key="showTitleBar">true</property>
          <property type="string" key="state">docked</property>
        </ignition-gui>
      </plugin>
    </gui>
"""


def world_xml(cfg, frame, half, boxes, sites, prov, entries):
    size = 2.0 * half
    name = cfg["name"]
    b = [x for x in boxes if x.kind == "building"]
    v = [x for x in boxes if x.kind == "vegetation"]
    head = (f'<?xml version="1.0" ?>\n'
            f"<!--\n  {escape(name)}: generated by make_world.py on {prov['generated_utc']}\n"
            f"  Origin (x=0,y=0) = lat {frame.lat0:.7f}, lon {frame.lon0:.7f}; +x axis bearing "
            f"{frame.x_axis_bearing_deg():.2f} deg (yaw {frame.rotation_deg:.2f} deg CCW from East).\n"
            f"  Area: {fmt(size)} m x {fmt(size)} m. {len(b)} building boxes, {len(v)} vegetation boxes, "
            f"{len(sites)} gNB site(s).\n"
            f"  Building data (c) OpenStreetMap contributors, ODbL 1.0 (unless another source is noted in "
            f"site_meta.json).\n  Use site_meta.json + prepare_measurements.py for lat/lon <-> x/y.\n-->\n"
            f'<sdf version="1.8">\n  <world name="{escape(name)}">\n'
            '    <physics name="1ms" type="ignored">\n      <max_step_size>0.001</max_step_size>\n'
            "      <real_time_factor>1.0</real_time_factor>\n    </physics>\n"
            '    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>\n'
            '    <plugin filename="ignition-gazebo-scene-broadcaster-system" '
            'name="ignition::gazebo::systems::SceneBroadcaster"/>\n'
            '    <plugin filename="ignition-gazebo-user-commands-system" '
            'name="ignition::gazebo::systems::UserCommands"/>\n')
    parts = [head, plugin_xml(cfg, sites, size, entries),
             GUI_XML.format(cx=fmt(0.7 * half), cy=fmt(-0.7 * half), cz=fmt(0.6 * half), far=fmt(max(5000.0, 8 * half))),
             '    <light type="directional" name="sun">\n      <cast_shadows>false</cast_shadows>\n'
             "      <pose>0 0 100 0 0 0</pose>\n      <diffuse>0.8 0.8 0.8 1</diffuse>\n"
             "      <specular>0.2 0.2 0.2 1</specular>\n      <direction>-0.5 0.1 -0.9</direction>\n    </light>\n"]
    if abs(frame.rotation_deg) < 1e-9:
        parts.append("    <spherical_coordinates>\n      <surface_model>EARTH_WGS84</surface_model>\n"
                     "      <world_frame_orientation>ENU</world_frame_orientation>\n"
                     f"      <latitude_deg>{frame.lat0:.8f}</latitude_deg>\n"
                     f"      <longitude_deg>{frame.lon0:.8f}</longitude_deg>\n"
                     "      <elevation>0</elevation>\n      <heading_deg>0</heading_deg>\n"
                     "    </spherical_coordinates>\n")
    g = fmt(size + 200.0)
    parts.append('    <model name="ground_plane">\n      <static>true</static>\n      <link name="link">\n'
                 f"        <collision name=\"collision\"><geometry><plane><normal>0 0 1</normal><size>{g} {g}</size>"
                 "</plane></geometry></collision>\n"
                 f"        <visual name=\"visual\"><geometry><plane><normal>0 0 1</normal><size>{g} {g}</size>"
                 "</plane></geometry>\n          <material><ambient>0.5 0.5 0.5 1</ambient><diffuse>0.5 0.5 0.5 1</diffuse>"
                 "<specular>0.1 0.1 0.1 1</specular></material>\n        </visual>\n      </link>\n    </model>\n")
    if b:
        parts.append(boxes_model_xml("osm_buildings", b))
    if v:
        parts.append(boxes_model_xml("vegetation", v))
    for i, s in enumerate(sites):
        parts.append(gnb_marker_xml(i, s, frame))
    parts.append("  </world>\n</sdf>\n")
    return "".join(parts)


# --------------------------------------------------------------------------------------
def main(argv=None):
    args = parse_args(argv)
    cfg = load_config(args)
    cfg["_refresh"] = args.refresh
    if args.overpass_url:
        cfg["overpass_url"] = args.overpass_url
    half = float(cfg["half_size_m"])
    if "center" in cfg:
        lat0, lon0 = float(cfg["center"]["lat"]), float(cfg["center"]["lon"])
    else:
        lat0, lon0 = float(cfg["gnbs"][0]["lat"]), float(cfg["gnbs"][0]["lon"])
    # default: validation/worlds/<name> (kept apart from the repository's hand-made worlds/)
    out_dir = args.out or os.path.join(os.path.dirname(os.path.abspath(__file__)), "worlds", cfg["name"])
    os.makedirs(out_dir, exist_ok=True)
    print(f"[{cfg['name']}] centre {lat0:.6f},{lon0:.6f}  area {2 * half:.0f} m x {2 * half:.0f} m -> {out_dir}")

    frame0 = geo.LocalFrame(lat0, lon0)
    feats, src = get_features(cfg, out_dir, frame0, half)
    nb = sum(1 for f in feats if f.kind == "building")
    print(f"  {len(feats)} OSM features ({nb} buildings)")

    align = str(cfg.get("align", "auto")).lower()
    strength = None
    if align == "auto":
        rings = [np.column_stack(frame0.to_local(np.asarray(r)[:, 0], np.asarray(r)[:, 1]))
                 for f in feats if f.kind == "building" for poly in f.polygons for r in poly]
        rot, strength = geo.dominant_orientation(rings)
        print(f"  auto-align: yaw {rot:+.1f} deg ({strength * 100:.0f}% of wall length within +-5 deg)")
    elif align in ("none", "0", ""):
        rot = 0.0
    else:
        rot = float(align)
    frame = geo.LocalFrame(lat0, lon0, rotation_deg=rot)

    hr = gr = None
    if cfg.get("height_raster") or cfg.get("ground_raster"):
        bnds = geo.bbox_from_center(lat0, lon0, half * math.sqrt(2.0) + 50.0)
        if cfg.get("height_raster"):
            hr = geo.RasterSampler(cfg["height_raster"], bnds, args.raster_epsg)
        if cfg.get("ground_raster"):
            gr = geo.RasterSampler(cfg["ground_raster"], bnds, args.raster_epsg)

    boxes, stats = build_boxes(feats, frame, cfg, half, hr, gr)
    nbx = sum(1 for b in boxes if b.kind == "building")
    nvx = len(boxes) - nbx
    print(f"  {stats['buildings']} buildings -> {nbx} boxes; {nvx} vegetation boxes; height sources {stats['height_src']}")
    if stats.get("mean_footprint_coverage") is not None:
        print(f"  mean footprint area captured by the boxes: {stats['mean_footprint_coverage'] * 100:.1f}%")
    if len(boxes) > 4000:
        print(f"  WARNING: {len(boxes)} obstacles - the plugin is O(N) per grid point (O(4N) for ray tracing); "
              "consider a smaller --half-size or --max-boxes 2.")

    terrain = None
    if gr is not None:
        gx, gy = np.meshgrid(np.linspace(-half, half, 41), np.linspace(-half, half, 41))
        la, lo = frame.to_latlon(gx.ravel(), gy.ravel())
        z = gr.sample(la, lo)
        z = z[np.isfinite(z)]
        if z.size:
            terrain = {"min": float(z.min()), "max": float(z.max()), "p5": float(np.percentile(z, 5)),
                       "p95": float(np.percentile(z, 95))}
            relief = terrain["p95"] - terrain["p5"]
            print(f"  terrain relief p5-p95: {relief:.1f} m" +
                  ("  WARNING: the plugin assumes flat ground; prefer flatter areas" if relief > 15 else ""))

    sites = collect_sites(cfg, frame, half)
    warns = host_building_check(sites, boxes)
    for w in warns:
        print("  WARNING:", w)

    prov = {"generated_utc": dt.datetime.now(dt.timezone.utc).isoformat(timespec="seconds")}
    entries = plugin_entries(sites, cfg, frame)
    xml = world_xml(cfg, frame, half, boxes, sites, prov, entries)
    world_path = os.path.join(out_dir, f"{cfg['name']}.sdf")
    with open(world_path, "w", encoding="utf-8") as fh:
        fh.write(xml)

    with open(os.path.join(out_dir, "boxes.csv"), "w", encoding="utf-8") as fh:
        fh.write("kind,src_id,material,cx,cy,sx,sy,z0,z1\n")
        for bx in boxes:
            fh.write(f"{bx.kind},{bx.src_id},{bx.material},{bx.cx:.3f},{bx.cy:.3f},{bx.sx:.3f},{bx.sy:.3f},"
                     f"{bx.z0:.2f},{bx.z1:.2f}\n")

    names_by_site = {}
    for s_, name, _yaw in entries:
        names_by_site.setdefault(s_.site_id, []).append(name)
    plugin_names = [names_by_site[s.site_id][0] for s in sites]
    meta = {
        "name": cfg["name"], "description": cfg.get("description", ""),
        "world_file": os.path.basename(world_path),
        "frame": frame.as_dict(), "half_size_m": half,
        "area_local": {"xmin": -half, "xmax": half, "ymin": -half, "ymax": half},
        "rx_height_m": cfg["rx_height_m"],
        "sites": [dict(s.as_dict(), x=s.x, y=s.y, plugin_name=pn, plugin_names=names_by_site[s.site_id])
                  for s, pn in zip(sites, plugin_names)],
        "counts": {"building_boxes": nbx, "vegetation_boxes": nvx, **{k: v for k, v in stats.items() if k != "height_src"},
                   "height_sources": stats["height_src"]},
        "align": {"mode": align, "yaw_deg": rot, "grid_strength": strength},
        "terrain": terrain,
        "sources": {"buildings": src, "height_raster": cfg.get("height_raster"),
                    "ground_raster": cfg.get("ground_raster"), "cells_csv": cfg.get("cells_csv"),
                    "data_links": cfg.get("data_links", {}),
                    "attribution": "Building data (c) OpenStreetMap contributors, ODbL 1.0"},
        "plugin_defaults": {k: cfg[k] for k in ("frequency_hz", "tx_power_dbm", "tx_gain_dbi", "propagation_model",
                                                 "wall_loss_db", "reflection_coeff", "grid", "sectors",
                                                 "rt_strict_reflections", "use_sdf_materials")},
        "measurements": cfg.get("measurements", {}),
        "warnings": warns, "generated_utc": prov["generated_utc"],
    }
    with open(os.path.join(out_dir, "site_meta.json"), "w", encoding="utf-8") as fh:
        json.dump(meta, fh, indent=2)
    print(f"  wrote {world_path}\n  wrote {os.path.join(out_dir, 'site_meta.json')}")
    for s in sites:
        print(f"    site {s.site_id:<16s} x={s.x:8.1f} y={s.y:8.1f} h={s.height_m:5.1f} m  f={s.freq_hz / 1e9:.3f} GHz  "
              f"PCIs {','.join(s.pcis) or '-'}  plugin gNB(s): {', '.join(names_by_site[s.site_id])}")
    return world_path


if __name__ == "__main__":
    main()
