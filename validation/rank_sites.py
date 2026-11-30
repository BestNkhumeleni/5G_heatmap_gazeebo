#!/usr/bin/env python3
"""
rank_sites.py - find the gNB sites with the most measurements around them, so you can centre a
world where the drive test actually went (useful for the large Vienna dataset).

  python3 rank_sites.py --cells <estimated_cells.csv> --meas <scanner_nr.csv> --band n78 --radius 400

Prints the top sites with coordinates, height, sectors and the number of samples within --radius
that belong to that site (by site-id column or PCI), plus a ready-to-run make_world.py command.
"""
from __future__ import annotations

import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import RowFilter, find_col, load_sites_from_cells, read_csv_rows, to_float  # noqa: E402
from make_world import band_limits  # noqa: E402


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cells", required=True)
    ap.add_argument("--meas", required=True, nargs="+")
    ap.add_argument("--band", default="n78")
    ap.add_argument("--tech", default=r"(?i)nr|5g")
    ap.add_argument("--radius", type=float, default=400.0)
    ap.add_argument("--filter", action="append", default=[])
    ap.add_argument("--top", type=int, default=15)
    a = ap.parse_args(argv)

    lo, hi = band_limits(a.band)
    sites = load_sites_from_cells(a.cells, tech_regex=a.tech, freq_min_hz=lo, freq_max_hz=hi)
    print(f"{len(sites)} {a.band} sites in {a.cells}")
    lat0 = float(np.median([s.lat for s in sites]))
    kx = 111_320.0 * math.cos(math.radians(lat0))
    ky = 111_132.0
    sx = np.array([s.lon for s in sites]) * kx
    sy = np.array([s.lat for s in sites]) * ky
    by_id = {s.site_id: i for i, s in enumerate(sites)}
    by_pci = {}
    for i, s in enumerate(sites):
        for p in s.pcis:
            by_pci.setdefault(p, []).append(i)
    counts = np.zeros(len(sites), dtype=int)
    filters = [RowFilter(e) for e in a.filter]
    for path in a.meas:
        rows = read_csv_rows(path)
        first = next(rows, None)
        if first is None:
            continue
        names = list(first.keys())
        c_lat = find_col(names, ["latitude", "lat"])
        c_lon = find_col(names, ["longitude", "lon", "lng"])
        c_site = find_col(names, ["gnb_id_dummy", "gnb_id", "site_id"], required=False)
        c_pci = find_col(names, ["pci", "nr_pci", "pcid"], required=False)
        colmap = {}
        for r in [first] + list(rows):
            if filters and not all(f(r, colmap) for f in filters):
                continue
            la, lo_ = to_float(r.get(c_lat)), to_float(r.get(c_lon))
            if la is None or lo_ is None:
                continue
            cand = []
            if c_site and str(r.get(c_site, "")).strip() in by_id:
                cand = [by_id[str(r[c_site]).strip()]]
            elif c_pci:
                cand = by_pci.get(str(r.get(c_pci, "")).strip(), [])
            if not cand:
                continue
            x, y = lo_ * kx, la * ky
            i = min(cand, key=lambda k: (sx[k] - x) ** 2 + (sy[k] - y) ** 2)
            if math.hypot(sx[i] - x, sy[i] - y) <= a.radius:
                counts[i] += 1
    order = np.argsort(-counts)[:a.top]
    print(f"\n{'site_id':<18s}{'lat':>11s}{'lon':>11s}{'h(m)':>7s}{'sect':>6s}{'samples':>10s}")
    for i in order:
        s = sites[i]
        print(f"{s.site_id:<18s}{s.lat:11.6f}{s.lon:11.6f}{s.height_m:7.1f}{len(s.azimuths_deg):6d}{counts[i]:10d}")
    if len(order):
        s = sites[order[0]]
        print("\nexample:\n  python3 make_world.py --site sites/vienna_midrise.json --name vienna_site_"
              f"{s.site_id} --center={s.lat:.6f},{s.lon:.6f} --primary {s.site_id} --cells-csv {a.cells}")


if __name__ == "__main__":
    main()
