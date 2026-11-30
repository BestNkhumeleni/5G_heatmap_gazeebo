"""Build a synthetic Overpass JSON (out geom) around a centre, for testing make_world.py.

City layout (local ENU metres, then rotated by GRID_YAW so it is NOT axis-aligned):
  * 6x6 grid of rectangular blocks 40x30 m, streets 14 m, heights from tags/levels/defaults
  * one L-shaped building, one courtyard block (multipolygon relation, outer split in 2 ways)
  * a building=roof canopy (must be skipped), an underground building (skipped)
  * a wood polygon and a tree_row line
"""
import json
import os
import math
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import geo  # noqa: E402

LAT0, LON0 = 48.2085, 16.3731
GRID_YAW = 31.0
frame = geo.LocalFrame(LAT0, LON0)
nid = [1000]


def rot(x, y, yaw=GRID_YAW):
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    return x * c - y * s, x * s + y * c


def ll(pts):
    out = []
    for x, y in pts:
        xr, yr = rot(x, y)
        la, lo = frame.to_latlon(xr, yr)
        out.append({"lat": round(float(la), 7), "lon": round(float(lo), 7)})
    return out


def way(wid, pts, tags, close=True):
    g = ll(pts + ([pts[0]] if close else []))
    return {"type": "way", "id": wid, "tags": tags, "geometry": g,
            "nodes": list(range(nid[0], nid[0] + len(g)))}


els = []
wid = 1
for i in range(6):
    for j in range(6):
        x0 = -200 + i * 54
        y0 = -170 + j * 44
        pts = [(x0, y0), (x0 + 40, y0), (x0 + 40, y0 + 30), (x0, y0 + 30)]
        k = (i * 6 + j) % 4
        tags = [{"building": "apartments", "height": "21"},
                {"building": "yes", "building:levels": "6"},
                {"building": "office", "height": "35 m"},
                {"building": "residential"}][k]
        els.append(way(wid, pts, dict(tags)))
        wid += 1
# L-shaped building (east)
L = [(140, -60), (200, -60), (200, -40), (160, -40), (160, 20), (140, 20)]
els.append(way(wid, L, {"building": "commercial", "building:levels": "4"})); wid += 1
# courtyard block as a multipolygon relation; outer ring split into two ways
outer = [(130, 60), (210, 60), (210, 130), (130, 130)]
inner = [(150, 80), (190, 80), (190, 110), (150, 110)]
o1 = ll([outer[0], outer[1], outer[2]])
o2 = ll([outer[2], outer[3], outer[0]])
inn = ll(inner + [inner[0]])
els.append({"type": "relation", "id": 77, "tags": {"type": "multipolygon", "building": "yes", "height": "24"},
            "members": [{"type": "way", "ref": 501, "role": "outer", "geometry": o1},
                        {"type": "way", "ref": 502, "role": "outer", "geometry": o2[::-1]},
                        {"type": "way", "ref": 503, "role": "inner", "geometry": inn}]})
# skipped structures
els.append(way(wid, [(-260, 150), (-230, 150), (-230, 170), (-260, 170)], {"building": "roof"})); wid += 1
els.append(way(wid, [(-260, 190), (-230, 190), (-230, 210), (-260, 210)],
               {"building": "yes", "location": "underground"})); wid += 1
# vegetation
els.append(way(wid, [(-300, -300), (-220, -300), (-220, -230), (-300, -230)], {"natural": "wood"})); wid += 1
els.append(way(wid, [(-150, 220), (0, 240), (120, 215)], {"natural": "tree_row"}, close=False)); wid += 1
data = {"version": 0.6, "osm3s": {"timestamp_osm_base": "2026-11-30T12:00:00Z"}, "elements": els}
json.dump(data, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "synthetic_osm.json"), "w"))
print("elements:", len(els))
