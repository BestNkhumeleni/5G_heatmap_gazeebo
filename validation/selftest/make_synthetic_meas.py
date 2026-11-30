"""Synthetic drive test for the self-test: truth = plugin UMa model + 3 dB EIRP offset + 4 dB shadowing + Rayleigh fading."""
import sys, csv, math, json, os
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, ".."))
import numpy as np, geo, common, offline_models as om
rng = np.random.default_rng(7)
LAT0, LON0, YAW = 48.2085, 16.3731, 31.0
frame = geo.LocalFrame(LAT0, LON0)
def rot(x, y):
    c, s = math.cos(math.radians(YAW)), math.sin(math.radians(YAW)); return x*c - y*s, x*s + y*c
pts = []
for i in range(7):            # vertical streets
    xs = -207 + i*54
    for y in np.arange(-180, 125, 2.0): pts.append((xs, y))
for j in range(7):            # horizontal streets
    ys = -177 + j*44
    for x in np.arange(-215, 115, 2.0): pts.append((x, ys))
pts = np.array(pts)
# truth: build obstacles from the generated world (rotation-aligned frame) -> evaluate UMa in that frame
world = os.path.join(HERE, "out/synth_city/synth_city.sdf"); meta = json.load(open(os.path.join(HERE, "out/synth_city/site_meta.json")))
wf = geo.LocalFrame(meta["frame"]["lat0"], meta["frame"]["lon0"], 0, meta["frame"]["rotation_deg"])
lat, lon = [], []
for x, y in pts:
    xr, yr = rot(x, y); la, lo = frame.to_latlon(xr, yr); lat.append(float(la)); lon.append(float(lo))
lat, lon = np.array(lat), np.array(lon)
gx, gy = wf.to_local(lat, lon)
prm = common.load_plugin_params(world); gnbs = common.gnbs_from_plugin_params(prm)
bmin, bmax = common.obstacles_to_arrays(common.load_obstacles(world))
rx = np.column_stack([gx, gy, np.full(len(gx), 1.5)])
truth = {}
for g in gnbs:
    truth[g["name"]] = om.predict("3gpp_uma", np.array(g["pos"]), g, rx, rx[:, 2], bmin, bmax, prm, "multi")
OFFSET, SIGMA = 3.0, 4.0
# spatially smooth shadowing per site: value per 20 m cell
rows = []
site_ids = {"gNB_0": "siteA", "siteB": "siteB"}
pci = {"siteA": ["101", "102", "103"], "siteB": ["201", "202", "203"]}
shadow = {}
for k in range(len(gx)):
    for g in gnbs:
        sid = site_ids[g["name"]]
        cell = (int(gx[k] // 20), int(gy[k] // 20), sid)
        if cell not in shadow: shadow[cell] = rng.normal(0, SIGMA)
        mean = truth[g["name"]][k]
        if mean <= -149: continue
        for rep in range(2):  # two samples per position, Rayleigh fading on power
            fad = 10*math.log10(rng.exponential(1.0))
            rows.append({"operator": "A", "channel_number": 636667, "pci": pci[sid][rep % 3],
                         "gnb_id_dummy": sid, "latitude": f"{lat[k]:.7f}", "longitude": f"{lon[k]:.7f}",
                         "rsrp_dbm": f"{mean + OFFSET + shadow[cell] + fad:.1f}"})
    # some LTE/n1 rows that must be filtered out
    rows.append({"operator": "A", "channel_number": 422000, "pci": "999", "gnb_id_dummy": "x",
                 "latitude": f"{lat[k]:.7f}", "longitude": f"{lon[k]:.7f}", "rsrp_dbm": "-70.0"})
with open(os.path.join(HERE, "synthetic_scanner_nr.csv"), "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
print("rows", len(rows), "positions", len(gx))
