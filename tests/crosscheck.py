#!/usr/bin/env python3
"""
crosscheck.py - prove that validation/offline_models.py and the compiled C++ propagation models
(src/PropagationModels.cc via tests/propagation_crosscheck) give the same numbers.

Builds the synthetic self-test city, a grid of receiver points (1.5 m and 30 m), then runs both
implementations for five configurations (original behaviour, strict reflections, SDF materials,
sector patterns, everything on) and the material-mapping table. Fails if any value differs by more
than --tol dB.

  cmake -S tests -B build_tests && cmake --build build_tests
  python3 tests/crosscheck.py --bin build_tests/propagation_crosscheck
"""
import argparse
import copy
import csv
import os
import subprocess
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
VAL = os.path.join(HERE, "..", "validation")
sys.path.insert(0, VAL)
import offline_models as om  # noqa: E402
from common import gnbs_from_plugin_params, load_obstacles, load_plugin_params, obstacles_to_arrays  # noqa: E402

MODELS = ["free_space", "3gpp_umi", "3gpp_uma", "ray_tracing", "hybrid", "3gpp_rma"]


def build_world(tmp):
    subprocess.run([sys.executable, os.path.join(VAL, "selftest", "make_synthetic_osm.py")], check=True,
                   stdout=subprocess.DEVNULL)
    osm = os.path.join(VAL, "selftest", "synthetic_osm.json")
    out = os.path.join(tmp, "city")
    subprocess.run([sys.executable, os.path.join(VAL, "make_world.py"), "--name", "city", "--center",
                    "48.2085,16.3731", "--half-size", "300", "--osm-file", osm, "--vegetation", "--out", out,
                    "--gnb", "48.2087,16.3729,36,siteA", "--gnb", "48.2071,16.3760,28,siteB"],
                   check=True, stdout=subprocess.DEVNULL)
    return os.path.join(out, "city.sdf")


def write_inputs(tmp, obs, pen, gamma, gnbs, pts):
    po, pg, pp = (os.path.join(tmp, n) for n in ("obs.csv", "gnbs.csv", "pts.csv"))

    def r(v):  # full-precision text for a float (numpy 2 repr is 'np.float64(..)')
        return repr(float(v))
    with open(po, "w") as fh:
        fh.write("name,cx,cy,cz,sx,sy,sz,pen_db,gamma\n")
        for o, p, g in zip(obs, pen, gamma):
            fh.write(f"{o.model},{r(o.cx)},{r(o.cy)},{r(o.cz)},{r(o.sx)},{r(o.sy)},{r(o.sz)},{r(p)},{r(g)}\n")
    with open(pg, "w") as fh:
        fh.write("id,name,x,y,z,tx_dbm,gain_dbi,freq_hz,enabled,pattern,boresight_deg,hpbw_deg,max_atten_db,"
                 "downtilt_deg,vbw_deg\n")
        for g in gnbs:
            pt = g["pattern"]
            fh.write(f"{g['id']},{g['name']},{r(g['pos'][0])},{r(g['pos'][1])},{r(g['pos'][2])},{r(g['tx'])},"
                     f"{r(g['gain'])},{r(g['freq'])},{int(g['enabled'])},{int(pt['enabled'])},{r(pt['boresight'])},"
                     f"{r(pt['hpbw'])},{r(pt['max_atten'])},{r(pt['downtilt'])},{r(pt['vbw'])}\n")
    with open(pp, "w") as fh:
        fh.write("point_id,x,y,rx_h\n")
        for i, (x, y, h) in enumerate(pts):
            fh.write(f"{i},{r(x)},{r(y)},{r(h)}\n")
    return po, pg, pp


def run_case(name, binary, tmp, prm, obs, gnbs, pts, strict, materials, tol):
    bmin, bmax = obstacles_to_arrays(obs)
    pen, gamma, _ = om.obstacle_materials(obs, prm)
    po, pg, pp = write_inputs(tmp, obs, pen, gamma, gnbs, pts)
    out = os.path.join(tmp, f"cpp_{name.replace(' ', '_')}.csv")
    cmd = [binary, "--obstacles", po, "--gnbs", pg, "--points", pp, "--out", out, "--models", ",".join(MODELS),
           "--wall-loss", str(float(prm.get("wall_loss_db", 15))), "--gamma", str(float(prm.get("reflection_coeff", 0.7))),
           "--max-reflections", str(int(float(prm.get("max_reflections", 1)))),
           "--strict", "1" if strict else "0", "--materials", "1" if materials else "0"]
    subprocess.run(cmd, check=True)
    cpp = {}
    with open(out) as fh:
        for r in csv.DictReader(fh):
            cpp[(r["model"], int(r["point_id"]), r["gnb_name"])] = float(r["signal_dbm"])
    rx = np.array(pts, float)
    worst = 0.0
    for model in MODELS:
        for g in gnbs:
            py = om.predict(model, np.array(g["pos"], float), g, rx, rx[:, 2], bmin, bmax, prm,
                            strict=strict, materials=materials, pen=pen, gamma=gamma)
            c = np.array([cpp[(model, i, g["name"])] for i in range(len(pts))])
            d = np.abs(py - c)
            worst = max(worst, float(d.max()))
            if d.max() > tol:
                i = int(d.argmax())
                print(f"  MISMATCH {name} {model} {g['name']} point {i} {pts[i]}: python {py[i]:.6f} c++ {c[i]:.6f}")
    status = "OK " if worst <= tol else "FAIL"
    print(f"[{status}] {name:<22s} {len(MODELS)} models x {len(gnbs)} gNBs x {len(pts)} points, max |diff| = {worst:.2e} dB")
    return worst <= tol


def material_table(binary, tmp, tol):
    rng = np.random.default_rng(3)
    looks = [(0.62, 0.62, 0.62, 1.0, 0.2), (0.66, 0.46, 0.38, 1.0, 0.15), (0.55, 0.68, 0.86, 1.0, 0.9),
             (0.56, 0.58, 0.62, 1.0, 0.9), (0.60, 0.50, 0.35, 1.0, 0.1), (0.25, 0.55, 0.25, 0.5, 0.05),
             (0.3, 0.6, 0.4, 1.0, 0.1), (0.85, 0.75, 0.3, 1.0, 0.1), (0.2, 0.4, 0.7, 1.0, 0.1), (0, 0, 0, 1, 0)]
    looks += [tuple(rng.random(3)) + (float(rng.choice([1.0, rng.random()])), float(rng.random())) for _ in range(300)]
    pin, pout = os.path.join(tmp, "looks.csv"), os.path.join(tmp, "mats.csv")
    with open(pin, "w") as fh:
        fh.write("r,g,b,opacity,specular,freq_hz\n")
        for lk in looks:
            fh.write(",".join(repr(float(v)) for v in lk) + ",3500000000.0\n")
    subprocess.run([binary, "--materials-in", pin, "--materials-out", pout], check=True)
    ok = True
    with open(pout) as fh:
        for lk, r in zip(looks, csv.DictReader(fh)):
            nm, pen, gam = om.material_from_appearance(*lk, 3.5e9, om.material_mapping_from_params({}))
            if nm != r["name"] or abs(pen - float(r["pen_db"])) > tol or abs(gam - float(r["gamma"])) > tol:
                ok = False
                print(f"  MISMATCH material {lk}: python {nm} {pen} {gam} | c++ {r['name']} {r['pen_db']} {r['gamma']}")
    print(f"[{'OK ' if ok else 'FAIL'}] {'material mapping':<22s} {len(looks)} appearances")
    return ok


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bin", required=True, help="path to the propagation_crosscheck executable")
    ap.add_argument("--tol", type=float, default=1e-6)
    a = ap.parse_args()
    binary = os.path.abspath(a.bin)
    with tempfile.TemporaryDirectory() as tmp:
        world = build_world(tmp)
        prm = load_plugin_params(world)
        prm["max_reflections"] = "1"
        obs = load_obstacles(world)
        gnbs = gnbs_from_plugin_params(prm)
        xs = np.linspace(-280, 280, 15)
        pts = [(float(x), float(y), 1.5) for x in xs for y in xs] + [(float(x), 40.0, 30.0) for x in xs]
        sector = copy.deepcopy(gnbs)
        for k, g in enumerate(sector):
            g["pattern"].update(enabled=True, boresight=35.0 + 120.0 * k, hpbw=65.0, max_atten=30.0)
        sector[0]["pattern"].update(downtilt=6.0, vbw=10.0)
        results = [
            run_case("original behaviour", binary, tmp, prm, obs, gnbs, pts, False, False, a.tol),
            run_case("strict reflections", binary, tmp, prm, obs, gnbs, pts, True, False, a.tol),
            run_case("SDF materials", binary, tmp, prm, obs, gnbs, pts, False, True, a.tol),
            run_case("sector patterns", binary, tmp, prm, obs, sector, pts, False, False, a.tol),
            run_case("all options on", binary, tmp, prm, obs, sector, pts, True, True, a.tol),
            material_table(binary, tmp, a.tol),
        ]
    for f in ("synthetic_osm.json",):
        p = os.path.join(VAL, "selftest", f)
        if os.path.exists(p):
            os.remove(p)
    sys.exit(0 if all(results) else 1)


if __name__ == "__main__":
    main()
