#!/usr/bin/env python3
"""
offline_models.py - numpy re-implementation of the HeatmapPlugin propagation models
(src/PropagationModels.cc + GnbReceivedPowerDbm / CalculateSignalAtPoint), so thousands of
measurement points can be evaluated in seconds and the Gazebo results can be cross-checked.

It follows the C++ line by line, including the original behaviour that the opt-in flags fix:
  * <rt_strict_reflections>  only reflections with tx and rx in front of the face and both
                             legs unobstructed (default off = original single-bounce rule)
  * <use_sdf_materials>      per-obstacle penetration loss / reflection coefficient from the
                             SDF <material> (thesis 3.4.1 mapping; default off = wall_loss_db
                             and reflection_coeff for every obstacle)
  * gnb_[N_]boresight_deg    3GPP TR 38.901 sector pattern per gNB (default omni)
  * 3gpp_rma                 TR 38.901 Rural Macro model
Flags are read from the world's plugin block; --strict-reflections / --sdf-materials override.
tests/crosscheck.py checks that this file and the compiled C++ agree to < 1e-6 dB.
Shadowing is off (deterministic), as in the thesis comparisons.

  python3 offline_models.py --world worlds/x/x.sdf --points worlds/x/query_points.csv \\
      --models 3gpp_uma,3gpp_umi,free_space,ray_tracing,hybrid,3gpp_rma --out worlds/x/pred_offline.csv
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import (gnbs_from_plugin_params, load_obstacles, load_plugin_params,  # noqa: E402
                    obstacles_to_arrays, plugin_bool)

C = 299792458.0
MODELS = ("free_space", "3gpp_umi", "3gpp_uma", "ray_tracing", "hybrid", "3gpp_rma")
ALIASES = {"fspl": "free_space", "umi": "3gpp_umi", "uma": "3gpp_uma", "raytracing": "ray_tracing",
           "rma": "3gpp_rma", "3gpp_rma_ref": "3gpp_rma"}


# --------------------------------------------------------------------------------------
# geometry (RayIntersectsAABB / IsLineOfSight / CountWallPenetrations)
# --------------------------------------------------------------------------------------
def fspl_db(d, f):
    d = np.maximum(d, 0.1)
    return 20.0 * np.log10(d) + 20.0 * np.log10(f) - 147.55


def slab_rays(orig, end, bmin, bmax):
    """RayIntersectsAABB for rays orig[k] -> end[k] (unit dir, maxDist = |end-orig|) vs every box.
    orig, end: (K,3) (orig may be (3,) for a common origin). Returns hit (K,M), tmin (K,M), L (K,)."""
    orig = np.broadcast_to(np.asarray(orig, float), end.shape)
    d = end - orig
    L = np.linalg.norm(d, axis=1)
    Ls = np.where(L < 1e-12, 1.0, L)
    u = d / Ls[:, None]
    k, m = len(end), len(bmin)
    tmin = np.zeros((k, m))
    tmax = np.repeat(L[:, None], m, axis=1)
    hit = np.ones((k, m), dtype=bool)
    for ax in range(3):
        o = orig[:, ax][:, None]
        dk = u[:, ax][:, None]
        small = np.abs(dk) < 1e-8
        outside = (o < bmin[None, :, ax]) | (o > bmax[None, :, ax])
        hit &= ~(small & outside)
        with np.errstate(divide="ignore", invalid="ignore"):
            inv = 1.0 / dk
            t1 = (bmin[None, :, ax] - o) * inv
            t2 = (bmax[None, :, ax] - o) * inv
        lo = np.where(small, -np.inf, np.minimum(t1, t2))
        hi = np.where(small, np.inf, np.maximum(t1, t2))
        tmin = np.maximum(tmin, lo)
        tmax = np.minimum(tmax, hi)
        hit &= ~(tmin > tmax)
    hit &= (tmax > 0) & (tmin < L[:, None])
    return hit, tmin, L


def inside_any(rx, bmin, bmax):
    if len(bmin) == 0:
        return np.zeros(len(rx), dtype=bool)
    return ((bmin[None, :, :] <= rx[:, None, :]) & (rx[:, None, :] <= bmax[None, :, :])).all(axis=2).any(axis=1)


def walls_and_los(tx, rx, bmin, bmax, pen=None):
    """walls (count), los, closest TraceRay hit, length, sum of per-obstacle penetration loss."""
    if len(bmin) == 0:
        z = np.zeros(len(rx))
        return z.astype(int), np.ones(len(rx), dtype=bool), z + np.inf, np.linalg.norm(rx - tx, axis=1), z
    hit, tmin, L = slab_rays(np.asarray(tx, float), rx, bmin, bmax)
    penm = hit & (tmin > 0.01) & (tmin < (L[:, None] - 0.01))
    walls = penm.sum(axis=1)
    pen_sum = (penm * pen[None, :]).sum(axis=1) if pen is not None else np.zeros(len(rx))
    los = walls == 0
    tr = np.where(hit & (tmin > 0.001) & (tmin < L[:, None]), tmin, np.inf).min(axis=1)
    small = L < 0.01
    los = los | small
    walls = np.where(small, 0, walls)
    pen_sum = np.where(small, 0.0, pen_sum)
    return walls, los, tr, L, pen_sum


def segments_blocked(orig, end, bmin, bmax, chunk_cells=3_000_000):
    """not IsLineOfSight(orig[k], end[k]) for many segments (chunked)."""
    k = len(end)
    out = np.zeros(k, dtype=bool)
    if k == 0 or len(bmin) == 0:
        return out
    step = max(1, int(chunk_cells // max(1, len(bmin))))
    for s in range(0, k, step):
        o, e = orig[s:s + step], end[s:s + step]
        hit, tmin, L = slab_rays(o, e, bmin, bmax)
        blk = (hit & (tmin > 0.01) & (tmin < (L[:, None] - 0.01))).any(axis=1)
        out[s:s + step] = blk & ~(L < 0.01)
    return out


# --------------------------------------------------------------------------------------
# 3GPP TR 38.901 path loss
# --------------------------------------------------------------------------------------
def umi_los_pl(d3, d2, f, hbs, hut):
    fc = f / 1e9
    dbp = 4.0 * (hbs - 1.0) * (hut - 1.0) * f / C
    pl1 = 32.4 + 21.0 * np.log10(d3) + 20.0 * np.log10(fc)
    pl2 = 32.4 + 40.0 * np.log10(d3) + 20.0 * np.log10(fc) - 9.5 * np.log10(dbp * dbp + (hbs - hut) ** 2)
    return np.where(d2 <= dbp, pl1, pl2)


def umi_nlos_pl(d3, d2, f, hbs, hut):
    fc = f / 1e9
    nl = 35.3 * np.log10(d3) + 22.4 + 21.3 * np.log10(fc) - 0.3 * (hut - 1.5)
    return np.maximum(nl, umi_los_pl(d3, d2, f, hbs, hut))


def uma_los_pl(d3, d2, f, hbs, hut):
    fc = f / 1e9
    dbp = 4.0 * (hbs - 1.0) * (hut - 1.0) * f / C
    pl1 = 28.0 + 22.0 * np.log10(d3) + 20.0 * np.log10(fc)
    pl2 = 28.0 + 40.0 * np.log10(d3) + 20.0 * np.log10(fc) - 9.0 * np.log10(dbp * dbp + (hbs - hut) ** 2)
    return np.where(d2 <= dbp, pl1, pl2)


def uma_nlos_pl(d3, d2, f, hbs, hut):
    fc = f / 1e9
    nl = 13.54 + 39.08 * np.log10(d3) + 20.0 * np.log10(fc) - 0.6 * (hut - 1.5)
    return np.maximum(nl, uma_los_pl(d3, d2, f, hbs, hut))


def rma_los_pl(d3, d2, f, hbs, hut, h=5.0):
    fc = f / 1e9
    dbp = 2.0 * math.pi * hbs * hut * f / C
    a1, a2 = min(0.03 * h ** 1.72, 10.0), min(0.044 * h ** 1.72, 14.77)

    def pl1(d):
        return 20.0 * np.log10(40.0 * math.pi * d * fc / 3.0) + a1 * np.log10(d) - a2 + 0.002 * math.log10(h) * d
    return np.where(d2 <= dbp, pl1(d3), pl1(dbp) + 40.0 * np.log10(d3 / dbp))


def rma_nlos_pl(d3, d2, f, hbs, hut, h=5.0, w=20.0):
    fc = f / 1e9
    nl = (161.04 - 7.1 * math.log10(w) + 7.5 * math.log10(h) - (24.37 - 3.7 * (h / hbs) ** 2) * math.log10(hbs)
          + (43.42 - 3.1 * math.log10(hbs)) * (np.log10(d3) - 3.0) + 20.0 * math.log10(fc)
          - (3.2 * (np.log10(11.75 * hut)) ** 2 - 4.97))
    return np.maximum(rma_los_pl(d3, d2, f, hbs, hut, h), nl)


# --------------------------------------------------------------------------------------
# antenna pattern and SDF appearance -> material (mirrors PropagationModels.cc)
# --------------------------------------------------------------------------------------
def antenna_gain_db(pat, tx, rx):
    if not pat or not pat.get("enabled"):
        return np.zeros(len(rx))
    dx, dy, dz = rx[:, 0] - tx[0], rx[:, 1] - tx[1], rx[:, 2] - tx[2]
    phi = np.degrees(np.arctan2(dy, dx)) - pat["boresight"]
    phi = np.fmod(phi + 180.0, 360.0)
    phi = np.where(phi < 0.0, phi + 360.0, phi) - 180.0
    hpbw = max(pat["hpbw"], 1e-3)
    a_h = -np.minimum(12.0 * (phi / hpbw) * (phi / hpbw), pat["max_atten"])
    if pat["vbw"] <= 0.0:
        return a_h
    d2 = np.sqrt(dx * dx + dy * dy)
    e = np.degrees(np.arctan2(-dz, d2))
    t = (e - pat["downtilt"]) / pat["vbw"]
    a_v = -np.minimum(12.0 * t * t, pat.get("sla_v", 30.0))
    return -np.minimum(-(a_h + a_v), pat["max_atten"])


def material_from_appearance(r, g, b, opacity, specular, freq_hz, mapping):
    """Returns (name, penetration_dB, reflection_coeff) exactly like MaterialFromAppearance()."""
    f = freq_hz / 1e9
    maxc, minc = max(r, g, b), min(r, g, b)

    def dflt(key, formula):
        v = mapping.get(key, -1.0)
        return v if v >= 0.0 else formula
    if g - max(r, b) > 0.08 and opacity < 0.999:
        name, base = "vegetation", mapping.get("vegetation", 10.0)
    elif b - max(r, g) > 0.08:
        name, base = "glass", dflt("glass", 2.0 + 0.2 * f)
    elif maxc - minc < 0.12:
        if specular >= 0.8:
            name, base = "metal", mapping.get("metal", 40.0)
        else:
            name, base = "concrete", dflt("concrete", 5.0 + 4.0 * f)
    elif r - g > 0.15 and r - b > 0.15:
        name, base = "brick", dflt("concrete", 5.0 + 4.0 * f)
    elif r >= g >= b:
        name, base = "wood", dflt("wood", 4.85 + 0.12 * f)
    else:
        name, base = "concrete", dflt("concrete", 5.0 + 4.0 * f)
    a = min(max(opacity, 0.0), 1.0)
    pen = base if a >= 0.999 else base * a
    return name, pen, min(max(specular, 0.05), 0.99)


def material_mapping_from_params(prm):
    def g(key, default):
        return float(prm[key]) if prm.get(key, "") != "" else default
    return {"concrete": g("material_loss_concrete_db", -1.0), "glass": g("material_loss_glass_db", -1.0),
            "wood": g("material_loss_wood_db", -1.0), "metal": g("material_loss_metal_db", 40.0),
            "vegetation": g("material_loss_vegetation_db", 10.0)}


def obstacle_materials(obs, prm):
    """Per-obstacle (pen_dB, gamma, name) as UpdateObstacles computes them."""
    wall = float(prm.get("wall_loss_db", 15.0) or 15.0)
    gam = float(prm.get("reflection_coeff", 0.7) or 0.7)
    freq = float(prm.get("frequency_hz", 3.5e9) or 3.5e9)
    mapping = material_mapping_from_params(prm)
    pen, gamma, names = [], [], []
    for o in obs:
        if o.look is None:
            pen.append(wall), gamma.append(gam), names.append("default")
            continue
        r, g_, b, a, spec, tr = o.look
        nm, p, gm = material_from_appearance(r, g_, b, a * (1.0 - tr), spec, freq, mapping)
        pen.append(p), gamma.append(gm), names.append(nm)
    return np.array(pen), np.array(gamma), names


# --------------------------------------------------------------------------------------
# ray tracing reflections (RayTracingModel::FindPaths, part 2)
# --------------------------------------------------------------------------------------
def reflections_linear(tx, rx, bmin, bmax, f, gamma, strict=False):
    """Sum over single-bounce paths of 10^(-PL/10). gamma: scalar or per-box array."""
    n = len(rx)
    total = np.zeros(n)
    if len(bmin) == 0:
        return total
    pos = 0.5 * (bmin + bmax)
    size = bmax - bmin
    gam = np.broadcast_to(np.asarray(gamma, float), (len(bmin),))
    refl_db = 10.0 * np.log10(1.0 / (gam * gam))                     # (M,)
    for axis, sign in ((0, 1), (0, -1), (1, 1), (1, -1)):
        pp = pos.copy()
        pp[:, axis] += sign * size[:, axis] / 2
        nrm = np.zeros(3)
        nrm[axis] = sign
        other = 1 - axis
        dsrc = (tx[None, :] - pp) @ nrm                                 # (M,)
        mirrored = tx[None, :] - (2.0 * dsrc)[:, None] * nrm[None, :]  # (M,3)
        dirv = rx[:, None, :] - mirrored[None, :, :]                    # (N,M,3)
        denom = dirv @ nrm                                              # (N,M)
        par = np.abs(denom) < 1e-8
        with np.errstate(divide="ignore", invalid="ignore"):
            t = ((pp - mirrored) @ nrm)[None, :] / denom
        refl = mirrored[None, :, :] + dirv * t[:, :, None]
        refl = np.where(par[:, :, None], pp[None, :, :], refl)
        m = 0.1
        valid = ((refl[:, :, other] >= bmin[None, :, other] - m) & (refl[:, :, other] <= bmax[None, :, other] + m) &
                 (refl[:, :, 2] >= bmin[None, :, 2] - m) & (refl[:, :, 2] <= bmax[None, :, 2] + m))
        if strict:
            s_rx = (rx[:, None, :] - pp[None, :, :]) @ nrm               # (N,M)
            valid &= (dsrc > 0.0)[None, :] & (s_rx > 0.0)
        d1 = np.linalg.norm(refl - tx[None, None, :], axis=2)
        d2 = np.linalg.norm(refl - rx[:, None, :], axis=2)
        valid &= (d1 >= 0.5) & (d2 >= 0.5)
        if strict and valid.any():
            ii, jj = np.nonzero(valid)
            rp = refl[ii, jj]
            blocked = segments_blocked(np.broadcast_to(tx, rp.shape), rp, bmin, bmax)
            keep = ~blocked
            blocked2 = segments_blocked(rp[keep], rx[ii[keep]], bmin, bmax)
            keep_idx = np.nonzero(keep)[0][~blocked2]
            vnew = np.zeros_like(valid)
            vnew[ii[keep_idx], jj[keep_idx]] = True
            valid = vnew
        pl = fspl_db(d1 + d2, f) + refl_db[None, :]
        valid &= pl < 200.0
        total += np.where(valid, 10.0 ** (-pl / 10.0), 0.0).sum(axis=1)
    return total


# --------------------------------------------------------------------------------------
# models
# --------------------------------------------------------------------------------------
def predict(model, tx, gnb, rx, rx_h, bmin, bmax, prm, branch="multi", chunk=None,
            strict=False, materials=False, pen=None, gamma=None):
    """Received power (dBm) from one gNB at points rx (N,3), as GnbReceivedPowerDbm()."""
    model = ALIASES.get(model, model)
    f = gnb["freq"]
    ptx, gtx = gnb["tx"], gnb["gain"]
    grx = float(prm.get("rx_gain_dbi", 0.0) or 0.0)
    lw = float(prm.get("wall_loss_db", 15.0) or 15.0)
    gam0 = float(prm.get("reflection_coeff", 0.7) or 0.7)
    max_refl = int(float(prm.get("max_reflections", 2) or 2))
    rma_h = float(prm.get("rma_avg_building_height", 5.0) or 5.0)
    rma_w = float(prm.get("rma_street_width", 20.0) or 20.0)
    use_mat = materials and pen is not None
    out = np.empty(len(rx))
    if chunk is None:   # keep (chunk x boxes x 3) arrays around ~40 MB
        chunk = int(max(8, min(512, 1.5e6 // max(1, len(bmin)))))
    for s in range(0, len(rx), chunk):
        r = rx[s:s + chunk]
        hut = rx_h[s:s + chunk]
        hbs = tx[2]
        inside = inside_any(r, bmin, bmax)
        walls, los, tr, L, pen_sum = walls_and_los(tx, r, bmin, bmax, pen if use_mat else None)
        penetration = pen_sum if use_mat else walls * lw
        dx, dy, dz = r[:, 0] - tx[0], r[:, 1] - tx[1], r[:, 2] - tx[2]
        d2 = np.maximum(np.hypot(dx, dy), 1.0)
        d3 = np.maximum(np.sqrt(dx * dx + dy * dy + dz * dz), 1.0)

        def three_gpp(los_fn, nlos_fn):
            pl = np.where(los, los_fn(d3, d2, f, hbs, hut), nlos_fn(d3, d2, f, hbs, hut))
            if branch == "main":
                pl = pl + np.where(los, 0.0, walls * lw)
            return ptx + gtx + grx - pl

        def ray_tracing():
            pl_dir = fspl_db(L, f) + np.where(tr < L - 0.1, penetration, 0.0)
            lin = 10.0 ** (-pl_dir / 10.0)
            if max_refl >= 1:
                lin = lin + reflections_linear(tx, r, bmin, bmax, f, gamma if use_mat else gam0, strict)
            pl = np.where(lin > 0, -10.0 * np.log10(np.maximum(lin, 1e-300)), 200.0)
            return ptx + gtx + grx - pl

        if model == "free_space":
            p = ptx + gtx + grx - (fspl_db(L, f) + penetration)
        elif model == "3gpp_umi":
            p = three_gpp(umi_los_pl, umi_nlos_pl)
        elif model == "3gpp_uma":
            p = three_gpp(uma_los_pl, uma_nlos_pl)
        elif model == "3gpp_rma":
            hb = max(hbs, 1.0)
            hu = np.maximum(hut, 0.1)
            h, w = max(rma_h, 0.1), max(rma_w, 0.1)
            pl = np.where(los, rma_los_pl(d3, d2, f, hb, hu, h), rma_nlos_pl(d3, d2, f, hb, hu, h, w))
            p = ptx + gtx + grx - pl
        elif model == "ray_tracing":
            p = ray_tracing()
        elif model == "hybrid":
            umi = np.clip(three_gpp(umi_los_pl, umi_nlos_pl), -150.0, ptx)
            rt = np.clip(ray_tracing(), -150.0, ptx)
            p = np.where(los, umi, np.maximum(umi, rt))
        else:
            raise SystemExit(f"unknown model {model}")
        p = np.clip(p, -150.0, ptx)
        p = np.where(inside, -150.0, p)
        pat = gnb.get("pattern")
        if pat and pat.get("enabled"):
            p = np.maximum(-150.0, p + antenna_gain_db(pat, tx, r))
        out[s:s + chunk] = p
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--world", required=True)
    ap.add_argument("--points", required=True, help="query_points.csv from prepare_measurements.py (x,y[,rx_h])")
    ap.add_argument("--models", default=",".join(MODELS))
    ap.add_argument("--branch", choices=["multi", "main"], default="multi",
                    help="'main' = pre-merge single-gNB code that added wall loss to 3GPP NLOS")
    ap.add_argument("--strict-reflections", choices=["on", "off"], help="override <rt_strict_reflections>")
    ap.add_argument("--sdf-materials", choices=["on", "off"], help="override <use_sdf_materials>")
    ap.add_argument("--rx-height", type=float, help="override receiver height (else rx_h column / plugin value)")
    ap.add_argument("--out", required=True)
    a = ap.parse_args(argv)

    prm = load_plugin_params(a.world)
    gnbs = [g for g in gnbs_from_plugin_params(prm) if g["enabled"]]
    if a.branch == "main":
        gnbs = gnbs[:1]
    strict = plugin_bool(prm, "rt_strict_reflections") if a.strict_reflections is None else a.strict_reflections == "on"
    materials = plugin_bool(prm, "use_sdf_materials") if a.sdf_materials is None else a.sdf_materials == "on"
    obs = load_obstacles(a.world)
    bmin, bmax = obstacles_to_arrays(obs)
    pen, gamma, names = obstacle_materials(obs, prm)
    with open(a.points, newline="", encoding="utf-8") as fh:
        pts = list(csv.DictReader(fh))
    seen, uniq = {}, []
    for p in pts:
        key = (p["x"], p["y"], p.get("rx_h", ""))
        if key not in seen:
            seen[key] = len(uniq)
            uniq.append(p)
    h_plugin = float(prm.get("rx_height", 1.5) or 1.5)
    rx_h = np.array([a.rx_height if a.rx_height is not None else
                     (float(p["rx_h"]) if p.get("rx_h") not in (None, "") else h_plugin) for p in uniq])
    rx = np.column_stack([[float(p["x"]) for p in uniq], [float(p["y"]) for p in uniq], rx_h])
    print(f"{len(obs)} obstacles, {len(gnbs)} gNB(s), {len(uniq)} unique points, branch={a.branch}, "
          f"strict_reflections={'on' if strict else 'off'}, sdf_materials={'on' if materials else 'off'}")
    if materials:
        from collections import Counter
        print("  materials:", dict(Counter(names)))
    rows = []
    for model in [m.strip() for m in a.models.split(",") if m.strip()]:
        sig = np.column_stack([predict(model, np.array(g["pos"], float), g, rx, rx_h, bmin, bmax, prm, a.branch,
                                       strict=strict, materials=materials, pen=pen, gamma=gamma)
                               for g in gnbs])
        # best server: first gNB with the strictly highest value (CalculateSignalAtPoint)
        best = sig.argmax(axis=1)
        for i, p in enumerate(uniq):
            for j, g in enumerate(gnbs):
                rows.append((p.get("point_id", i), p["x"], p["y"], f"{rx_h[i]:g}", model, g["name"],
                             f"{sig[i, j]:.3f}", int(best[i] == j)))
        print(f"  {model:12s} done (median best-server {np.median(sig.max(axis=1)):.1f} dBm)")
    with open(a.out, "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["point_id", "x", "y", "rx_h", "model", "gnb_name", "signal_dbm", "is_best"])
        w.writerows(rows)
    print(f"wrote {a.out}")


if __name__ == "__main__":
    main()
