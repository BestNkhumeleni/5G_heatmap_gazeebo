#!/usr/bin/env python3
"""
query_plugin.py - ask the RUNNING HeatmapPlugin (Ignition Gazebo 6 / Fortress) for the received
power at every query point, for one or more propagation models, through Ignition Transport.

It uses the same topics as heatmap_control.sh:
   /gnb/heatmap/set_model       (ignition.msgs.StringMsg)  model switch
   /gnb/heatmap/config          (ignition.msgs.StringMsg)  "rx_height=..." when points have rx_h
   /gnb/heatmap/query_position  (ignition.msgs.Vector3d)   one query per point
   /gnb/heatmap/query_result    (ignition.msgs.StringMsg)  answer (listened to continuously)
   /gnb/heatmap/status          (ignition.msgs.StringMsg)  sanity check (obstacle count)
Works with both repository branches: 'main' answers "Signal Strength: X dBm"; the multi-gNB
branch answers "Best Signal" plus one "[id] name: X dBm" line per gNB.

Before running: start the world (with the plugin on IGN_GAZEBO_SYSTEM_PLUGIN_PATH) and press Play -
the plugin only rescans obstacles while the simulation is running.

  python3 query_plugin.py --world-dir worlds/vienna_dense_core --models 3gpp_uma,3gpp_umi,free_space,ray_tracing,hybrid
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import queue
import re
import shutil
import subprocess
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import load_meta, load_obstacles  # noqa: E402

T_MODEL = "/gnb/heatmap/set_model"
T_CONFIG = "/gnb/heatmap/config"
T_QUERY = "/gnb/heatmap/query_position"
T_RESULT = "/gnb/heatmap/query_result"
T_STATUS = "/gnb/heatmap/status"
T_QFILE = "/gnb/heatmap/query_file"
T_QFILE_DONE = "/gnb/heatmap/query_file_done"

RE_POS = re.compile(r"Position:\s*\(\s*([-+\d.eE]+)\s*,\s*([-+\d.eE]+)")
RE_SINGLE = re.compile(r"Signal Strength:\s*([-+\d.eE]+)\s*dBm")
RE_BEST = re.compile(r"Best Signal:\s*([-+\d.eE]+)\s*dBm")
RE_BEST_ID = re.compile(r"Best Server:\s*gNB\s*\[\s*(-?\d+)\s*\]")
RE_PER = re.compile(r"\[\s*(\d+)\s*\]\s*(.+?):\s*([-+\d.eE]+)\s*dBm\s*\(d=")


def unescape_proto(s: str) -> str:
    out, i = [], 0
    while i < len(s):
        ch = s[i]
        if ch == "\\" and i + 1 < len(s):
            nx = s[i + 1]
            if nx in "01234567" and i + 3 < len(s) + 1 and re.match(r"[0-7]{3}", s[i + 1:i + 4] or ""):
                out.append(chr(int(s[i + 1:i + 4], 8)))
                i += 4
                continue
            out.append({"n": "\n", "t": "\t", "r": "\r", '"': '"', "'": "'", "\\": "\\"}.get(nx, nx))
            i += 2
            continue
        out.append(ch)
        i += 1
    return "".join(out)


def parse_result(text: str):
    """Parse one query_result string. Returns dict(x, y, signals={name: dBm}, best_name) or None."""
    m = RE_POS.search(text)
    if not m:
        return None
    res = {"x": float(m.group(1)), "y": float(m.group(2)), "signals": {}, "best_name": None}
    per = RE_PER.findall(text)
    if per:
        names = {int(i): n.strip() for i, n, _ in per}
        for i, n, v in per:
            res["signals"][n.strip()] = float(v)
        b = RE_BEST_ID.search(text)
        if b and int(b.group(1)) in names:
            res["best_name"] = names[int(b.group(1))]
        elif res["signals"]:
            res["best_name"] = max(res["signals"], key=res["signals"].get)
        return res
    s = RE_SINGLE.search(text) or RE_BEST.search(text)
    if s:
        res["signals"]["gNB_0"] = float(s.group(1))
        res["best_name"] = "gNB_0"
        return res
    return None


def iter_messages(stream):
    """Yield decoded StringMsg payloads from `ign topic -e` output (one 'data: "..."' per message)."""
    buf = None
    for line in stream:
        line = line.rstrip("\n")
        if buf is None:
            k = line.find('data: "')
            if k < 0:
                continue
            buf = line[k + 7:]
        else:
            buf += "\n" + line
        # message ends at an unescaped closing quote
        stripped = buf.rstrip()
        if stripped.endswith('"') and not stripped.endswith('\\"'):
            yield unescape_proto(stripped[:-1])
            buf = None
        elif stripped.endswith('\\\\"'):
            yield unescape_proto(stripped[:-1])
            buf = None


class Listener:
    def __init__(self, ign):
        self.q = queue.Queue()
        self.proc = subprocess.Popen([ign, "topic", "-e", "-t", T_RESULT], stdout=subprocess.PIPE,
                                     stderr=subprocess.DEVNULL, text=True, bufsize=1)
        self.pending = {}
        self.lock = threading.Lock()
        self.t = threading.Thread(target=self._run, daemon=True)
        self.t.start()

    def _run(self):
        for msg in iter_messages(self.proc.stdout):
            r = parse_result(msg)
            if r is None:
                continue
            key = (round(r["x"], 2), round(r["y"], 2))
            with self.lock:
                ev = self.pending.get(key)
                if ev is not None:
                    ev[1] = r
                    ev[0].set()

    def expect(self, x, y):
        key = (round(x, 2), round(y, 2))
        ev = [threading.Event(), None]
        with self.lock:
            self.pending[key] = ev
        return key, ev

    def done(self, key):
        with self.lock:
            self.pending.pop(key, None)

    def close(self):
        try:
            self.proc.terminate()
        except OSError:
            pass


def publish(ign, topic, msgtype, payload):
    subprocess.run([ign, "topic", "-t", topic, "-m", msgtype, "-p", payload],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)


def read_status(ign, timeout=8.0):
    try:
        p = subprocess.run([ign, "topic", "-e", "-t", T_STATUS, "-n", "1"], capture_output=True, text=True,
                           timeout=timeout)
    except subprocess.TimeoutExpired:
        return None
    msgs = list(iter_messages(p.stdout.splitlines(keepends=True)))
    return msgs[0] if msgs else None


def batch_available(ign):
    try:
        p = subprocess.run([ign, "topic", "-l"], capture_output=True, text=True, timeout=15)
    except (subprocess.TimeoutExpired, OSError):
        return False
    return T_QFILE_DONE in p.stdout


def run_batch(ign, points, models, out_csv, timeout_s):
    """One request on /gnb/heatmap/query_file; the plugin evaluates every point and model in C++
    and writes the CSV itself (orders of magnitude faster than one topic round-trip per point)."""
    import tempfile
    tmp = tempfile.mkdtemp(prefix="heatmap_batch_")
    pin, pout = os.path.join(tmp, "points.csv"), os.path.join(tmp, "result.csv")
    with open(pin, "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["point_id", "x", "y", "rx_h"])
        for p in points:
            w.writerow([p.get("point_id", ""), p["x"], p["y"], p["rx_h"]])
    lis = subprocess.Popen([ign, "topic", "-e", "-t", T_QFILE_DONE], stdout=subprocess.PIPE,
                           stderr=subprocess.DEVNULL, text=True, bufsize=1)
    got = queue.Queue()

    def reader():
        for msg in iter_messages(lis.stdout):
            got.put(msg)
    threading.Thread(target=reader, daemon=True).start()
    time.sleep(1.0)
    publish(ign, T_QFILE, "ignition.msgs.StringMsg", f'data: "in={pin};out={pout};models={",".join(models)}"')
    t_end = time.time() + timeout_s
    status = None
    try:
        while time.time() < t_end:
            try:
                msg = got.get(timeout=1.0)
            except queue.Empty:
                continue
            if f"out={pout}" in msg:
                status = msg
                break
    finally:
        lis.terminate()
    if status is None:
        raise SystemExit(f"No answer on {T_QFILE_DONE} within {timeout_s:.0f} s")
    if not status.startswith("status=ok"):
        raise SystemExit(f"Batch query failed: {status}")
    with open(pout, newline="", encoding="utf-8") as fh, open(out_csv, "w", newline="", encoding="utf-8") as fo:
        fo.write(fh.read())
    print(f"batch: {status}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--world-dir", required=True)
    ap.add_argument("--points", help="default <world-dir>/query_points.csv")
    ap.add_argument("--models", default="3gpp_uma,3gpp_umi,free_space,ray_tracing,hybrid,3gpp_rma")
    ap.add_argument("--out", help="default <world-dir>/pred_plugin.csv")
    ap.add_argument("--ign", default="ign", help="'ign' for Fortress, 'gz' for newer Gazebo")
    ap.add_argument("--timeout", type=float, default=4.0, help="seconds to wait for each answer")
    ap.add_argument("--jobs", type=int, default=4, help="parallel publishers")
    ap.add_argument("--settle", type=float, default=1.5, help="seconds to wait after model/config changes")
    ap.add_argument("--limit", type=int, default=0, help="only the first N points (quick test)")
    ap.add_argument("--batch-timeout", type=float, default=0.0,
                    help="seconds to wait for a batch answer (default: max(120, 0.05 s per point and model))")
    ap.add_argument("--mode", choices=["auto", "batch", "topic"], default="auto",
                    help="batch = one /gnb/heatmap/query_file request (plugin with batch support); "
                         "topic = one query_position message per point; auto = batch when available")
    a = ap.parse_args(argv)

    if shutil.which(a.ign) is None:
        raise SystemExit(f"'{a.ign}' not found. Source your Gazebo/ROS setup first.")
    meta = load_meta(os.path.join(a.world_dir, "site_meta.json"))
    pts_path = a.points or os.path.join(a.world_dir, "query_points.csv")
    with open(pts_path, newline="", encoding="utf-8") as fh:
        pts = list(csv.DictReader(fh))
    uniq, seen = [], set()
    for p in pts:
        key = (p["x"], p["y"], p.get("rx_h", ""))
        if key not in seen:
            seen.add(key)
            uniq.append(p)
    if a.limit:
        uniq = uniq[:a.limit]
    default_h = float(meta.get("rx_height_m", 1.5))
    groups = {}
    for p in uniq:
        h = float(p["rx_h"]) if p.get("rx_h") not in (None, "") else default_h
        groups.setdefault(h, []).append(p)

    out = a.out or os.path.join(a.world_dir, "pred_plugin.csv")
    models_list = [m.strip() for m in a.models.split(",") if m.strip()]
    mode = a.mode
    if mode == "auto":
        mode = "batch" if batch_available(a.ign) else "topic"
        print(f"query mode: {mode}")
    if mode == "batch":
        for p in uniq:
            p["rx_h"] = p.get("rx_h") or default_h
        n = len(uniq) * len(models_list)
        run_batch(a.ign, uniq, models_list, out, timeout_s=a.batch_timeout or max(120.0, 0.05 * n))
        print(f"wrote {out}")
        return

    status = read_status(a.ign)
    if status is None:
        print("WARNING: no message on /gnb/heatmap/status - is Gazebo running with the plugin and NOT paused?")
    else:
        print("plugin status:", status)
        m = re.search(r"obstacles=(\d+)", status)
        n_world = len(load_obstacles(os.path.join(a.world_dir, meta["world_file"])))
        if m and int(m.group(1)) != n_world:
            print(f"WARNING: plugin reports {m.group(1)} obstacles, the world file has {n_world}. "
                  "Press Play and wait a few seconds, or check that the right world is loaded.")

    lis = Listener(a.ign)
    time.sleep(1.0)
    rows, missing = [], 0
    t0 = time.time()
    try:
        expect = {"free_space": "Free Space", "3gpp_umi": "UMi", "3gpp_uma": "UMa", "ray_tracing": "Ray Tracing",
                  "hybrid": "Hybrid", "3gpp_rma": "RMa"}
        for model in models_list:
            publish(a.ign, T_MODEL, "ignition.msgs.StringMsg", f'data: "{model}"')
            time.sleep(a.settle)
            st = read_status(a.ign)
            want = expect.get(model)
            if st is not None and want and want not in st:
                print(f"WARNING: plugin did not switch to '{model}' (status: {st.split(';')[0]}). "
                      "Older plugin build? Skipping this model.")
                continue
            for h, plist in sorted(groups.items()):
                publish(a.ign, T_CONFIG, "ignition.msgs.StringMsg", f'data: "rx_height={h}"')
                time.sleep(a.settle)

                def one(p, h=h):
                    x, y = float(p["x"]), float(p["y"])
                    for _attempt in range(2):
                        key, ev = lis.expect(x, y)
                        publish(a.ign, T_QUERY, "ignition.msgs.Vector3d", f"x: {x}, y: {y}, z: {h}")
                        ok = ev[0].wait(a.timeout)
                        lis.done(key)
                        if ok:
                            return p, ev[1]
                    return p, None

                with ThreadPoolExecutor(max_workers=max(1, a.jobs)) as ex:
                    for k, (p, r) in enumerate(ex.map(one, plist)):
                        if r is None:
                            missing += 1
                            rows.append((p.get("point_id", ""), p["x"], p["y"], h, model, "", "nan", 0))
                            continue
                        for name, v in r["signals"].items():
                            rows.append((p.get("point_id", ""), p["x"], p["y"], h, model, name, f"{v:.3f}",
                                         int(name == r["best_name"])))
                        if (k + 1) % 100 == 0:
                            print(f"  {model} h={h:g}: {k + 1}/{len(plist)}  ({time.time() - t0:.0f} s)")
            print(f"{model}: done")
    finally:
        lis.close()
    publish(a.ign, T_CONFIG, "ignition.msgs.StringMsg", f'data: "rx_height={default_h}"')
    with open(out, "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["point_id", "x", "y", "rx_h", "model", "gnb_name", "signal_dbm", "is_best"])
        w.writerows(rows)
    print(f"wrote {out}  ({missing} unanswered queries)")
    if missing:
        print("  unanswered queries are written as NaN; re-run with a larger --timeout or fewer --jobs")


if __name__ == "__main__":
    main()
