#!/usr/bin/env bash
# One-command real-world validation for a world built with validation/make_world.py
# (after validation/prepare_measurements.py has written <world_dir>/query_points.csv):
#
#   1. launch the world headless with the plugin (skip with --no-launch if Gazebo already runs)
#   2. wait until the plugin reports the same obstacle count as the world file
#   3. query every measurement point for every model (batch query; per-point fallback)
#   4. compute the same predictions offline and check plugin == offline
#   5. write <world_dir>/report/ (metrics.csv, report.md, plots)
#
# Usage:
#   validation/run_validation.sh <world_dir> [--no-launch] [--models a,b,...] [compare.py options]
#   ./heatmap_control.sh validate <world_dir> ...
# Environment: PLUGIN_DIR (default <repo>/build), IGN (default ign)
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/.." && pwd)"
IGN="${IGN:-ign}"
MODELS="3gpp_uma,3gpp_umi,free_space,ray_tracing,hybrid,3gpp_rma"
LAUNCH=1
WORLD_DIR=""
EXTRA=()

while [ $# -gt 0 ]; do
    case "$1" in
        --no-launch) LAUNCH=0 ;;
        --models) MODELS="$2"; shift ;;
        -h|--help) sed -n '2,15p' "$0"; exit 0 ;;
        *) if [ -z "$WORLD_DIR" ]; then WORLD_DIR="$1"; else EXTRA+=("$1"); fi ;;
    esac
    shift
done

[ -n "$WORLD_DIR" ] || { echo "usage: $0 <world_dir> [--no-launch] [--models a,b]"; exit 1; }
WORLD_DIR="$(cd "$WORLD_DIR" && pwd)"
[ -f "$WORLD_DIR/site_meta.json" ] || { echo "No site_meta.json in $WORLD_DIR (run make_world.py)"; exit 1; }
[ -f "$WORLD_DIR/query_points.csv" ] || { echo "No query_points.csv in $WORLD_DIR (run prepare_measurements.py)"; exit 1; }
WORLD_FILE="$WORLD_DIR/$(python3 -c "import json,sys;print(json.load(open(sys.argv[1]))['world_file'])" "$WORLD_DIR/site_meta.json")"
EXPECTED=$(python3 -c "import sys;sys.path.insert(0,sys.argv[1]);import common;print(len(common.load_obstacles(sys.argv[2])))" "$HERE" "$WORLD_FILE")

if [ "$LAUNCH" -eq 1 ]; then
    PLUGIN_DIR="${PLUGIN_DIR:-$REPO/build}"
    [ -f "$PLUGIN_DIR/libHeatmapPlugin.so" ] || { echo "libHeatmapPlugin.so not found in $PLUGIN_DIR (build the plugin or set PLUGIN_DIR)"; exit 1; }
    export IGN_GAZEBO_SYSTEM_PLUGIN_PATH="$PLUGIN_DIR:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}"
    echo "Launching $WORLD_FILE headless (log: $WORLD_DIR/gazebo.log)"
    "$IGN" gazebo -s -r "$WORLD_FILE" > "$WORLD_DIR/gazebo.log" 2>&1 &
    GZ_PID=$!
    trap 'kill $GZ_PID 2>/dev/null || true; wait $GZ_PID 2>/dev/null || true' EXIT
fi

echo "Waiting for the plugin to report $EXPECTED obstacles ..."
seen=""
for _ in $(seq 1 90); do
    st=$(timeout 4 "$IGN" topic -e -t /gnb/heatmap/status -n 1 2>/dev/null || true)
    seen=$(echo "$st" | grep -o 'obstacles=[0-9]*' | cut -d= -f2 || true)
    [ "$seen" = "$EXPECTED" ] && break
    sleep 2
done
if [ "$seen" != "$EXPECTED" ]; then
    echo "Plugin reports obstacles='${seen:-none}', world has $EXPECTED. Is the simulation running (not paused)?"
    exit 1
fi
echo "Plugin ready ($seen obstacles)."

python3 "$HERE/query_plugin.py" --world-dir "$WORLD_DIR" --models "$MODELS" --ign "$IGN"
python3 "$HERE/offline_models.py" --world "$WORLD_FILE" --points "$WORLD_DIR/query_points.csv" \
    --models "$MODELS" --out "$WORLD_DIR/pred_offline.csv"

python3 - "$WORLD_DIR/pred_plugin.csv" "$WORLD_DIR/pred_offline.csv" <<'EOF'
import csv, sys
a = {(r["model"], r["x"], r["y"], r["gnb_name"]): r["signal_dbm"] for r in csv.DictReader(open(sys.argv[1]))}
b = {(r["model"], r["x"], r["y"], r["gnb_name"]): r["signal_dbm"] for r in csv.DictReader(open(sys.argv[2]))}
worst = {}
for k, v in a.items():
    if k in b and v not in ("", "nan"):
        worst[k[0]] = max(worst.get(k[0], 0.0), abs(float(v) - float(b[k])))
for m, d in sorted(worst.items()):
    flag = "ok" if d <= 0.01 else "MISMATCH - check plugin build / world / branch"
    print(f"  plugin vs offline  {m:<12s} max |diff| {d:.3f} dB  {flag}")
EOF

python3 "$HERE/compare.py" --world-dir "$WORLD_DIR" \
    --pred "$WORLD_DIR/pred_plugin.csv" "$WORLD_DIR/pred_offline.csv" --label plugin offline "${EXTRA[@]}"
echo "Report: $WORLD_DIR/report/report.md"
