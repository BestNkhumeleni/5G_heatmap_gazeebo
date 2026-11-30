#!/usr/bin/env bash
# Launch one world headless with HeatmapPlugin, wait until the plugin has scanned every obstacle,
# answer all query points for all models with one batch request, then stop Gazebo.
#
#   validation/vienna/run_plugin.sh <world_dir> <points.csv> <out.csv> [models]
# Environment: PLUGIN_DIR (default <repo>/build), IGN (default ign)
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VAL="$(cd "$HERE/.." && pwd)"
REPO="$(cd "$VAL/.." && pwd)"
IGN="${IGN:-ign}"
WORLD_DIR="$(cd "$1" && pwd)"
POINTS="$2"
OUT="$3"
MODELS="${4:-free_space,3gpp_umi,3gpp_uma,3gpp_rma,ray_tracing,hybrid}"
PLUGIN_DIR="${PLUGIN_DIR:-$REPO/build}"

WORLD_FILE="$WORLD_DIR/$(python3 -c "import json,sys;print(json.load(open(sys.argv[1]))['world_file'])" "$WORLD_DIR/site_meta.json")"
EXPECTED=$(python3 -c "import sys;sys.path.insert(0,sys.argv[1]);import common;print(len(common.load_obstacles(sys.argv[2])))" "$VAL" "$WORLD_FILE")

# a private transport partition per world, so a stale server can never answer this batch
export IGN_PARTITION="vienna_$(basename "$(dirname "$WORLD_DIR")")_$(basename "$WORLD_DIR")_$$"
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH="$PLUGIN_DIR:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}"
echo "[$(date +%T)] $WORLD_FILE: $EXPECTED obstacles, partition $IGN_PARTITION"
"$IGN" gazebo -s -r "$WORLD_FILE" > "$WORLD_DIR/gazebo.log" 2>&1 &
GZ_PID=$!
cleanup() {
    # SIGTERM, then SIGKILL if the server has not exited after 10 s (it can hang on shutdown)
    kill "$GZ_PID" 2>/dev/null || true
    for _ in $(seq 1 20); do kill -0 "$GZ_PID" 2>/dev/null || break; sleep 0.5; done
    kill -9 "$GZ_PID" 2>/dev/null || true
    wait "$GZ_PID" 2>/dev/null || true
}
trap cleanup EXIT

seen=""
for _ in $(seq 1 120); do
    st=$(timeout 5 "$IGN" topic -e -t /gnb/heatmap/status -n 1 2>/dev/null || true)
    seen=$(echo "$st" | grep -o 'obstacles=[0-9]*' | cut -d= -f2 || true)
    [ "$seen" = "$EXPECTED" ] && break
    if ! kill -0 "$GZ_PID" 2>/dev/null; then
        echo "Gazebo exited early:"; tail -n 40 "$WORLD_DIR/gazebo.log"; exit 1
    fi
    sleep 2
done
if [ "$seen" != "$EXPECTED" ]; then
    echo "Plugin reports obstacles='${seen:-none}', world has $EXPECTED"; tail -n 40 "$WORLD_DIR/gazebo.log"; exit 1
fi
echo "[$(date +%T)] plugin ready ($seen obstacles): $(echo "$st" | tr -d '\n' | cut -c1-300)"
python3 "$VAL/query_plugin.py" --ign "$IGN" --world-dir "$WORLD_DIR" --points "$POINTS" --models "$MODELS" --out "$OUT" \
    --mode batch --batch-timeout 5400
echo "[$(date +%T)] $(($(wc -l < "$OUT") - 1)) rows -> $OUT"
