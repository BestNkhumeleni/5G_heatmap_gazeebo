#!/usr/bin/env bash
# Self-test on a synthetic city (no internet, no Gazebo needed).
# Truth = the plugin's own UMa model + 3 dB offset + 4 dB shadowing + Rayleigh fading,
# so compare.py should report for 3gpp_uma: bias ~ -4 dB (3 dB offset + ~1 dB best-sector pick) and std ~ 4 dB.
set -euo pipefail
cd "$(dirname "$0")"
python3 make_synthetic_osm.py
python3 ../make_world.py --name synth_city --center 48.2085,16.3731 --half-size 300 \
    --osm-file synthetic_osm.json --vegetation --out out/synth_city \
    --gnb 48.2087,16.3729,36,siteA --gnb 48.2071,16.3760,28,siteB
python3 make_synthetic_meas.py
python3 ../prepare_measurements.py --world-dir out/synth_city --csv synthetic_scanner_nr.csv \
    --preset vienna_scanner_nr --bin 10 --overlay-world
python3 ../offline_models.py --world out/synth_city/synth_city.sdf \
    --points out/synth_city/query_points.csv --out out/synth_city/pred_offline.csv
python3 ../compare.py --world-dir out/synth_city --pred out/synth_city/pred_offline.csv --label offline
echo
echo "Next (optional, checks YOUR plugin build): load out/synth_city/synth_city.sdf in Gazebo, press Play, then"
echo "  python3 ../query_plugin.py --world-dir out/synth_city --limit 50"
echo "  python3 ../compare.py --world-dir out/synth_city --pred out/synth_city/pred_plugin.csv out/synth_city/pred_offline.csv --label plugin offline"
echo "Plugin and offline rows for the same model should agree to ~0.01 dB."
