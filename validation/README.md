# Real-world validation of the HeatmapPlugin

This folder validates the plugin's propagation models against **real 5G measurements**. It:

1. builds a Gazebo world of the real area (OpenStreetMap buildings, optional height rasters);
2. puts the real gNB sites and sectors into the plugin block;
3. maps the measured RSRP into the world frame;
4. queries the plugin at every measurement point;
5. reports bias / MAE / RMSE / σ / r, LOS vs NLOS, and error versus distance.

```bash
./validation/selftest/run_selftest.sh                 # 1 min, no internet / Gazebo needed
./heatmap_control.sh validate <world_dir>             # full run for a prepared world
```

| file | what it does |
|---|---|
| `make_world.py` | OSM / GeoJSON (+ optional GeoTIFF heights) → plugin-compatible `.sdf` + `site_meta.json` (default output `validation/worlds/<name>/`) |
| `rank_sites.py` | ranks gNB sites by how many measurements surround them |
| `prepare_measurements.py` | measurement CSV → `query_points.csv` (site assignment, 10 m local means, filters) |
| `query_plugin.py` | asks the **running** plugin (batch query, or one `query_position` per point as a fallback) |
| `offline_models.py` | numpy port of all 6 plugin models incl. the opt-in options; `tests/crosscheck.py` proves it matches the C++ |
| `compare.py` | metrics, `report.md`, scatter / CDF / error-vs-distance / error-map plots |
| `run_validation.sh` | launch headless → wait for obstacles → query → offline check → report |
| `sites/*.json` | presets: 3 Vienna urban areas, 2 rural (ARA Iowa, AERPAW), Cape Town template |

Requirements: Python ≥ 3.8 with `numpy` (and `matplotlib` for plots). Optional: `rasterio` and
`pyproj` for GeoTIFF height rasters; `pandas` and `pyarrow` for parquet; internet access for the
Overpass API.

---

## 1. Data to validate against

Operators don't publish raw signal data. Their coverage maps are predictions from their own
planning tools, so they suit a coverage-footprint comparison, not RMSE in dB. Validation needs
**measured RSRP + known gNB position and height**:

| use | dataset | why | access |
|---|---|---|---|
| **Urban (3 areas)** | *Vienna 4G/5G Drive-Test Dataset* (TU Wien, 2026) | n78 3.5 GHz scanner with omni roof antennas. Estimated site positions, heights and azimuths (subset). 1 m city building + ground model | Zenodo `10.5281/zenodo.18322065`, CC BY 4.0 |
| **Rural** | *ARA COTS 5G NR RSRP dataset* (Iowa State) | Flat farmland; Ericsson n77 3.45–3.55 GHz; 4 sites × 3 sectors; 52 243 geo-referenced RSRP samples | IEEE DataPort `10.21227/7np5-4e05` (login) |
| Rural, open | *AERPAW Lake Wheeler* (NC State) | Ericsson NR n77 3.4 GHz, mast at 35.727480, −78.695920, 12 m. Mostly UAV flights | Dryad `10.5061/dryad.wh70rxx06` |
| South Africa | none open | – | walk test around one n78 mast (OMNT / G-NetTrack), `sites/cape_town_template.json` |

---

## 2. Workflow (Vienna example, from the repository root)

```bash
python3 validation/rank_sites.py --cells <estimated_cells.csv> --meas <scanner_nr.csv> --band n78
python3 validation/make_world.py --site validation/sites/vienna_midrise.json --cells-csv <estimated_cells.csv> \
        --sectors                                   # one plugin gNB per sector, TR 38.901 pattern
python3 validation/prepare_measurements.py --world-dir validation/worlds/vienna_midrise \
        --csv <scanner_nr.csv> --preset vienna_scanner_nr --bin 10 --overlay-world
#   open vienna_midrise_with_points.sdf once: the points must lie on streets
cmake -S . -B build && cmake --build build          # plugin with batch query support
./heatmap_control.sh validate validation/worlds/vienna_midrise
```

`validate` launches `ign gazebo -s -r` with `build/libHeatmapPlugin.so` and waits until the plugin
reports the world's obstacle count. It then sends **one** batch query (`/gnb/heatmap/query_file`) for
all points and models. It recomputes everything offline, prints `plugin vs offline max |diff|`
(must be ≈ 0), and writes `report/`. If Gazebo is already running, pass `--no-launch`.

Rural (ARA): get the four site coordinates from the dataset archive, then
`make_world.py --site validation/sites/ara_rural_iowa.json --gnb=LAT,LON,HEIGHT,research_park ...`.
Include `3gpp_rma` in the models, since RMa is the TR 38.901 rural model. Southern-hemisphere
coordinates work as `--center -33.96,18.48` or `--center=-33.96,18.48`.

---

## 3. How the worlds are built (plugin compatibility)

* **Only `<box>`/`<cylinder>` collisions count, and rotation is ignored** (AABB = position ± size/2).
  Footprints are decomposed into ≤ 4 axis-aligned boxes. `--align auto` yaws the frame to the
  street grid, which reproduced the synthetic test grid exactly.
* Obstacles live in `osm_buildings` / `vegetation`. Models named `ground*`/`gnb*`/`sun*` are
  skipped by the plugin, so the ground plane and the visual-only `gnb_site_*` markers are never
  obstacles. One model per class keeps the obstacle rescan O(N).
* gNBs: the primary site is the legacy `<gnb_pose>` (gNB_0); the rest are `<gnb_count>` +
  `<gnb_N_*>`. With `--sectors`, every sector becomes a gNB with `gnb_N_boresight_deg` (world yaw).
* `site_meta.json` stores the frame (lat/lon ↔ x/y), the sites and their plugin gNB names, and
  provenance (OSM snapshot time).
* Materials follow the thesis convention (grey = concrete, blue tint = glass, high specular =
  reflective, semi-transparent = vegetation). They only affect the models when
  `<use_sdf_materials>true` is set.

---

## 4. Comparing like with like

* **RSRP is per resource element.** The presets set `tx_dbm` = 18 dBm (≈ 200 W / 3 276 subcarriers)
  and `tx_gain_dbi` = 21 dBi, so the output reads like SS-RSRP. These are assumptions, so
  `compare.py` also reports the **offset-calibrated** error (std after removing the bias). Report
  both.
* **3-sector sites.** Build with `--sectors`. Alternatively, keep omni gNBs and pass
  `compare.py --sector-pattern`.
* **Local means.** The input is averaged in mW over 10 m bins. Bins inside building boxes (the plugin
  returns −150 dBm there) and within 20 m of the mast are dropped.
* **Terrain.** The plugin assumes flat ground. `--ground-raster` reports relief; aim for < 15 m.
* **UAV data.** Use `--alt-col`; the batch query takes a per-point `rx_h`.

---

## 5. Opt-in model fixes (defaults reproduce the thesis)

| SDF element | config key (`heatmap_control.sh`) | effect |
|---|---|---|
| `<rt_strict_reflections>true` | `strict_reflections on` | A reflection only counts if tx and rx are in front of the face and both legs are unobstructed. The original code also counted back faces and blocked legs: about +21 dB in the synthetic city, where hybrid improved from +20.8 dB bias (r 0.58) to −3.4 dB (r 0.88) |
| `<use_sdf_materials>true` | `sdf_materials on` | Per-obstacle penetration loss and Γ from `<material>` (thesis 3.4.1): concrete 5 + 4f, glass 2 + 0.2f, wood 4.85 + 0.12f dB (TR 38.901 Table 7.4.3-1). Metal 40 dB, vegetation 10 dB. Γ = specular, loss × opacity |
| `<gnb_[N_]boresight_deg>` (+ `hpbw_deg`, `max_atten_db`, `downtilt_deg`, `vbw_deg`) | `sector <id> <deg>` / `omni <id>` | TR 38.901 sector pattern per gNB; omni when unset |
| `propagation_model 3gpp_rma` (`rma_avg_building_height`, `rma_street_width`) | `model 3gpp_rma` | TR 38.901 Rural Macro |

With strict reflections on, pure ray tracing still lacks rooftop diffraction. Deep-NLOS points then
pay 15 dB for every box crossed, so expect it to be pessimistic in dense areas.

---

## 6. Licences / citation

OSM data: ODbL 1.0, "© OpenStreetMap contributors". Vienna dataset and city model: CC BY 4.0. Cite
Wiedner et al., arXiv:2603.02638, and Stadtvermessung Wien. ARA: CC BY 4.0 (DataPort DOI).
AERPAW: Dryad records. `site_meta.json` records the OSM snapshot time of each world.

---

## 7. Full Vienna validation (`validation/vienna/`, GitHub Actions)

The thesis results come from `validation/vienna/` and the workflow
`.github/workflows/vienna-validation.yml`. A push to the `vienna-validation` branch runs it, or start
it with *Run workflow*. Three stages:

| job | what it does |
|---|---|
| `prepare` | Downloads Zenodo record 21372657 (cached) and unpacks the BKM/GLM rasters. `vienna_pipeline.py select` maps each estimated n78 gNB onto the network gNB id the scanner decoded, takes all its sectors and keeps sites with ≥ 150 bins at 50–600 m and < 40 m terrain relief. `worlds` builds four worlds per site: OSM footprints, BKM heights, OSM downloads cached. `points` builds 10 m bins of the best-SSB-beam SS-RSRP |
| `plugin` (one job per site) | Builds the plugin on Fortress and runs every world headless (`run_plugin.sh`): thesis configuration, strict reflections, sector pattern, both. One batch query covers all bins and models. `xcheck` recomputes 40 random bins with the Python port |
| `report` | `analyze.py`: leave-one-site-out offset, pooled / LOS-NLOS / per-site / per-cell metrics, LaTeX tables, PDF figures. `thesis/make_tex.py` writes the thesis section from them. Pushes everything to the branch `vienna-validation-results` |

Locally (with the unpacked dataset in `data/vienna`, rasters in `data/city`, a built plugin):

```bash
python3 validation/vienna/vienna_pipeline.py select --data data/vienna --city data/city --out out/vienna
python3 validation/vienna/vienna_pipeline.py worlds --out out/vienna --osm-cache data/osm_cache
python3 validation/vienna/vienna_pipeline.py points --data data/vienna --out out/vienna
for v in base strict sector ext; do
  validation/vienna/run_plugin.sh out/vienna/sites/S1/$v out/vienna/sites/S1/points.csv out/vienna/sites/S1/pred_$v.csv
done                                                   # repeat for every site
python3 validation/vienna/analyze.py --out out/vienna
```

The scanner table has no path loss, so the measured coupling loss uses the SS/PBCH block power of
the operator's n78 cells. That is 18 dBm, the median of `rsrp + pathloss` in the handset table. The
unknown antenna gains are one constant per model. It is fitted leave-one-site-out, and the mean is
reported as the implied gain `C-hat`. The plugin runs with 60 dBm and 0 dBi, so no prediction hits
the −150 dBm floor by accident. Bins where a model still returns the floor are counted as not valid.
