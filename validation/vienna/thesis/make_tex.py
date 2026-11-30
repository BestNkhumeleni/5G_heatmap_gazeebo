#!/usr/bin/env python3
"""Write the thesis section (LaTeX) for the Vienna drive-test validation from the CI results.

  python3 validation/vienna/thesis/make_tex.py out/vienna out/vienna/thesis_section

Every number in the prose is read from the result files, so text, tables and figures agree.
The interpretive sentences (which model is better, why) were written for the results of workflow
run 46527100142; re-read them if the data, the site selection or the plugin change.
"""
import json
import math
import os
import shutil
import sys

import numpy as np
import pandas as pd

R, OUT = sys.argv[1], sys.argv[2]
os.makedirs(OUT, exist_ok=True)
mt = pd.read_csv(os.path.join(R, "results", "metrics.csv"))
best = pd.read_csv(os.path.join(R, "results", "per_point_best.csv"))
dt = pd.read_csv(os.path.join(R, "results", "directivity.csv"))
sel = json.load(open(os.path.join(R, "sites_selected.json")))
summ = json.load(open(os.path.join(R, "results", "summary.json")))
psum = pd.read_csv(os.path.join(R, "points_summary.csv")).set_index("site")
rank = pd.read_csv(os.path.join(R, "site_ranking.csv"))
done = {s["label"] for s in summ["sites"]}
sites = [s for s in sel["sites"] if s["label"] in done]
LABEL = {"free_space": "Free Space", "3gpp_umi": "3GPP UMi", "3gpp_uma": "3GPP UMa", "3gpp_rma": "3GPP RMa",
         "ray_tracing": "Ray Tracing", "hybrid": "Hybrid"}


def m(model, v="base", group="all", agg="best"):
    r = mt[(mt.aggregation == agg) & (mt.variant == v) & (mt.model == model) & (mt.group == group)]
    return None if r.empty else r.iloc[0]


def n1(x):
    return f"$-${abs(x):.1f}" if x < 0 else f"{x:.1f}"


def n0(x):
    return f"{x:.0f}"


def n0m(x):
    return f"$-${abs(x):.0f}" if x < 0 else f"{x:.0f}"


def sgn(x):
    return f"$-${abs(x):.1f}" if x < 0 else f"+{x:.1f}"


WORDS = {0: "None", 1: "One", 2: "Two", 3: "Three", 4: "Four", 5: "Five", 6: "Six", 7: "Seven", 8: "Eight", 9: "Nine"}


# ---------------------------------------------------------------- facts used in the prose
F = {}
F["N"] = len(sites)
cls = pd.Series([s["cls"] for s in sites]).value_counts()
F["n_dense"], F["n_urban"], F["n_sub"] = (int(cls.get(c, 0)) for c in ("dense urban", "urban", "suburban"))
F["n_est"] = int(rank["gnb_dummy"].nunique())
F["n_link"] = int(rank["gnb_id"].notna().sum())
st = rank["status"].astype(str)
F["n_shared"] = int(st.str.contains("two different position").sum())
F["n_fewbins"] = int(st.str.contains("too few bins").sum())
F["n_relief"] = int(st.str.contains("relief").sum())
F["n_cells"] = sum(len(s["cells"]) for s in sites)
F["n_cells_ds"] = sum(1 for s in sites for c in s["cells"] if c["azimuth_src"] == "dataset")
F["az_med"] = sel["azimuth_check"]["median_abs_diff"]
F["az_n"] = sel["azimuth_check"]["n"]
pref = sel["reference_power"]
F["pref"], F["pmin"], F["pmax"] = pref["pref_dbm"], pref["pci_median_p10"], pref["pci_median_p90"]
F["boxes_min"] = min(s.get("boxes", 0) for s in summ["sites"])
F["boxes_max"] = max(s.get("boxes", 0) for s in summ["sites"])
F["Npts"] = summ["n_points_best"]
F["Ncell"] = summ["n_points_cell"]
F["samples"] = int(psum.loc[list(done), "samples"].sum())
F["spb"] = float((psum.loc[list(done), "samples_per_bin"] * psum.loc[list(done), "points"]).sum()
                 / psum.loc[list(done), "points"].sum())
F["los_pct"] = 100.0 * float(best[(best.variant == "base") & (best.model == "3gpp_uma")]["los"].mean())
F["xc_max"] = summ.get("crosscheck_max_abs_diff_db")
F["xc_rows"] = summ.get("crosscheck_rows")
F["relief_max"] = max(s.get("relief_m") or 0 for s in summ["sites"])
F["days"] = None
dropped = summ.get("dropped_sites") or []

# ray tracing below free space: share of NLOS bins where the thesis ray tracer predicts less loss than FSPL
rt = best[(best.variant == "base") & (best.model == "ray_tracing") & ~best.floored.astype(bool)].copy()
hmap = {s["label"]: s["h_used"] for s in sites}
d3 = np.hypot(rt["d2d_m"], rt["site"].map(hmap) - 1.5)
fspl = 20 * np.log10(4 * math.pi * d3 * 3.54e9 / 299792458.0)
F["rt_below_fspl"] = 100.0 * float((rt["pl_sim"] < fspl).mean())
F["rt_below_fspl_nlos"] = 100.0 * float((rt.loc[rt.los == 0, "pl_sim"] < fspl[rt.los == 0]).mean())
uma = best[(best.variant == "base") & (best.model == "3gpp_uma")]
F["meas_L_p5"], F["meas_L_p95"] = np.percentile(uma["L_db"], [5, 95])

U, Ui, Ra, Rt, Hy, Fs = (m(x) for x in ("3gpp_uma", "3gpp_umi", "3gpp_rma", "ray_tracing", "hybrid", "free_space"))
UL, UN = m("3gpp_uma", group="LOS"), m("3gpp_uma", group="NLOS")
UiL, UiN = m("3gpp_umi", group="LOS"), m("3gpp_umi", group="NLOS")
near = m("3gpp_uma", group="d=50-100")
near_i = m("3gpp_umi", group="d=50-100")
far = [m("3gpp_uma", group=f"d={a}-{b}") for a, b in ((200, 300), (300, 400), (400, 500), (500, 600))]
rt_near, rt_far = m("ray_tracing", group="d=50-100"), m("ray_tracing", group="d=500-600")
sd_sites = [(s["label"], m("3gpp_uma", group=f"site={s['label']}")) for s in sites]
sd_sites = [(k, r) for k, r in sd_sites if r is not None]
sd_lo = min(sd_sites, key=lambda t: t[1].sd)
sd_hi = max(sd_sites, key=lambda t: t[1].sd)
c_lo = min(sd_sites, key=lambda t: t[1].C)
c_hi = max(sd_sites, key=lambda t: t[1].C)
cls_d, cls_u = m("3gpp_uma", group="class=dense urban"), m("3gpp_uma", group="class=urban")
have = set(mt.variant)
St = {k: m(k, "strict") for k in ("ray_tracing", "hybrid")} if "strict" in have else None
Se = {k: m(k, "sector") for k in ("3gpp_uma", "3gpp_umi", "3gpp_rma", "hybrid", "ray_tracing")} if "sector" in have else None
Ex = {k: m(k, "ext") for k in ("3gpp_uma", "3gpp_umi", "hybrid", "ray_tracing")} if "ext" in have else None
Uc_omni, Uc_sec = m("3gpp_uma", "base", agg="cell"), m("3gpp_uma", "sector", agg="cell") if "sector" in have else None
dall = dt[dt.azimuth_source == "all"].sort_values("lo")
dir_30 = float(dall[dall.lo == 15].gain_rel_db.iloc[0])
dir_plateau = dall[(dall.lo >= 30) & (dall.lo < 75)].gain_rel_db.mean()
dir_back = float(dall.iloc[-1].gain_rel_db)


def best_two(models, key="sd"):
    rows = [(k, m(k)) for k in models]
    rows = [(k, r) for k, r in rows if r is not None and r.valid > 99]
    rows.sort(key=lambda t: getattr(t[1], key))
    return rows


rk = best_two(["3gpp_uma", "3gpp_umi", "3gpp_rma", "ray_tracing", "hybrid"])

# ---------------------------------------------------------------- LaTeX
T = []
w = T.append
w(r"""% =====================================================================================
% Outdoor validation against the Vienna 4G/5G Drive-Test Dataset
% Generated from the results of validation/vienna (branch vienna-validation); every number
% below comes from results/metrics.csv of that run.
% Placement: after Section 4.3.2. To make it part of Section 4.3.2 instead, change
% \subsection to \subsubsection and \subsubsection* to \paragraph.
% Packages: booktabs, graphicx (and amsmath). Bibliography: vienna_refs.bib.
% "Section 3.4.3", "Section 3.5", "Eq. (4.1)" and "Algorithm 1" refer to the thesis as numbered
% today; replace them with \ref{} to your own labels if you have them.
% =====================================================================================
\subsection{Outdoor Validation Against the Vienna 4G/5G Drive-Test Dataset}
\label{sec:vienna_validation}
""")
w(rf"""The digital-twin experiment of Section~4.3.2 validates the plugin indoors and at short range.
To test it in the outdoor macro-cell setting for which the 3GPP UMa and UMi models were derived, the
plugin was also compared with an independent, openly available drive-test campaign: the Vienna
4G/5G Drive-Test Dataset~\cite{{wiedner2026vienna,vienna2026zenodo}}. The comparison covers
{F['N']} real n78 base stations, {F['Npts']:,} measurement locations and all propagation models of
Section~3.5, and it was run with the plugin itself inside Gazebo.

\subsubsection*{{Measurement data}}
The dataset contains georeferenced LTE and 5G~NR measurements recorded in Vienna, Austria, between
June 2024 and March 2025 over about 100\,km$^2$ of urban and suburban
area~\cite{{wiedner2026vienna}}. Its scanner part was recorded with a PCTEL IBflex scanning receiver
and two omnidirectional antennas on the roof of the measurement car; for 5G~NR it reports the
SS-RSRP of every detected physical cell identity (PCI) and SSB beam in each measurement snapshot. For
a subset of one operator's base stations the dataset adds estimated positions, antenna heights and
sector azimuths, and it includes a 1\,m building (LOD1.4) and terrain model of the
city~\cite{{wien2025bkm}}. This validation uses that operator's n78 carrier (NR-ARFCN 636000,
3.54\,GHz), the band the plugin was developed for.

\subsubsection*{{Sites and digital twins}}
Of the {F['n_est']} base stations with estimated parameters, {F['n_link']} could be linked to scanner
detections through the dataset's identifiers. Each was mapped onto the network gNB identity decoded by
the scanner, which yields every n78 sector of the site, including sectors without an estimated
azimuth. For those, the azimuth was taken as the direction of the RSRP-weighted centroid of the
sector's samples, the method the dataset itself uses for its azimuths; on the {F['az_n']} sectors that do
have a dataset azimuth, the two estimates differ by {F['az_med']:.0f}$^\circ$ in the median.
{WORDS.get(F['n_shared'], F['n_shared'])} of the linked entries turned out to be two different position
estimates of the same gNB and were left out. Of the rest, sites with at least 150 measurement bins between 50 and 600\,m
and a terrain relief below 40\,m were kept ({F['n_fewbins']} sites had too few bins and
{F['n_relief']} too much relief), which gives the {F['N']} sites of
Table~\ref{{tab:vienna_sites}} ({F['n_dense']} dense-urban, {F['n_urban']} urban and
{F['n_sub']} suburban) with {F['n_cells']} sectors in total.
""")
if dropped:
    w(rf"""(Site{'s' if len(dropped) > 1 else ''} {', '.join(dropped)} met these criteria but could not be
simulated and {'are' if len(dropped) > 1 else 'is'} not included.)
""")
w(rf"""
For every site a 1.24$\times$1.24\,km Gazebo world centred on the gNB was generated automatically.
Building footprints were taken from OpenStreetMap~\cite{{osm2026}} and decomposed into at most four
axis-aligned boxes each, the obstacle abstraction of Section~3.4.3; building heights are the median
of the city model inside each footprint; the ground is flat. The worlds contain between
{F['boxes_min']:,} and {F['boxes_max']:,} boxes. Each n78 sector was configured as a separate gNB at
the estimated position and height of its site, and the receiver height was set to 1.5\,m, the
height of the scanner antennas. Shadow fading was disabled so that the plugin returns deterministic
predictions. Four plugin configurations were run on every world: the thesis configuration
(omnidirectional gNBs and the single-bounce ray tracer of Section~3.5) and three opt-in extensions,
namely strict reflections (a reflection is accepted only on the front face of a box and only if both
of its legs are unobstructed), the 3GPP TR~38.901 sector antenna pattern~\cite{{3gpp38901}} (65$^\circ$
half-power beamwidth, 30\,dB maximum attenuation) pointed at each sector's azimuth, and both
together. The plugin answered all {F['Npts']:,} locations for all six models through its batch query
interface.""")
if F["xc_max"] is not None:
    w(rf""" As a check of the pipeline, {F['xc_rows']:,} randomly chosen predictions were recomputed with
an independent Python implementation of the same models; the largest difference was
{F['xc_max']:.3f}\,dB.""")
w(rf"""

\subsubsection*{{Processing and error metric}}
For every snapshot and PCI the strongest SSB beam was kept, which is the cell-level SS-RSRP. Samples
between 50 and 600\,m from the gNB were averaged in linear power over 10$\times$10\,m bins
({F['spb']:.1f} snapshots per bin on average); bins whose centre falls inside a building box were
removed as GNSS errors. In each bin the strongest sector of the site is the best server, which is the
quantity the plugin's best-server heatmap shows. This gives {F['Npts']:,} bins. The measured coupling
loss is
\begin{{equation}}
  L = P_\mathrm{{ref}} - \mathrm{{RSRP}},
  \label{{eq:vienna_coupling}}
\end{{equation}}
where $P_\mathrm{{ref}} = {F['pref']:.0f}$\,dBm is the SS/PBCH block power per resource element of
the operator's n78 cells, obtained as the median of RSRP plus path loss in the dataset's handset logs
(the per-cell medians lie between {F['pmin']:.1f} and {F['pmax']:.1f}\,dBm). $L$ still contains the
gains of the gNB beam and of the scanner antenna, which are not part of the dataset. The plugin's
output was converted to path loss as in Algorithm~1, $\mathrm{{PL}}_\mathrm{{sim}} = P_\mathrm{{tx}} -
P_\mathrm{{RX}}$, with $P_\mathrm{{tx}} = 60$\,dBm and 0\,dBi gains so that no prediction is clipped
by the plugin's $-150$\,dBm output floor. The error is
\begin{{equation}}
  e = \mathrm{{PL}}_\mathrm{{sim}} - \left(L + C\right),
  \label{{eq:vienna_error}}
\end{{equation}}
where $C$ is one constant per model and configuration that stands for the unknown antenna gains. $C$
was estimated leave-one-site-out: the errors of a site use the mean of $\mathrm{{PL}}_\mathrm{{sim}}
- L$ over all other sites, so no site is scored with an offset fitted on its own data. The mean over
all sites, $\hat{{C}}$, is the antenna gain that a model implies. It is reported separately because it
measures the absolute level of a model: it must be positive and of the order of a beam gain plus a
few dB for the scanner antenna. Bins in which the plugin returned its output floor, i.e.\ predicted no
usable signal, are counted as not valid. The remaining metrics are those of Section~4.3.1: mean error
(ME), mean absolute error (MAE), RMSE, standard deviation of the error (SD), Pearson correlation,
the share of bins within $\pm$6\,dB and the accuracy of Eq.~(4.1). Since the offset is removed, SD is
the main figure of merit.

\subsubsection*{{Results: thesis configuration}}
\input{{tables/vienna_sites}}
\input{{tables/vienna_results}}
Table~\ref{{tab:vienna_results}} and Figure~\ref{{fig:vienna_scatter}} summarise the thesis
configuration. The three 3GPP models agree with the measurements to an error SD of
{n1(Ui.sd)}\,dB (UMi), {n1(U.sd)}\,dB (UMa) and {n1(Ra.sd)}\,dB (RMa), with correlations of
{Ui.r:.2f}, {U.r:.2f} and {Ra.r:.2f}; {n0(U.w6)}\,\% of the bins are within $\pm$6\,dB for UMa
(Figure~\ref{{fig:vienna_cdf}}).
UMa and UMi imply an antenna gain of $\hat{{C}}={n1(U.C)}$\,dB and {n1(Ui.C)}\,dB, a positive
value of the expected order for a broad SSB beam plus the scanner antenna, so their absolute level is
plausible as well. RMa reaches a similar SD but implies a gain of {n1(Ra.C)}\,dB,
i.e.\ it predicts too little path loss for a city, as expected from a rural model. In non-line-of-sight
bins, which are {100 - F['los_pct']:.0f}\,\% of the data, the UMa error SD is {n1(UN.sd)}\,dB
(Table~\ref{{tab:vienna_losnlos}}). This is the spread expected of a site-generic model in a real city:
TR~38.901 itself assigns a shadow-fading standard deviation of 6\,dB to UMa NLOS~\cite{{3gpp38901}},
and the estimated
site parameters, the 10\,m local means and the simplified geometry add to it (see the limitations
below).
""")
w(rf"""
The ray tracer and the hybrid model behave differently. Both imply an antenna gain of about
{n0m(Rt.C)}\,dB, which is physically impossible: they predict {abs(Rt.C - U.C):.0f}\,dB more received
power than the 3GPP models, and their correlation with the measurements is only {Rt.r:.2f} and
{Hy.r:.2f}. In {F['rt_below_fspl_nlos']:.0f}\,\% of the NLOS bins the thesis ray tracer even
predicts less loss than free space over the same distance. The cause is visible in
Section~3.5: every box face whose specular point lies on the face contributes a reflected path with
only the reflection loss, without testing whether the two legs of the path are blocked, and all
paths are added incoherently. In a small scene with few obstacles this has a limited effect; with the
{F['boxes_min']:,}--{F['boxes_max']:,} boxes of a city-scale world it adds up to tens of dB, and the
prediction becomes almost independent of distance
(Figure~\ref{{fig:vienna_distance}}: the mean error of the ray tracer drifts from
{sgn(rt_near.me)}\,dB at 50--100\,m to {sgn(rt_far.me)}\,dB at 500--600\,m). After the offset is removed the SD of both models
({n1(Rt.sd)} and {n1(Hy.sd)}\,dB) is still larger than that of the 3GPP models.
The free-space model with 15\,dB per crossed box predicts no usable signal in
{100 - Fs.valid:.0f}\,\% of the bins and an error SD of {n1(Fs.sd)}\,dB in the rest. In a city the
signal does not reach the street by penetrating dozens of buildings but by diffraction over roofs
and around corners, which this model does not contain.

\input{{tables/vienna_losnlos}}
Line of sight in the Gazebo world is the weakest point of all models. In the {F['los_pct']:.0f}\,\%
of bins with geometric line of sight, UMa predicts {abs(UL.me):.0f}\,dB too little path loss on
average (ME {sgn(UL.me)}\,dB), against {sgn(UN.me)}\,dB in NLOS. Geometric line of sight in a world of
building boxes is not optical line of sight in the street: trees, parked vehicles, street furniture
and building details are missing, and the estimated gNB position is uncertain by tens of metres. In
addition, the bins closest to the gNB, which are also most often in line of sight, lie below the
main lobe of the down-tilted antenna, whose vertical pattern the plugin does not model: between 50
and 100\,m the UMa error is {sgn(near.me)}\,dB on average, while beyond 200\,m it stays within
$\pm${max(abs(r.me) for r in far):.1f}\,dB (Figure~\ref{{fig:vienna_distance}}).

\input{{tables/vienna_persite}}
Per site (Table~\ref{{tab:vienna_persite}}), the UMa error SD ranges from {n1(sd_lo[1].sd)}\,dB
({sd_lo[0]}) to {n1(sd_hi[1].sd)}\,dB ({sd_hi[0]}); it is {n1(cls_d.sd)}\,dB at the dense-urban and
{n1(cls_u.sd)}\,dB at the urban sites. The offset that a site would need on its own varies more,
from {n1(c_lo[1].C)}\,dB ({c_lo[0]}) to {n1(c_hi[1].C)}\,dB ({c_hi[0]}); differences in antenna
gain, tilt and transmit configuration between sites, and errors in the estimated positions and
heights, appear here, and the leave-one-site-out offset charges them to the model.
Figure~\ref{{fig:vienna_maps}} shows where the errors occur.
""")
if Se is not None and St is not None:
    w(rf"""
\subsubsection*{{Results: opt-in extensions}}
\input{{tables/vienna_variants}}
Table~\ref{{tab:vienna_variants}} repeats the comparison with the plugin's opt-in extensions. Strict
reflections remove the excess power of the ray tracer, but a ray tracer without diffraction then
finds no path at all in {100 - St['ray_tracing'].valid:.0f}\,\% of the bins, and in the rest it
predicts too much loss (implied gain {n1(St['ray_tracing'].C)}\,dB), because deep NLOS paths pay
15\,dB for every box they cross. The hybrid model benefits most. It takes the stronger of UMi and
the ray tracer in NLOS, so it now keeps UMi wherever the ray tracer finds no plausible path and
uses the reflections only where they are geometrically valid. Its implied gain becomes
{n1(St['hybrid'].C)}\,dB (from {n1(Hy.C)}\,dB), its correlation {St['hybrid'].r:.2f} (from
{Hy.r:.2f}) and its error SD {n1(St['hybrid'].sd)}\,dB (from {n1(Hy.sd)}\,dB), on par with the 3GPP
models.

The TR~38.901 sector pattern does not improve the agreement: with it, the UMa error SD grows from
{n1(U.sd)} to {n1(Se['3gpp_uma'].sd)}\,dB for the best server and from {n1(Uc_omni.sd)} to
{n1(Uc_sec.sd)}\,dB when every detected sector is compared with its own prediction
(Table~\ref{{tab:vienna_cells}}). Figure~\ref{{fig:vienna_directivity}} shows why. The measured
signal of a sector, relative to the omnidirectional prediction, falls by only {abs(dir_30):.0f}\,dB
within 30$^\circ$ of the azimuth, stays about {abs(dir_plateau):.0f}\,dB below the boresight value out
to 75$^\circ$ and is only {abs(dir_back):.0f}\,dB down behind the antenna, whereas the TR~38.901 element pattern drops by 23\,dB at
90$^\circ$ and by its full 30\,dB beyond about 103$^\circ$. In an urban street most energy arrives scattered from many
directions, and the SSB beams sweep the whole sector, so the effective pattern at street level is
far broader than the antenna pattern. (The scanner reports a sector only when it detects it, so the
weakest back-lobe signals are missing and the measured front-to-back ratio is, if anything, too
small; this cannot explain the flat region between 30$^\circ$ and 75$^\circ$.) A pattern of this
kind would have to be fitted to measurements before it improves the prediction.
\input{{tables/vienna_cells}}
""")
w(rf"""
\subsubsection*{{Limitations}}
The comparison inherits the uncertainties of an opportunistic data set. The gNB positions, heights
and azimuths are estimates, not operator data; for 5G~NR the dataset reports a timing-advance
residual of about 70\,m in the median~\cite{{wiedner2026vienna}}. Antenna gains, tilts and vertical
patterns are unknown, which is why the absolute level is handled through $C$. With
{F['spb']:.1f} snapshots per 10\,m bin, the local means still contain some fast fading. The plugin
assumes flat ground, while the terrain relief around the sites reaches {F['relief_max']:.0f}\,m. The
worlds approximate each building by at most four boxes, leave out vegetation and street furniture,
and use a map that is more recent than the measurements. The scanner only records cells above its
detection threshold, so very weak signals are under-represented. Finally, all sites belong to one
operator and one carrier, and none of them is rural, so the RMa model could not be validated in
its intended scenario.

\subsubsection*{{Summary}}
On {F['Npts']:,} measurement bins around {F['N']} n78 base stations in Vienna, the plugin's 3GPP
UMa and UMi models, evaluated in automatically generated Gazebo worlds with geometric line-of-sight
detection, reproduce the measured coverage with an error SD of {n1(U.sd)}\,dB and {n1(Ui.sd)}\,dB
({n1(UN.sd)}\,dB for UMa in NLOS) and with a plausible absolute level. These are the models to use
for outdoor macro-cell scenarios. The hybrid model, which performed best in the indoor digital twin,
and the ray tracer overestimate the received power by tens of dB in city-scale worlds because
reflections are not tested for blockage. With the strict-reflection option the hybrid model reaches
the accuracy of the 3GPP models, but pure ray tracing would still need a diffraction mechanism to
be usable outdoors. The free-space model with
wall losses is not suitable outdoors. The validation also identified two concrete improvements for
the plugin: a vertical antenna pattern for the bins near the gNB, and an effective sector pattern
fitted to street-level measurements.

% ------------------------------------------------------------------------------------- figures
\begin{{figure}}[htbp]
  \centering
  \includegraphics[width=\linewidth]{{figures/vienna_site_maps.pdf}}
  \caption{{The {F['N']} Vienna sites in their Gazebo worlds (1.24$\times$1.24\,km, buildings
  shaded by height). Each dot is a 10\,m measurement bin, coloured by the error of the 3GPP UMa
  model in the thesis configuration; arrows mark the sector azimuths at the gNB ($\blacktriangle$).}}
  \label{{fig:vienna_maps}}
\end{{figure}}

\begin{{figure}}[htbp]
  \centering
  \includegraphics[width=\linewidth]{{figures/vienna_scatter.pdf}}
  \caption{{Predicted versus measured coupling loss for the best-serving sector of each bin, thesis
  configuration ({F['Npts']:,} bins, offset $\hat{{C}}$ removed leave-one-site-out). Solid line: perfect
  agreement; dotted: $\pm$6\,dB.}}
  \label{{fig:vienna_scatter}}
\end{{figure}}

\begin{{figure}}[htbp]
  \centering
  \includegraphics[width=\linewidth]{{figures/vienna_error_distance.pdf}}
  \caption{{Error versus distance from the gNB (mean $\pm$ one standard deviation per distance
  class), thesis configuration.}}
  \label{{fig:vienna_distance}}
\end{{figure}}

\begin{{figure}}[htbp]
  \centering
  \includegraphics[width=\linewidth]{{figures/vienna_error_cdf.pdf}}
  \caption{{Cumulative distribution of the absolute error over all bins, thesis configuration
  (left) and with sector pattern and strict reflections (right). Bins without a valid prediction
  keep a curve below 1; the dotted line marks 6\,dB.}}
  \label{{fig:vienna_cdf}}
\end{{figure}}
""")
if Se is not None:
    w(r"""
\begin{figure}[htbp]
  \centering
  \includegraphics[width=\linewidth]{figures/vienna_directivity.pdf}
  \caption{Effective sector pattern at street level: measured signal of each sector relative to the
  omnidirectional 3GPP UMa prediction, as a function of the angle between the bin and the sector
  azimuth, normalised to the boresight bin (all sectors and sites), compared with the TR~38.901
  pattern used by the plugin.}
  \label{fig:vienna_directivity}
\end{figure}
""")
tex = "".join(T)
with open(os.path.join(OUT, "vienna_validation.tex"), "w") as fh:
    fh.write(tex)
for sub in ("tables", "figures"):
    dst = os.path.join(OUT, sub)
    if os.path.exists(dst):
        shutil.rmtree(dst)
    shutil.copytree(os.path.join(R, "latex", sub), dst)
print(json.dumps({k: (round(v, 2) if isinstance(v, float) else v) for k, v in F.items()}, indent=1))
print("ranking by SD:", [(k, round(r.sd, 2)) for k, r in rk])
