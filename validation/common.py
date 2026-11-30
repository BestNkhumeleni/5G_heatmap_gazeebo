"""
common.py - helpers shared by the toolkit scripts:
  * CSV reading with flexible column names and simple row filters
  * NR-ARFCN / EARFCN -> frequency
  * grouping of (estimated) cell tables into gNB sites
  * reading obstacles and HeatmapPlugin parameters back out of an SDF world
    (same rules as HeatmapPlugin::UpdateObstacles)
"""
from __future__ import annotations

import csv
import json
import math
import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field

import numpy as np

# Model-name substrings that HeatmapPlugin::UpdateObstacles skips (case-insensitive).
PLUGIN_SKIP_SUBSTRINGS = ("ground", "gnb", "sun")


# --------------------------------------------------------------------------------------
# CSV helpers
# --------------------------------------------------------------------------------------
def sniff_dialect(path):
    with open(path, "r", newline="", encoding="utf-8-sig") as fh:
        sample = fh.read(65536)
    try:
        return csv.Sniffer().sniff(sample, delimiters=",;\t|")
    except csv.Error:
        return csv.excel


def read_csv_rows(path, limit=None):
    """Yield dict rows from a CSV (comma/semicolon/tab auto-detected). Parquet is also accepted."""
    if str(path).lower().endswith(".parquet"):
        try:
            import pandas as pd  # type: ignore
        except ImportError as exc:
            raise SystemExit("Reading parquet needs pandas + pyarrow (pip install pandas pyarrow), "
                             "or convert the file to CSV first.") from exc
        df = pd.read_parquet(path)
        for i, rec in enumerate(df.to_dict(orient="records")):
            if limit and i >= limit:
                return
            yield {k: ("" if v is None else str(v)) for k, v in rec.items()}
        return
    dialect = sniff_dialect(path)
    with open(path, "r", newline="", encoding="utf-8-sig") as fh:
        rdr = csv.DictReader(fh, dialect=dialect)
        for i, row in enumerate(rdr):
            if limit and i >= limit:
                return
            yield row


def find_col(fieldnames, wanted, required=True):
    """Case-insensitive column lookup. `wanted` may be a name or a list of candidates."""
    cands = [wanted] if isinstance(wanted, str) else list(wanted)
    low = {f.lower().strip(): f for f in fieldnames}
    for c in cands:
        if c is None:
            continue
        if c in fieldnames:
            return c
        if c.lower().strip() in low:
            return low[c.lower().strip()]
    if required:
        raise SystemExit(f"Column not found: tried {cands}. Available: {list(fieldnames)}")
    return None


def to_float(v):
    try:
        f = float(str(v).strip())
        return f if math.isfinite(f) else None
    except (TypeError, ValueError):
        return None


_FILTER_RE = re.compile(r"^\s*([^=!<>~\s]+)\s*(==|!=|>=|<=|>|<|~| in | notin )\s*(.+?)\s*$")


class RowFilter:
    """Tiny filter language:  col==v  col!=v  col>=v  col<=v  col>v  col<v
    col~regex   'col in a,b,c'   'col notin a,b'  (numeric compare when both sides parse)."""

    def __init__(self, expr: str):
        m = _FILTER_RE.match(expr)
        if not m:
            raise SystemExit(f"Bad filter expression: {expr!r}")
        self.col, self.op, self.val = m.group(1), m.group(2).strip(), m.group(3)
        self.expr = expr
        if self.op in ("in", "notin"):
            self.set = {s.strip() for s in self.val.split(",")}
            self.numset = {to_float(s) for s in self.set} - {None}
        elif self.op == "~":
            self.rx = re.compile(self.val)

    def __call__(self, row, colmap):
        col = colmap.get(self.col)
        if col is None:
            col = find_col(list(row.keys()), self.col)
            colmap[self.col] = col
        raw = row.get(col, "")
        if self.op == "~":
            return bool(self.rx.search(str(raw)))
        if self.op in ("in", "notin"):
            f = to_float(raw)
            hit = str(raw).strip() in self.set or (f is not None and f in self.numset)
            return hit if self.op == "in" else not hit
        a, b = to_float(raw), to_float(self.val)
        if a is not None and b is not None:
            return {"==": a == b, "!=": a != b, ">=": a >= b, "<=": a <= b, ">": a > b, "<": a < b}[self.op]
        s = str(raw).strip()
        if self.op == "==":
            return s == self.val
        if self.op == "!=":
            return s != self.val
        return False


# --------------------------------------------------------------------------------------
# Frequencies
# --------------------------------------------------------------------------------------
def nrarfcn_to_hz(n):
    """3GPP TS 38.104 global frequency raster."""
    n = float(n)
    if n < 600000:
        return n * 5e3
    if n < 2016667:
        return 3e9 + (n - 600000) * 15e3
    return 24250.08e6 + (n - 2016667) * 60e3


def nr_band_of(freq_hz):
    f = freq_hz / 1e6
    if 3300 <= f <= 3800:
        return "n78"
    if 3300 <= f <= 4200:
        return "n77"
    if 2496 <= f <= 2690:
        return "n41"
    if 2110 <= f <= 2170:
        return "n1"
    if 1805 <= f <= 1880:
        return "n3"
    if 758 <= f <= 803:
        return "n28"
    if 791 <= f <= 821:
        return "n20"
    if 24250 <= f <= 29500:
        return "FR2"
    return "?"


# --------------------------------------------------------------------------------------
# Cell tables -> gNB sites
# --------------------------------------------------------------------------------------
@dataclass
class Site:
    site_id: str
    lat: float
    lon: float
    height_m: float
    freq_hz: float = 3.5e9
    tx_power_dbm: float | None = None
    tx_gain_dbi: float | None = None
    azimuths_deg: list = field(default_factory=list)
    pcis: list = field(default_factory=list)
    cell_ids: list = field(default_factory=list)
    note: str = ""

    def as_dict(self):
        return dict(site_id=self.site_id, lat=self.lat, lon=self.lon, height_m=self.height_m,
                    freq_hz=self.freq_hz, tx_power_dbm=self.tx_power_dbm, tx_gain_dbi=self.tx_gain_dbi,
                    azimuths_deg=self.azimuths_deg, pcis=self.pcis, cell_ids=self.cell_ids, note=self.note)


CELL_COLS = {
    "tech": ["technology", "tech", "rat", "radio"],
    "site": ["gnb_id_dummy", "gnb_id", "enb_id", "site_id", "site", "node_id", "nodeb_id"],
    "pci": ["pci", "physical_cell_id", "pcid", "nr5g_pcid"],
    "cell": ["cell_id_dummy", "cell_id", "cellid", "ci", "nci"],
    "lat": ["latitude", "lat", "site_lat", "y"],
    "lon": ["longitude", "lon", "lng", "site_lon", "x"],
    "height": ["height_m", "height", "antenna_height", "ant_height_m", "agl_m"],
    "azimuth": ["azimuth_deg", "azimuth", "bearing", "az"],
    "chan": ["channel_number", "nrarfcn", "arfcn", "earfcn", "channel"],
    "freq": ["frequency_khz", "frequency_mhz", "frequency_hz", "frequency", "freq"],
}


def _freq_from_row(row, cols):
    if cols["freq"]:
        f = to_float(row.get(cols["freq"]))
        if f:
            name = cols["freq"].lower()
            if "khz" in name:
                return f * 1e3
            if "mhz" in name:
                return f * 1e6
            if f < 1e5:          # assume MHz
                return f * 1e6
            if f < 1e8:          # assume kHz
                return f * 1e3
            return f
    if cols["chan"]:
        n = to_float(row.get(cols["chan"]))
        if n:
            return nrarfcn_to_hz(n)
    return None


def load_sites_from_cells(path, tech_regex=r"(?i)nr|5g", freq_min_hz=None, freq_max_hz=None,
                          default_height=25.0, cluster_m=40.0, overrides=None):
    """Group an (estimated) cell table into gNB sites.

    Works with the Vienna 4G/5G Drive-Test Dataset 'estimated cells' table
    (technology, gnb_id_dummy, pci, latitude, longitude, height_m, azimuth_deg, channel_number)
    and with any similar table; column names are matched case-insensitively.
    """
    rows = list(read_csv_rows(path))
    if not rows:
        raise SystemExit(f"No rows in {path}")
    names = list(rows[0].keys())
    cols = {k: find_col(names, v, required=k in ("lat", "lon")) for k, v in CELL_COLS.items()}
    if overrides:
        cols.update({k: v for k, v in overrides.items() if v})
    rx = re.compile(tech_regex) if (tech_regex and cols["tech"]) else None
    groups: dict[str, list] = {}
    for r in rows:
        if rx and not rx.search(str(r.get(cols["tech"], ""))):
            continue
        lat, lon = to_float(r.get(cols["lat"])), to_float(r.get(cols["lon"]))
        if lat is None or lon is None:
            continue
        f = _freq_from_row(r, cols)
        if freq_min_hz and (f is None or f < freq_min_hz):
            continue
        if freq_max_hz and (f is None or f > freq_max_hz):
            continue
        key = str(r.get(cols["site"], "")).strip() if cols["site"] else ""
        if not key:
            key = f"{lat:.4f},{lon:.4f}"
        groups.setdefault(key, []).append((r, lat, lon, f))
    sites = []
    for key, items in groups.items():
        lats = np.array([i[1] for i in items])
        lons = np.array([i[2] for i in items])
        hs = [to_float(i[0].get(cols["height"])) for i in items] if cols["height"] else []
        hs = [h for h in hs if h is not None and h > 0]
        fs = [i[3] for i in items if i[3]]
        az = [to_float(i[0].get(cols["azimuth"])) for i in items] if cols["azimuth"] else []
        pcis = sorted({str(i[0].get(cols["pci"], "")).strip() for i in items if cols["pci"]} - {""})
        cells = sorted({str(i[0].get(cols["cell"], "")).strip() for i in items if cols["cell"]} - {""})
        sites.append(Site(site_id=str(key), lat=float(np.median(lats)), lon=float(np.median(lons)),
                          height_m=float(np.median(hs)) if hs else default_height,
                          freq_hz=float(np.median(fs)) if fs else 3.5e9,
                          azimuths_deg=[round(a, 1) for a in az if a is not None],
                          pcis=pcis, cell_ids=cells,
                          note=f"{len(items)} cells from {path.split('/')[-1]}"
                               + ("" if hs else f"; height defaulted to {default_height} m")))
    # merge sites that share a mast (different site keys within cluster_m)
    merged = []
    for s in sorted(sites, key=lambda s: -len(s.pcis)):
        for m in merged:
            dy = (s.lat - m.lat) * 111_132.0
            dx = (s.lon - m.lon) * 111_320.0 * math.cos(math.radians(m.lat))
            if math.hypot(dx, dy) < cluster_m and abs(s.freq_hz - m.freq_hz) < 1e6:
                m.pcis = sorted(set(m.pcis) | set(s.pcis))
                m.cell_ids = sorted(set(m.cell_ids) | set(s.cell_ids))
                m.azimuths_deg += s.azimuths_deg
                m.note += f"; merged {s.site_id}"
                break
        else:
            merged.append(s)
    return merged


# --------------------------------------------------------------------------------------
# SDF parsing (mirrors HeatmapPlugin::UpdateObstacles)
# --------------------------------------------------------------------------------------
def _pose(el):
    if el is None or not (el.text or "").strip():
        return np.eye(4)
    v = [float(t) for t in el.text.split()]
    v += [0.0] * (6 - len(v))
    x, y, z, r, p, yw = v[:6]
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(yw), math.sin(yw)
    m = np.eye(4)
    m[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                 [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                 [-sp, cp * sr, cp * cr]]
    m[:3, 3] = [x, y, z]
    return m


@dataclass
class Obstacle:
    model: str
    cx: float
    cy: float
    cz: float
    sx: float
    sy: float
    sz: float
    # appearance of the matching visual: (r, g, b, alpha, mean specular, transparency) or None
    look: tuple = None

    @property
    def bmin(self):
        return np.array([self.cx - self.sx / 2, self.cy - self.sy / 2, self.cz - self.sz / 2])

    @property
    def bmax(self):
        return np.array([self.cx + self.sx / 2, self.cy + self.sy / 2, self.cz + self.sz / 2])


def load_world(path):
    tree = ET.parse(path)
    root = tree.getroot()
    world = root.find("world")
    if world is None:
        raise SystemExit(f"No <world> in {path}")
    return world


def _llround(v):
    """C++ std::llround (half away from zero)."""
    return int(math.floor(v + 0.5)) if v >= 0 else -int(math.floor(-v + 0.5))


def _pose_key(pose_el):
    v = [float(t) for t in (pose_el.text or "").split()] if pose_el is not None and (pose_el.text or "").strip() else []
    v += [0.0] * (3 - len(v))
    return tuple(_llround(c * 100.0) for c in v[:3])


def _color(text, default):
    if text is None or not text.strip():
        return default
    v = [float(t) for t in text.split()]
    return tuple(v + [1.0] * (4 - len(v)))[:4] if len(v) >= 3 else default


def _visual_look(vis):
    """Appearance as Gazebo stores it: sdf::Material diffuse/specular + visual transparency.
    None when the visual has no <material> (the plugin then keeps the default material)."""
    mat = vis.find("material")
    if mat is None:
        return None
    r, g, b, a = _color(mat.findtext("diffuse"), (0.0, 0.0, 0.0, 1.0))
    sr, sg, sb, _sa = _color(mat.findtext("specular"), (0.0, 0.0, 0.0, 1.0))
    tr = float(vis.findtext("transparency", "0") or 0.0)
    return (r, g, b, a, (sr + sg + sb) / 3.0, tr)


def load_obstacles(path):
    """Obstacles exactly as HeatmapPlugin sees them: every <collision> with <box> or <cylinder>
    in models whose name does not contain 'ground', 'gnb' or 'sun'. Rotation is ignored for the
    box extent (the plugin uses size/2 around the collision position). Each obstacle also gets
    the appearance of the visual with the same pose in its link (else the link's first visual),
    as used by <use_sdf_materials>."""
    world = load_world(path)
    obs, skipped_includes = [], 0
    for model in world.iter("model"):
        name = model.get("name", "")
        if any(s in name.lower() for s in PLUGIN_SKIP_SUBSTRINGS):
            continue
        mp = _pose(model.find("pose"))
        for link in model.findall("link"):
            lp = mp @ _pose(link.find("pose"))
            looks, first_look = {}, None
            for vis in link.findall("visual"):
                lk = _visual_look(vis)
                if lk is None:
                    continue
                looks[_pose_key(vis.find("pose"))] = lk
                if first_look is None:
                    first_look = lk
            for col in link.findall("collision"):
                wp = lp @ _pose(col.find("pose"))
                g = col.find("geometry")
                if g is None:
                    continue
                box, cyl = g.find("box"), g.find("cylinder")
                if box is not None:
                    sx, sy, sz = [float(t) for t in box.findtext("size", "1 1 1").split()]
                elif cyl is not None:
                    r = float(cyl.findtext("radius", "0.5"))
                    sx = sy = 2 * r
                    sz = float(cyl.findtext("length", "1"))
                else:
                    continue
                look = looks.get(_pose_key(col.find("pose")), first_look)
                obs.append(Obstacle(name, wp[0, 3], wp[1, 3], wp[2, 3], sx, sy, sz, look))
    for _ in world.iter("include"):
        skipped_includes += 1
    if skipped_includes:
        print(f"  note: {skipped_includes} <include> element(s) not resolved (their boxes are not loaded)")
    return obs


def obstacles_to_arrays(obs):
    if not obs:
        return np.zeros((0, 3)), np.zeros((0, 3))
    bmin = np.array([[o.cx - o.sx / 2, o.cy - o.sy / 2, o.cz - o.sz / 2] for o in obs])
    bmax = np.array([[o.cx + o.sx / 2, o.cy + o.sy / 2, o.cz + o.sz / 2] for o in obs])
    return bmin, bmax


def load_plugin_params(path):
    world = load_world(path)
    for pl in world.findall("plugin"):
        if "heatmap" in (pl.get("filename", "") + pl.get("name", "")).lower():
            return {c.tag: (c.text or "").strip() for c in pl}
    raise SystemExit(f"No HeatmapPlugin block in {path}")


def plugin_bool(p, key, default=False):
    v = str(p.get(key, "")).strip().lower()
    if v == "":
        return default
    return v in ("1", "true", "on", "yes")


def gnbs_from_plugin_params(p):
    """Reproduce HeatmapPlugin::Configure gNB parsing (legacy gnb_pose first, then gnb_N_*),
    including the optional sector pattern (gnb_[N_]boresight_deg, hpbw_deg, ...)."""
    def f(key, default):
        return float(p[key]) if key in p and p[key] != "" else default
    tx = f("tx_dbm", 30.0)
    gain = f("tx_gain_dbi", 0.0)
    freq = f("frequency_hz", 3.5e9)
    pdef = dict(enabled=False, boresight=0.0, hpbw=f("sector_hpbw_deg", 65.0),
                max_atten=f("sector_max_atten_db", 30.0), downtilt=f("sector_downtilt_deg", 0.0),
                vbw=f("sector_vbw_deg", 0.0), sla_v=30.0)

    def pattern(prefix):
        pat = dict(pdef)
        if prefix + "boresight_deg" in p:
            pat["enabled"] = True
            pat["boresight"] = f(prefix + "boresight_deg", 0.0)
        for key, name in (("hpbw_deg", "hpbw"), ("max_atten_db", "max_atten"),
                          ("downtilt_deg", "downtilt"), ("vbw_deg", "vbw")):
            if prefix + key in p:
                pat[name] = f(prefix + key, pat[name])
        return pat

    gnbs = []
    if "gnb_pose" in p:
        v = [float(t) for t in p["gnb_pose"].split()]
        gnbs.append(dict(id=0, name="gNB_0", pos=v[:3], tx=tx, gain=gain, freq=freq, enabled=True,
                         pattern=pattern("gnb_")))
    n = int(float(p["gnb_count"])) if "gnb_count" in p else 0
    if "gnb_count" not in p:
        while f"gnb_{n}_pose" in p and n < 20:
            n += 1
    for i in range(n):
        pre = f"gnb_{i}_"
        if pre + "pose" not in p:
            continue
        gid = len(gnbs)
        v = [float(t) for t in p[pre + "pose"].split()]
        gnbs.append(dict(id=gid, name=p.get(pre + "name", f"gNB_{gid}"), pos=v[:3],
                         tx=f(pre + "tx_power", tx), gain=f(pre + "tx_gain", gain),
                         freq=f(pre + "frequency", freq),
                         enabled=p.get(pre + "enabled", "true").lower() not in ("false", "0"),
                         pattern=pattern(pre)))
    if not gnbs:
        gnbs.append(dict(id=0, name="gNB_0", pos=[0.0, 0.0, f("tx_height", 10.0)], tx=tx, gain=gain,
                         freq=freq, enabled=True, pattern=dict(pdef)))
    return gnbs


def load_meta(path):
    with open(path, "r", encoding="utf-8") as fh:
        return json.load(fh)
