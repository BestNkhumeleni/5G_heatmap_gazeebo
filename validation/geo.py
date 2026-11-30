"""
geo.py - shared helpers for the Gazebo 5G validation toolkit.

Pure Python + numpy (no GDAL / shapely / pyproj needed for the OSM path).

Contents
  * LocalFrame          WGS84 <-> local East-North-Up metres, optional yaw so that
                        the Gazebo axes line up with the street grid.
  * dominant_orientation  finds the dominant building-edge direction (mod 90 deg).
  * footprint_to_boxes  turns a footprint polygon (with holes) into a small set of
                        AXIS-ALIGNED rectangles. The HeatmapPlugin ignores rotation
                        and builds an AABB from <box><size>, so every obstacle we
                        write must have zero yaw.
  * OSM parsing         Overpass JSON (out geom) and GeoJSON -> polygons + tags.
  * Height rules        height / building:levels / defaults.
  * RasterSampler       optional GeoTIFF sampling (building-height model, DEM).
"""
from __future__ import annotations

import math
import re
from dataclasses import dataclass, field

import numpy as np

# --------------------------------------------------------------------------------------
# WGS84 local tangent plane
# --------------------------------------------------------------------------------------
_A = 6378137.0
_F = 1.0 / 298.257223563
_E2 = _F * (2.0 - _F)


def _ecef(lat_deg, lon_deg, h):
    lat = np.radians(lat_deg)
    lon = np.radians(lon_deg)
    s, c = np.sin(lat), np.cos(lat)
    n = _A / np.sqrt(1.0 - _E2 * s * s)
    return ((n + h) * c * np.cos(lon), (n + h) * c * np.sin(lon), (n * (1.0 - _E2) + h) * s)


def _geodetic(x, y, z):
    lon = np.arctan2(y, x)
    p = np.hypot(x, y)
    lat = np.arctan2(z, p * (1.0 - _E2))
    h = np.zeros_like(p)
    for _ in range(8):
        s = np.sin(lat)
        n = _A / np.sqrt(1.0 - _E2 * s * s)
        h = p / np.cos(lat) - n
        lat = np.arctan2(z, p * (1.0 - _E2 * n / (n + h)))
    return np.degrees(lat), np.degrees(lon), h


class LocalFrame:
    """East-North-Up tangent plane at (lat0, lon0), rotated by `rotation_deg`.

    rotation_deg is the counter-clockwise angle of the Gazebo +x axis measured from
    East. 0 means x = East, y = North (the Gazebo/ROS ENU convention).
    """

    def __init__(self, lat0: float, lon0: float, h0: float = 0.0, rotation_deg: float = 0.0):
        self.lat0, self.lon0, self.h0 = float(lat0), float(lon0), float(h0)
        self.rotation_deg = float(rotation_deg)
        self._o = np.array(_ecef(self.lat0, self.lon0, self.h0), dtype=float)
        sl, cl = math.sin(math.radians(self.lat0)), math.cos(math.radians(self.lat0))
        so, co = math.sin(math.radians(self.lon0)), math.cos(math.radians(self.lon0))
        self._r = np.array([[-so, co, 0.0],
                            [-sl * co, -sl * so, cl],
                            [cl * co, cl * so, sl]])
        th = math.radians(self.rotation_deg)
        self._c, self._s = math.cos(th), math.sin(th)

    # lat/lon (degrees) -> local x, y (metres)
    def to_local(self, lat, lon):
        lat = np.asarray(lat, dtype=float)
        lon = np.asarray(lon, dtype=float)
        x, y, z = _ecef(lat, lon, np.full(lat.shape, self.h0))
        d = np.stack([x - self._o[0], y - self._o[1], z - self._o[2]])
        e = np.tensordot(self._r[0], d, axes=1)
        n = np.tensordot(self._r[1], d, axes=1)
        gx = e * self._c + n * self._s
        gy = -e * self._s + n * self._c
        return gx, gy

    # local x, y -> lat/lon
    def to_latlon(self, gx, gy):
        gx = np.asarray(gx, dtype=float)
        gy = np.asarray(gy, dtype=float)
        e = gx * self._c - gy * self._s
        n = gx * self._s + gy * self._c
        u = np.zeros_like(e)
        enu = np.stack([e, n, u])
        d = np.tensordot(self._r.T, enu, axes=1)
        lat, lon, _ = _geodetic(d[0] + self._o[0], d[1] + self._o[1], d[2] + self._o[2])
        return lat, lon

    # compass bearing (deg, 0 = North, clockwise) of the local +x axis
    def x_axis_bearing_deg(self) -> float:
        return (90.0 - self.rotation_deg) % 360.0

    def local_to_compass(self, dx, dy):
        """Compass bearing (0 = N, clockwise) of a local displacement vector."""
        dx = np.asarray(dx, dtype=float)
        dy = np.asarray(dy, dtype=float)
        e = dx * self._c - dy * self._s
        n = dx * self._s + dy * self._c
        return np.degrees(np.arctan2(e, n)) % 360.0

    def as_dict(self):
        return {"lat0": self.lat0, "lon0": self.lon0, "h0": self.h0,
                "rotation_deg": self.rotation_deg,
                "convention": "x,y = ENU rotated CCW by rotation_deg about +z; z up, ground = 0"}


def bbox_from_center(lat0, lon0, half_size_m):
    """(south, west, north, east) of a square of +-half_size_m around a point (slightly padded)."""
    dlat = (half_size_m * 1.02) / 111_132.0
    dlon = (half_size_m * 1.02) / (111_320.0 * max(math.cos(math.radians(lat0)), 1e-6))
    return lat0 - dlat, lon0 - dlon, lat0 + dlat, lon0 + dlon


# --------------------------------------------------------------------------------------
# Orientation
# --------------------------------------------------------------------------------------
def dominant_orientation(rings_xy, bin_deg: float = 1.0):
    """Length-weighted dominant edge direction modulo 90 deg.

    Returns (angle_deg in [-45, 45), strength) where strength is the share of total edge
    length within +-5 deg of the peak (1.0 = perfectly gridded city).
    """
    nb = int(round(90.0 / bin_deg))
    hist = np.zeros(nb)
    total = 0.0
    all_ang, all_len = [], []
    for ring in rings_xy:
        r = np.asarray(ring, dtype=float)
        if len(r) < 2:
            continue
        d = np.diff(r, axis=0)
        length = np.hypot(d[:, 0], d[:, 1])
        ang = np.degrees(np.arctan2(d[:, 1], d[:, 0])) % 90.0
        idx = np.floor(ang / bin_deg).astype(int) % nb
        np.add.at(hist, idx, length)
        total += length.sum()
        all_ang.append(ang)
        all_len.append(length)
    if total <= 0:
        return 0.0, 0.0
    k = np.array([1, 2, 3, 2, 1], dtype=float)
    padded = np.concatenate([hist[-2:], hist, hist[:2]])
    smooth = np.convolve(padded, k, mode="valid")
    peak = int(np.argmax(smooth))
    angle = (peak + 0.5) * bin_deg
    # sub-bin refinement: length-weighted circular mean (period 90 deg) within +-3 deg of the peak
    a = np.concatenate(all_ang)
    wgt = np.concatenate(all_len)
    diff = (a - angle + 45.0) % 90.0 - 45.0
    sel = np.abs(diff) <= 3.0
    if sel.any():
        angle = (angle + float(np.average(diff[sel], weights=wgt[sel]))) % 90.0
    win = int(round(5.0 / bin_deg))
    idx = [(peak + i) % nb for i in range(-win, win + 1)]
    strength = float(hist[idx].sum() / total)
    if angle >= 45.0:
        angle -= 90.0
    return float(angle), strength


# --------------------------------------------------------------------------------------
# Polygon utilities
# --------------------------------------------------------------------------------------
def ring_area(ring) -> float:
    r = np.asarray(ring, dtype=float)
    if len(r) < 3:
        return 0.0
    x, y = r[:, 0], r[:, 1]
    return 0.5 * float(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))


def polygon_area(rings) -> float:
    """Area of outer ring minus holes (rings[0] = outer)."""
    if not rings:
        return 0.0
    a = abs(ring_area(rings[0]))
    for h in rings[1:]:
        a -= abs(ring_area(h))
    return max(a, 0.0)


def point_in_ring(x, y, ring) -> bool:
    r = np.asarray(ring, dtype=float)
    inside = False
    n = len(r)
    j = n - 1
    for i in range(n):
        xi, yi = r[i]
        xj, yj = r[j]
        if (yi > y) != (yj > y):
            xint = xi + (y - yi) * (xj - xi) / (yj - yi)
            if x < xint:
                inside = not inside
        j = i
    return inside


def rasterize(polygons, x0, y0, res, nx, ny):
    """Even-odd scanline fill of one or more polygons (each a list of rings) on a grid.

    Cell (row j, col i) covers [x0+i*res, x0+(i+1)*res) x [y0+j*res, y0+(j+1)*res);
    a cell is filled when its centre is inside.
    """
    mask = np.zeros((ny, nx), dtype=bool)
    xc = x0 + (np.arange(nx) + 0.5) * res
    yc = y0 + (np.arange(ny) + 0.5) * res
    for rings in polygons:
        segs = []
        for ring in rings:
            r = np.asarray(ring, dtype=float)
            if len(r) < 3:
                continue
            if not np.allclose(r[0], r[-1]):
                r = np.vstack([r, r[:1]])
            segs.append(np.column_stack([r[:-1], r[1:]]))
        if not segs:
            continue
        e = np.vstack(segs)
        x1, y1, x2, y2 = e[:, 0], e[:, 1], e[:, 2], e[:, 3]
        yy = yc[:, None]
        cross = ((y1 <= yy) & (yy < y2)) | ((y2 <= yy) & (yy < y1))
        with np.errstate(divide="ignore", invalid="ignore"):
            xi = x1 + (yy - y1) * (x2 - x1) / (y2 - y1)
        poly_mask = np.zeros((ny, nx), dtype=bool)
        for j in range(ny):
            xs = np.sort(xi[j, cross[j]])
            for a, b in zip(xs[0::2], xs[1::2]):
                poly_mask[j] |= (xc >= a) & (xc < b)
        mask |= poly_mask
    return mask


def _largest_rectangle(mask):
    """Largest all-True axis-aligned rectangle: (area, r0, c0, r1, c1), r1/c1 exclusive."""
    ny, nx = mask.shape
    heights = [0] * nx
    best = (0, 0, 0, 0, 0)
    for r in range(ny):
        row = mask[r]
        for c in range(nx):
            heights[c] = heights[c] + 1 if row[c] else 0
        stack = []  # (start_col, height)
        for i in range(nx + 1):
            hv = heights[i] if i < nx else 0
            start = i
            while stack and stack[-1][1] > hv:
                idx, ht = stack.pop()
                area = ht * (i - idx)
                if area > best[0]:
                    best = (area, r - ht + 1, idx, r + 1, i)
                start = idx
            if not stack or stack[-1][1] < hv:
                stack.append((start, hv))
    return best


def decompose_mask(mask, max_rects=4, min_coverage=0.9, min_cells=1):
    """Greedy cover of a boolean mask by disjoint largest rectangles."""
    m = mask.copy()
    total = int(m.sum())
    rects, covered = [], 0
    while total and len(rects) < max_rects and covered < min_coverage * total:
        area, r0, c0, r1, c1 = _largest_rectangle(m)
        if area < min_cells:
            break
        rects.append((r0, c0, r1, c1))
        m[r0:r1, c0:c1] = False
        covered += area
    return rects, (covered / total if total else 0.0)


@dataclass
class Box:
    cx: float
    cy: float
    sx: float
    sy: float
    z0: float
    z1: float
    kind: str = "building"
    src_id: str = ""
    material: str = "concrete"

    @property
    def sz(self):
        return self.z1 - self.z0

    @property
    def cz(self):
        return 0.5 * (self.z0 + self.z1)


def footprint_to_rects(polygons, max_boxes=4, min_coverage=0.9, fill_threshold=0.88,
                       res_min=0.5, res_max=4.0, cells_long_side=40):
    """Approximate polygon(s) (local metres) by up to `max_boxes` axis-aligned rectangles.

    Returns (rects, coverage, footprint_area) with rects = [(cx, cy, sx, sy), ...].
    """
    pts = np.vstack([np.asarray(r, dtype=float) for rings in polygons for r in rings])
    xmin, ymin = pts.min(axis=0)
    xmax, ymax = pts.max(axis=0)
    w, h = xmax - xmin, ymax - ymin
    area = sum(polygon_area(rings) for rings in polygons)
    if w <= 0.05 or h <= 0.05 or area <= 0.0:
        return [], 0.0, area
    if len(polygons) == 1 and area / (w * h) >= fill_threshold:
        return [(0.5 * (xmin + xmax), 0.5 * (ymin + ymax), w, h)], area / (w * h), area
    res = min(max(max(w, h) / cells_long_side, res_min), res_max)
    nx = max(1, int(math.ceil(w / res)))
    ny = max(1, int(math.ceil(h / res)))
    mask = rasterize(polygons, xmin, ymin, res, nx, ny)
    if not mask.any():
        return [(0.5 * (xmin + xmax), 0.5 * (ymin + ymax), w, h)], 1.0, area
    rects_idx, cov = decompose_mask(mask, max_rects=max_boxes, min_coverage=min_coverage)
    rects = []
    for r0, c0, r1, c1 in rects_idx:
        bx0 = xmin + c0 * res
        bx1 = min(xmin + c1 * res, xmax)
        by0 = ymin + r0 * res
        by1 = min(ymin + r1 * res, ymax)
        if bx1 - bx0 > 0.05 and by1 - by0 > 0.05:
            rects.append((0.5 * (bx0 + bx1), 0.5 * (by0 + by1), bx1 - bx0, by1 - by0))
    return rects, cov, area


# --------------------------------------------------------------------------------------
# OSM / GeoJSON parsing
# --------------------------------------------------------------------------------------
@dataclass
class Feature:
    fid: str
    kind: str                     # "building" | "vegetation"
    polygons: list                # list of polygons; polygon = [outer_ring, hole, ...]; ring = [(lat, lon), ...]
    tags: dict = field(default_factory=dict)


def _close(ring):
    return len(ring) >= 4 and ring[0] == ring[-1]


def assemble_rings(segments):
    """Join open way segments (lists of (lat, lon)) into closed rings."""
    segs = [list(s) for s in segments if len(s) >= 2]
    rings = []
    while segs:
        cur = segs.pop(0)
        progress = True
        while not _close(cur) and progress:
            progress = False
            for i, s in enumerate(segs):
                if s[0] == cur[-1]:
                    cur = cur + s[1:]
                elif s[-1] == cur[-1]:
                    cur = cur + s[::-1][1:]
                elif s[-1] == cur[0]:
                    cur = s[:-1] + cur
                elif s[0] == cur[0]:
                    cur = s[::-1][:-1] + cur
                else:
                    continue
                segs.pop(i)
                progress = True
                break
        if _close(cur):
            rings.append(cur)
    return rings


def _group_outer_inner(outers, inners):
    polys = [[o] for o in outers]
    for inner in inners:
        lat, lon = inner[0]
        for poly in polys:
            ring = [(p[1], p[0]) for p in poly[0]]
            if point_in_ring(lon, lat, ring):
                poly.append(inner)
                break
    return polys


VEG_RULES = (("natural", "wood"), ("landuse", "forest"), ("natural", "tree_row"), ("natural", "scrub"))


def _classify(tags):
    if "building" in tags:
        return "building"
    for k, v in VEG_RULES:
        if tags.get(k) == v:
            return "vegetation"
    return None


def parse_overpass(data: dict):
    """Parse Overpass JSON produced with `out geom` (ways + multipolygon relations)."""
    feats = []
    for el in data.get("elements", []):
        tags = el.get("tags", {}) or {}
        kind = _classify(tags)
        if kind is None:
            continue
        fid = f"{el['type'][0]}{el['id']}"
        if el["type"] == "way":
            geom = el.get("geometry") or []
            ring = [(g["lat"], g["lon"]) for g in geom if g]
            if tags.get("natural") == "tree_row":
                if len(ring) >= 2:
                    feats.append(Feature(fid, "tree_row", [[ring]], tags))
                continue
            if len(ring) >= 4 and ring[0] == ring[-1]:
                feats.append(Feature(fid, kind, [[ring]], tags))
        elif el["type"] == "relation":
            if tags.get("type") not in ("multipolygon", "building"):
                continue
            outer_segs, inner_segs = [], []
            for m in el.get("members", []):
                if m.get("type") != "way" or not m.get("geometry"):
                    continue
                seg = [(g["lat"], g["lon"]) for g in m["geometry"] if g]
                (inner_segs if m.get("role") == "inner" else outer_segs).append(seg)
            outers = assemble_rings(outer_segs)
            inners = assemble_rings(inner_segs)
            if outers:
                feats.append(Feature(fid, kind, _group_outer_inner(outers, inners), tags))
    return feats


def parse_geojson(data: dict, default_kind="building"):
    """Parse a GeoJSON FeatureCollection of (Multi)Polygons (coordinates in lon, lat)."""
    feats = []
    for i, f in enumerate(data.get("features", [])):
        g = f.get("geometry") or {}
        props = f.get("properties") or {}
        tags = {str(k): ("" if v is None else str(v)) for k, v in props.items()}
        kind = _classify(tags) or default_kind
        polys = []
        if g.get("type") == "Polygon":
            polys = [g["coordinates"]]
        elif g.get("type") == "MultiPolygon":
            polys = g["coordinates"]
        out = []
        for poly in polys:
            rings = [[(float(c[1]), float(c[0])) for c in ring] for ring in poly]
            if rings and len(rings[0]) >= 4:
                out.append(rings)
        if out:
            fid = str(props.get("id", props.get("osm_id", f"g{i}")))
            feats.append(Feature(fid, kind, out, tags))
    return feats


# --------------------------------------------------------------------------------------
# Heights
# --------------------------------------------------------------------------------------
_NUM = re.compile(r"[-+]?\d*\.?\d+")


def parse_length_m(value):
    """Parse OSM length strings: '12', '12.5 m', '40 ft', "40'", "12'6\"". Returns metres or None."""
    if value is None:
        return None
    s = str(value).strip().lower().replace(",", ".").split(";")[0].strip()
    if not s:
        return None
    m = re.match(r"^(\d+(?:\.\d+)?)\s*'\s*(\d+(?:\.\d+)?)\s*(\"|in)?$", s)
    if m:
        return float(m.group(1)) * 0.3048 + float(m.group(2)) * 0.0254
    m = _NUM.match(s)
    if not m:
        return None
    v = float(m.group(0))
    rest = s[m.end():].strip()
    if rest.startswith(("ft", "feet", "'")):
        v *= 0.3048
    elif rest.startswith(("km",)):
        v *= 1000.0
    elif rest and not rest.startswith(("m", "meter", "metre")):
        return None
    return v if math.isfinite(v) else None


def parse_float(value):
    try:
        v = float(str(value).strip().replace(",", ".").split(";")[0])
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


TYPE_HEIGHTS = {
    # small / auxiliary structures
    "garage": 3.0, "garages": 3.0, "shed": 3.0, "hut": 3.0, "cabin": 4.0, "kiosk": 3.0,
    "toilets": 3.0, "service": 4.0, "transformer_tower": 6.0, "container": 2.6,
    # houses
    "house": 7.0, "detached": 7.0, "semidetached_house": 7.0, "bungalow": 4.5, "terrace": 8.0,
    "farm": 7.0, "static_caravan": 3.0, "allotment_house": 3.0,
    # agricultural
    "barn": 8.0, "farm_auxiliary": 6.0, "cowshed": 6.0, "stable": 6.0, "sty": 4.0,
    "greenhouse": 4.0, "silo": 15.0, "storage_tank": 10.0,
    # industrial / large
    "warehouse": 9.0, "industrial": 9.0, "hangar": 12.0, "parking": 9.0,
    # religious / landmark
    "church": 18.0, "cathedral": 30.0, "chapel": 9.0,
}
# Structures that should NOT become radio obstacles (open, underground or not built)
SKIP_BUILDING_VALUES = {"no", "roof", "carport", "construction", "proposed", "ruins", "collapsed",
                        "demolished", "destroyed", "bridge", "entrance", "abandoned", "disused"}


def building_height(tags, default_height=10.0, level_height=3.0, type_heights=None):
    """Return (height_m, min_height_m, source) for an OSM building, or None to skip it."""
    th = TYPE_HEIGHTS if type_heights is None else type_heights
    bval = str(tags.get("building", "yes")).lower()
    if bval in SKIP_BUILDING_VALUES:
        return None
    if tags.get("location") in ("underground", "underwater") or (parse_float(tags.get("layer")) or 0) < 0:
        return None
    src = "height"
    h = parse_length_m(tags.get("height")) or parse_length_m(tags.get("building:height"))
    if h is None:
        lv = parse_float(tags.get("building:levels"))
        if lv is not None and lv > 0:
            roof = parse_length_m(tags.get("roof:height"))
            if roof is None:
                rl = parse_float(tags.get("roof:levels"))
                roof = 0.5 * level_height * rl if rl else 0.0
            h = lv * level_height + roof
            src = "levels"
    if h is None:
        h = th.get(bval, default_height)
        src = "type_default" if bval in th else "default"
    min_h = parse_length_m(tags.get("min_height"))
    if min_h is None:
        ml = parse_float(tags.get("building:min_level"))
        min_h = ml * level_height if ml else 0.0
    h = float(min(max(h, 2.0), 400.0))
    min_h = float(max(0.0, min(min_h, h - 1.0)))
    return h, min_h, src


def classify_material(tags):
    """Coarse material class used for <material> colours (thesis convention:
    grey = concrete, blue tint = glass, semi-transparent green = vegetation)."""
    bval = str(tags.get("building", "")).lower()
    mat = str(tags.get("building:material", tags.get("building:facade:material", ""))).lower()
    if "glass" in mat or bval == "office":
        return "glass"
    if "wood" in mat or bval in ("barn", "shed", "hut", "cabin", "farm_auxiliary", "cowshed", "stable"):
        return "wood"
    if "metal" in mat or bval in ("industrial", "warehouse", "hangar", "silo", "storage_tank"):
        return "metal"
    if "brick" in mat:
        return "brick"
    return "concrete"


# --------------------------------------------------------------------------------------
# Optional raster support (building-height model, DEM)
# --------------------------------------------------------------------------------------
class RasterSampler:
    """Sample a single-band GeoTIFF at WGS84 points.

    Uses rasterio if installed (windowed reads; recommended for city-size rasters),
    otherwise tifffile or Pillow (whole file is loaded). Non-geographic rasters need
    pyproj for the coordinate transform.
    """

    def __init__(self, path, bounds_wgs84=None, epsg=None):
        self.path = path
        self.nodata = None
        self._load(bounds_wgs84, epsg)

    # ---- loading -----------------------------------------------------------------
    def _load(self, bounds, epsg_override):
        try:
            import rasterio  # type: ignore
            from rasterio.windows import from_bounds  # type: ignore
        except ImportError:
            rasterio = None
        if rasterio is not None:
            with rasterio.open(self.path) as ds:
                self.epsg = epsg_override or (ds.crs.to_epsg() if ds.crs else None)
                self._setup_transformer()
                if bounds is not None:
                    xs, ys = self._fwd(np.array([bounds[1], bounds[3], bounds[1], bounds[3]]),
                                       np.array([bounds[0], bounds[0], bounds[2], bounds[2]]))
                    win = from_bounds(min(xs), min(ys), max(xs), max(ys), ds.transform)
                    win = win.round_offsets().round_lengths()
                    arr = ds.read(1, window=win, boundless=True, fill_value=np.nan).astype(float)
                    t = ds.window_transform(win)
                else:
                    arr = ds.read(1).astype(float)
                    t = ds.transform
                self.nodata = ds.nodata
                self.arr = arr
                self.a, self.b, self.c, self.d, self.e, self.f = t.a, t.b, t.c, t.d, t.e, t.f
            self._mask_nodata()
            return
        arr, tags = self._read_plain()
        self.arr = arr.astype(float)
        self._geotransform_from_tags(tags)
        self.epsg = epsg_override or self._epsg_from_tags(tags)
        self._setup_transformer()
        self._mask_nodata()

    def _read_plain(self):
        try:
            import tifffile  # type: ignore
            with tifffile.TiffFile(self.path) as tf:
                page = tf.pages[0]
                arr = page.asarray()
                tags = {t.code: t.value for t in page.tags.values()}
            return np.asarray(arr), tags
        except ImportError:
            pass
        from PIL import Image  # type: ignore
        Image.MAX_IMAGE_PIXELS = None
        im = Image.open(self.path)
        tags = {k: v for k, v in im.tag_v2.items()}
        return np.asarray(im), tags

    def _geotransform_from_tags(self, tags):
        if 34264 in tags:  # ModelTransformationTag
            m = list(tags[34264])
            self.a, self.b, self.c, self.d, self.e, self.f = m[0], m[1], m[3], m[4], m[5], m[7]
        else:
            scale = list(tags[33550])
            tie = list(tags[33922])
            i, j, x0, y0 = tie[0], tie[1], tie[3], tie[4]
            self.a, self.b, self.c = scale[0], 0.0, x0 - i * scale[0]
            self.d, self.e, self.f = 0.0, -scale[1], y0 + j * scale[1]
        keys = self._geokeys(tags)
        if keys.get(1025) == 2:  # PixelIsPoint -> shift half a pixel
            self.c -= 0.5 * self.a
            self.f -= 0.5 * self.e
        nd = tags.get(42113)
        if nd is not None:
            try:
                self.nodata = float(str(nd).strip("\x00 "))
            except ValueError:
                self.nodata = None

    @staticmethod
    def _geokeys(tags):
        g = tags.get(34735)
        if g is None:
            return {}
        g = list(g)
        out = {}
        for k in range(g[3]):
            key, loc, _cnt, val = g[4 + 4 * k: 8 + 4 * k]
            if loc == 0:
                out[key] = val
        return out

    def _epsg_from_tags(self, tags):
        keys = self._geokeys(tags)
        for k in (3072, 2048):
            v = keys.get(k)
            if v and v != 32767:
                return int(v)
        return None

    def _setup_transformer(self):
        if self.epsg in (None, 4326):
            if self.epsg is None:
                print(f"  [raster] {self.path}: CRS unknown, assuming EPSG:4326 (pass --raster-epsg if wrong)")
            self._fwd = lambda lon, lat: (np.asarray(lon, float), np.asarray(lat, float))
            return
        try:
            from pyproj import Transformer  # type: ignore
        except ImportError as exc:
            raise SystemExit(f"Raster {self.path} is in EPSG:{self.epsg}; install pyproj "
                             f"(pip install pyproj) to sample it.") from exc
        tr = Transformer.from_crs("EPSG:4326", f"EPSG:{self.epsg}", always_xy=True)
        self._fwd = lambda lon, lat: tr.transform(np.asarray(lon, float), np.asarray(lat, float))

    def _mask_nodata(self):
        if self.nodata is not None and np.isfinite(self.nodata):
            self.arr[self.arr == self.nodata] = np.nan
        self.arr[self.arr < -1e30] = np.nan

    # ---- sampling ----------------------------------------------------------------
    def sample(self, lat, lon):
        x, y = self._fwd(np.asarray(lon, float), np.asarray(lat, float))
        x = np.asarray(x, float)
        y = np.asarray(y, float)
        det = self.a * self.e - self.b * self.d
        col = (self.e * (x - self.c) - self.b * (y - self.f)) / det
        row = (-self.d * (x - self.c) + self.a * (y - self.f)) / det
        ci = np.floor(col).astype(int)
        ri = np.floor(row).astype(int)
        ok = (ri >= 0) & (ri < self.arr.shape[0]) & (ci >= 0) & (ci < self.arr.shape[1])
        out = np.full(x.shape, np.nan)
        out[ok] = self.arr[ri[ok], ci[ok]]
        return out

    @property
    def pixel_size(self):
        return abs(self.a)
