"""
gui/xodr.py - read an OpenDRIVE (.xodr) map into drawable road geometry. No toolkit.

What the map view draws: one polygon per lane per lane section (with its lane type),
road-mark polylines (solid, or broken already cut into dashes), crosswalk outlines,
and the geoReference that places it all on the earth. Coordinates stay in the file's
inertial frame (metres); to_lonlat() converts when the file is geo-referenced.

Covers what map exporters write: line, arc, spiral, poly3 and paramPoly3 reference
lines, laneOffset, lane sections, lane width polynomials and roadMark types.
Elevation, superelevation and lane height are ignored: the view is 2D.
"""
import math
import xml.etree.ElementTree as ET

import numpy as np

DS = 1.0                         # reference-line sampling step, metres
DASH, GAP = 3.0, 9.0             # broken road mark pattern, metres
DRAWN_TYPES = frozenset((
    "driving", "bidirectional", "onRamp", "offRamp", "entry", "exit", "connectingRamp",
    "parking", "shoulder", "border", "median", "sidewalk", "walking", "biking", "bike",
    "restricted", "curb", "stop", "slipLane"))


class XodrError(Exception):
    pass


class XodrMap:
    """lanes: [(type, Nx2)], marks: [(color, Nx2)] (dashes already split),
    crosswalks: [Nx2], geo: proj string or None, offset: (x, y, hdg) or None."""

    def __init__(self, path, lanes, marks, crosswalks, geo, offset, roads):
        self.path = path
        self.lanes = lanes
        self.marks = marks
        self.crosswalks = crosswalks
        self.geo = geo
        self.offset = offset
        self.roads = roads

    def bounds(self):
        """(xmin, ymin, xmax, ymax) of the lane polygons."""
        if not self.lanes:
            return (0.0, 0.0, 1.0, 1.0)
        allp = np.vstack([p for _t, p in self.lanes])
        lo, hi = allp.min(axis=0), allp.max(axis=0)
        return (float(lo[0]), float(lo[1]), float(hi[0]), float(hi[1]))

    def georeferenced(self):
        return bool(self.geo)

    def to_lonlat(self, xy):
        """Nx2 file coordinates -> Nx2 (lon, lat). Needs pyproj and a geoReference."""
        if not self.geo:
            raise XodrError("this map has no geoReference")
        from pyproj import Transformer
        a = np.asarray(xy, dtype=float).reshape(-1, 2)
        if self.offset is not None:
            ox, oy, oh = self.offset
            c, s = math.cos(oh), math.sin(oh)
            a = np.column_stack([a[:, 0] * c - a[:, 1] * s + ox, a[:, 0] * s + a[:, 1] * c + oy])
        tr = Transformer.from_crs(self.geo, "EPSG:4326", always_xy=True)
        lon, lat = tr.transform(a[:, 0], a[:, 1])
        return np.column_stack([lon, lat])


# ---------------------------------------------------------------- reference line
def reference_line(planview, ds=DS):
    """Sample a road's planView: arrays s, x, y, hdg."""
    S, X, Y, H = [], [], [], []
    for g in planview.findall("geometry"):
        s0, x0, y0, h0, length = (float(g.get(k)) for k in ("s", "x", "y", "hdg", "length"))
        if length <= 0 or not len(g):
            continue
        n = max(2, int(math.ceil(length / ds)) + 1)
        d = np.linspace(0.0, length, n)
        kind = g[0]
        if kind.tag == "line":
            h = np.full(n, h0)
            x, y = x0 + d * math.cos(h0), y0 + d * math.sin(h0)
        elif kind.tag == "arc":
            k = float(kind.get("curvature"))
            h = h0 + k * d
            if abs(k) < 1e-12:
                x, y = x0 + d * math.cos(h0), y0 + d * math.sin(h0)
            else:
                x = x0 + (np.sin(h) - math.sin(h0)) / k
                y = y0 - (np.cos(h) - math.cos(h0)) / k
        elif kind.tag == "spiral":
            c0, c1 = float(kind.get("curvStart")), float(kind.get("curvEnd"))
            h = h0 + c0 * d + 0.5 * (c1 - c0) / length * d ** 2
            x, y = _integrate(x0, y0, h0, d, h)
        elif kind.tag == "poly3":
            a, b, c, e = (float(kind.get(k)) for k in ("a", "b", "c", "d"))
            # u is sampled to the geometry's length; good where the curve stays close to its chord
            u = d
            v = a + b * u + c * u ** 2 + e * u ** 3
            dv = b + 2 * c * u + 3 * e * u ** 2
            x, y = _local(x0, y0, h0, u, v)
            h = h0 + np.arctan(dv)
        elif kind.tag == "paramPoly3":
            co = {k: float(kind.get(k, 0.0)) for k in
                  ("aU", "bU", "cU", "dU", "aV", "bV", "cV", "dV")}
            p = d / length if kind.get("pRange", "normalized") == "normalized" else d
            u = co["aU"] + co["bU"] * p + co["cU"] * p ** 2 + co["dU"] * p ** 3
            v = co["aV"] + co["bV"] * p + co["cV"] * p ** 2 + co["dV"] * p ** 3
            du = co["bU"] + 2 * co["cU"] * p + 3 * co["dU"] * p ** 2
            dv = co["bV"] + 2 * co["cV"] * p + 3 * co["dV"] * p ** 2
            x, y = _local(x0, y0, h0, u, v)
            h = h0 + np.arctan2(dv, du)
        else:
            continue
        S.append(s0 + d)
        X.append(x)
        Y.append(y)
        H.append(h)
    if not S:
        return (np.zeros(0),) * 4
    return np.concatenate(S), np.concatenate(X), np.concatenate(Y), np.concatenate(H)


def _local(x0, y0, h0, u, v):
    c, s = math.cos(h0), math.sin(h0)
    return x0 + u * c - v * s, y0 + u * s + v * c


def _integrate(x0, y0, h0, d, h):
    dd = np.diff(d, prepend=0.0)
    hm = np.concatenate([[h0], (h[1:] + h[:-1]) / 2])
    return x0 + np.cumsum(dd * np.cos(hm)), y0 + np.cumsum(dd * np.sin(hm))


def cubic(records, s):
    """Piecewise cubic at s; records = sorted [(start, a, b, c, d)], each relative to its start."""
    out = np.zeros_like(s, dtype=float)
    if not records:
        return out
    starts = np.array([r[0] for r in records])
    idx = np.clip(np.searchsorted(starts, s, side="right") - 1, 0, len(records) - 1)
    for i, (s0, a, b, c, d) in enumerate(records):
        m = idx == i
        ds = s[m] - s0
        out[m] = a + b * ds + c * ds ** 2 + d * ds ** 3
    return out


def _records(elems, skey):
    return sorted((float(e.get(skey, 0.0)), float(e.get("a", 0.0)), float(e.get("b", 0.0)),
                   float(e.get("c", 0.0)), float(e.get("d", 0.0))) for e in elems)


# ---------------------------------------------------------------- road marks
def _mark_color(rm):
    return "yellow" if (rm.get("color") or "standard").lower() == "yellow" else "white"


def _marks(rm_elems, sec_s0, ss, pts, out):
    """Road marks of one lane edge; each roadMark applies from its sOffset to the next."""
    if len(pts) < 2:
        return
    rms = sorted(rm_elems, key=lambda e: float(e.get("sOffset", 0.0)))
    for i, rm in enumerate(rms):
        kind = (rm.get("type") or "none").lower()
        if kind in ("none", ""):
            continue
        a = sec_s0 + float(rm.get("sOffset", 0.0))
        b = sec_s0 + float(rms[i + 1].get("sOffset", 0.0)) if i + 1 < len(rms) else math.inf
        m = (ss >= a - 1e-6) & (ss <= b + 1e-6)
        if m.sum() < 2:
            continue
        col = _mark_color(rm)
        seg_s, seg_p = ss[m], pts[m]
        if "broken" in kind:
            on = ((seg_s - a) % (DASH + GAP)) < DASH
            run = []
            for p, o in zip(seg_p, on):
                if o:
                    run.append(p)
                    continue
                if len(run) > 1:
                    out.append((col, np.array(run)))
                run = []
            if len(run) > 1:
                out.append((col, np.array(run)))
        else:
            out.append((col, seg_p))


# ---------------------------------------------------------------- reading
def load(path, ds=DS):
    """Read `path` into an XodrMap."""
    try:
        root = ET.parse(path).getroot()
    except (OSError, ET.ParseError) as exc:
        raise XodrError(f"cannot read {path}: {exc}")
    if root.tag != "OpenDRIVE":
        raise XodrError(f"{path} is not an OpenDRIVE file")
    header = root.find("header")
    geo_el = header.find("geoReference") if header is not None else None
    geo = (geo_el.text or "").strip() if geo_el is not None else ""
    off_el = header.find("offset") if header is not None else None
    offset = None
    if off_el is not None:
        offset = (float(off_el.get("x", 0)), float(off_el.get("y", 0)), float(off_el.get("hdg", 0)))
    lanes, marks, cross = [], [], []
    roads = 0
    for road in root.findall("road"):
        pv = road.find("planView")
        if pv is None:
            continue
        s, x, y, h = reference_line(pv, ds)
        if len(s) < 2:
            continue
        roads += 1
        lanes_el = road.find("lanes")
        if lanes_el is None:
            continue
        off = cubic(_records(lanes_el.findall("laneOffset"), "s"), s)
        secs = lanes_el.findall("laneSection")
        sec_s = [float(sec.get("s", 0.0)) for sec in secs] + [math.inf]
        nx, ny = -np.sin(h), np.cos(h)
        for si, sec in enumerate(secs):
            m = (s >= sec_s[si] - 1e-6) & (s <= sec_s[si + 1] + 1e-6)
            if m.sum() < 2:
                continue
            ss, so = s[m], off[m]
            xm, ym, nxm, nym = x[m], y[m], nx[m], ny[m]

            def at(t):
                return np.column_stack([xm + nxm * t, ym + nym * t])

            center = sec.find("center/lane")
            if center is not None:
                _marks(center.findall("roadMark"), sec_s[si], ss, at(so), marks)
            for side, sign in (("left", 1.0), ("right", -1.0)):
                grp = sec.find(side)
                if grp is None:
                    continue
                inner = so.copy()
                for ln in sorted(grp.findall("lane"), key=lambda l: abs(int(l.get("id")))):
                    w = cubic(_records(ln.findall("width"), "sOffset"), ss - sec_s[si])
                    outer = inner + sign * w
                    typ = ln.get("type") or "none"
                    if typ in DRAWN_TYPES and float(np.nanmax(np.abs(w))) > 0.05:
                        lanes.append((typ, np.vstack([at(inner), at(outer)[::-1]])))
                    _marks(ln.findall("roadMark"), sec_s[si], ss, at(outer), marks)
                    inner = outer
        for obj in road.findall("objects/object"):
            if (obj.get("type") or "").lower() != "crosswalk":
                continue
            corners = obj.findall(".//cornerLocal")
            if len(corners) < 3:
                continue
            os_ = float(obj.get("s", 0.0))
            ot = float(obj.get("t", 0.0))
            i = min(int(np.searchsorted(s, os_)), len(s) - 1)
            bx, by = x[i] + nx[i] * ot, y[i] + ny[i] * ot
            hh = h[i] + float(obj.get("hdg", 0.0))
            u = np.array([float(c.get("u", 0)) for c in corners])
            v = np.array([float(c.get("v", 0)) for c in corners])
            cross.append(np.column_stack([bx + u * math.cos(hh) - v * math.sin(hh),
                                          by + u * math.sin(hh) + v * math.cos(hh)]))
    return XodrMap(path, lanes, marks, cross, geo or None, offset, roads)
