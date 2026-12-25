"""
tl_gantry.py - one single-post signal mast arm (gantry) per signalized approach.

An approach is a signalized junction plus one incoming SUMO edge. Its heads are the
ones extract_sumo_tls_as_table.py places, so every head hangs from exactly one arm.

  * facing: each head faces back up its lane, along the lane's last
    `heading_span_m` (a short kink at the lane end does not turn it)
  * arm: perpendicular to the approach, at the median depth of its heads; heads
    slide along the approach onto it, keeping their position across the road
  * post: on the driver's right, at the first point clear of every SUMO lane and
    junction outline within `post_reach_m` of the last head; else the arm moves
    forward 0.5 m at a time up to `max_forward_m`; else the nearest right curb
    within `max_search_m`; else the nearer clear spot on either side within twice
    that; else it floats `float_offset_m` out. On a map with a RoadRunner GeoJSON
    (`paved`), its junction areas count as road too.

apply() edits the parsed heads in place (position, facing, approach id) and returns
the gantry rows. Coordinates are SUMO (x east, y north, metres).

Check a net (summary, flagged approaches):
  python tl_gantry.py --net roosevelt.net.xml
"""
import argparse
import csv
import math
import os
import statistics
import sys
import xml.etree.ElementTree as ET

from shapely.geometry import LineString, Point, Polygon
from shapely.strtree import STRtree

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

DEFAULTS = dict(step_m=0.25, clear_m=0.5, min_post_gap_m=0.75, post_reach_m=6.0, max_forward_m=3.0,
                max_search_m=20.0, float_offset_m=1.5, arm_overhang_m=0.45, max_arm_m=15.0,
                merge_deg=10.0, merge_gap_m=15.0, heading_span_m=10.0)

GANTRY_COLUMNS = ["approach_id", "junction_id", "post_x", "post_y", "arm_end_x", "arm_end_y", "z",
                  "heading_deg", "arm_len_m", "post_mode", "flags"]


def gantry_table_path(tl_table):
    """Where the gantry table for a traffic-light table lives: beside it, same stem."""
    return os.path.splitext(tl_table)[0] + "_gantry.csv"


def _pts(shape):
    return [tuple(map(float, p.split(",")[:2])) for p in shape.split()]


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _point_back(shape, dist):
    """Point `dist` metres back from the end of a polyline (its start if shorter)."""
    left = dist
    for (xa, ya), (xb, yb) in zip(shape[-2::-1], shape[::-1]):
        seg = math.hypot(xb - xa, yb - ya)
        if seg >= left:
            f = left / seg
            return xb - (xb - xa) * f, yb - (yb - ya) * f
        left -= seg
    return shape[0]


def lane_facing(shape, span_m):
    """Heading (radians) pointing back up a lane from its end: the way its head faces."""
    bx, by = _point_back(shape, span_m)
    return math.atan2(by - shape[-1][1], bx - shape[-1][0])


def paved_junctions(geojson, location):
    """RoadRunner GeoJSON junction areas, in the SUMO frame of the net whose <location> is given.
    Empty, with a warning, when the net has no projection or pyproj is missing."""
    import json
    import re
    proj = (location.get("projParameter") if location is not None else None) or "!"
    if proj == "!":
        print(f"[gantry] {geojson}: the net has no projection; its junction areas are not used.")
        return []
    try:
        from pyproj import Transformer
    except ImportError:
        print(f"[gantry] pyproj not installed; {geojson} junction areas are not used.")
        return []
    # vertical datum terms need grid files and do not move x/y
    proj = re.sub(r"\+(geoidgrids|geoid_crs|vunits)=\S+", "", proj)
    to_net = Transformer.from_crs("EPSG:4326", proj, always_xy=True)
    ox, oy = map(float, location.get("netOffset", "0,0").split(","))

    def ring(coords):
        return [(x + ox, y + oy) for x, y in (to_net.transform(c[0], c[1]) for c in coords)]

    with open(geojson, encoding="utf-8") as f:
        features = json.load(f)["features"]
    polys = []
    for feat in features:
        geom = feat.get("geometry") or {}
        if feat.get("properties", {}).get("Type") != "Junction" or geom.get("type") not in ("Polygon", "MultiPolygon"):
            continue
        for poly in ([geom["coordinates"]] if geom["type"] == "Polygon" else geom["coordinates"]):
            if len(poly[0]) >= 3:
                polys.append(Polygon(ring(poly[0]), [ring(h) for h in poly[1:] if len(h) >= 3]).buffer(0))
    return polys


def load_net(net_file, paved=None):
    """Lane table and road footprint (lanes widened to their width + junction outlines,
    plus the RoadRunner junction areas of `paved`, a GeoJSON, when given)."""
    root = ET.parse(net_file).getroot()
    lanes, road = {}, []
    for e in root.iter("edge"):
        internal = e.get("function") == "internal"
        for ln in e.iter("lane"):
            shp = _pts(ln.get("shape"))
            width = float(ln.get("width", 3.2))
            lanes[ln.get("id")] = dict(shape=shp, width=width, edge=e.get("id"))
            # Pedestrian-only lanes are sidewalk; a post may stand on them.
            if internal or len(shp) < 2 or ln.get("allow") == "pedestrian":
                continue
            road.append(LineString(shp).buffer(width / 2, cap_style=2))
    for j in root.iter("junction"):
        if j.get("type") != "internal" and j.get("shape"):
            p = _pts(j.get("shape"))
            if len(p) >= 3:
                road.append(Polygon(p).buffer(0))
    if paved:
        road.extend(paved_junctions(paved, root.find("location")))
    return lanes, road


class Road:
    def __init__(self, polys):
        self.polys = polys
        self.tree = STRtree(polys)

    def clear(self, x, y, r):
        disk = Point(x, y).buffer(r)
        return not any(self.polys[i].intersects(disk) for i in self.tree.query(disk))


def group_approaches(groups, lanes, p):
    """{approach_id: dict(junction_id, edges, heads, heading)}; heads = [(link_id, SumoTLS, facing)]."""
    raw = {}
    for jid in sorted(groups):
        for link_id, heads in sorted(groups[jid].traffic_lights.items()):
            for h in heads:
                lane = lanes[h.link[0]]
                facing = lane_facing(lane["shape"], p["heading_span_m"])
                raw.setdefault((jid, lane["edge"]), []).append((link_id, h, facing))

    def heading(heads):
        # Driving direction: opposite of the heads' mean facing.
        dirs = [f + math.pi for _, _, f in heads]
        return math.atan2(sum(map(math.sin, dirs)), sum(map(math.cos, dirs)))

    # Merge edges of one junction that arrive the same way side by side (split edges).
    keys = sorted(raw)
    parent = {k: k for k in keys}

    def find(k):
        while parent[k] != k:
            k = parent[k]
        return k

    for i, a in enumerate(keys):
        for b in keys[i + 1:]:
            if a[0] != b[0]:
                continue
            if abs(_wrap(heading(raw[a]) - heading(raw[b]))) > math.radians(p["merge_deg"]):
                continue
            gap = min(math.hypot(ha.x - hb.x, ha.y - hb.y) for _, ha, _ in raw[a] for _, hb, _ in raw[b])
            if gap <= p["merge_gap_m"]:
                parent[find(b)] = find(a)

    out = {}
    for k in keys:
        root = find(k)
        aid = f"{root[0]}|{root[1]}"
        ap = out.setdefault(aid, dict(junction_id=root[0], edges=[], heads=[]))
        ap["edges"].append(k[1])
        ap["heads"].extend(raw[k])
    for ap in out.values():
        ap["heading"] = heading(ap["heads"])
    return out


def layout_approach(ap, road, p):
    th = ap["heading"]
    d = (math.cos(th), math.sin(th))
    r = (d[1], -d[0])  # driver's right
    along = [h.x * d[0] + h.y * d[1] for _, h, _ in ap["heads"]]
    across = [h.x * r[0] + h.y * r[1] for _, h, _ in ap["heads"]]
    depth = statistics.median(along)

    def xy(a, c):
        return (a * d[0] + c * r[0], a * d[1] + c * r[1])

    right, left = max(across), min(across)

    def search(dep, reach):
        # First clear spot walking right from the last head, within `reach` metres.
        k = 0
        while k * p["step_m"] <= reach:
            c = right + p["min_post_gap_m"] + k * p["step_m"]
            if road.clear(*xy(dep, c), p["clear_m"]):
                return c
            k += 1
        return None

    base, post_c, mode, f = depth, None, "curb", 0.0
    while post_c is None and f <= p["max_forward_m"] + 1e-9:
        post_c = search(base + f, p["post_reach_m"])
        if post_c is not None:
            depth = base + f
        f += 0.5
    if post_c is None:
        depth, post_c = base, search(base, p["max_search_m"])
    arm_end_c = left - p["arm_overhang_m"]
    if post_c is None:
        # nearer clear spot on either side, twice as far out; a left post reaches back over the heads
        found = []
        for sgn, edge in ((1, right), (-1, left)):
            k = 0
            while k * p["step_m"] <= 2 * p["max_search_m"]:
                c = edge + sgn * (p["min_post_gap_m"] + k * p["step_m"])
                if road.clear(*xy(base, c), p["clear_m"]):
                    found.append((k, sgn, c))
                    break
                k += 1
        if found:
            _, sgn, post_c = min(found)
            if sgn < 0:
                mode, arm_end_c = "curb_left", right + p["arm_overhang_m"]
    if post_c is None:
        post_c, mode = right + p["float_offset_m"], "floating"
    arm_len = abs(post_c - arm_end_c)
    flags = []
    if mode == "floating":
        flags.append("no_curb_within_search")
    if arm_len > p["max_arm_m"]:
        flags.append("arm_over_max")
    ap.update(
        heading_deg=math.degrees(th), depth_spread_m=max(along) - min(along), forward_m=depth - base,
        post=xy(depth, post_c), arm_end=xy(depth, arm_end_c), arm_len_m=arm_len,
        post_offset_m=post_c - right, post_mode=mode, flags=flags,
        z=statistics.median(h.z for _, h, _ in ap["heads"]),
        snapped=[xy(depth, c) for c in across],
        n_lanes=len({h.link[0] for _, h, _ in ap["heads"]}))
    return ap


def layout(groups, net_file, paved=None, **overrides):
    """Approaches with their gantry, from already-parsed heads. Heads are not modified."""
    p = dict(DEFAULTS, **overrides)
    lanes, polys = load_net(net_file, paved)
    road = Road(polys)
    aps = group_approaches(groups, lanes, p)
    for ap in aps.values():
        layout_approach(ap, road, p)
    return aps, road, lanes


def apply(groups, net_file, paved=None, **overrides):
    """Move each parsed head onto its approach's arm, face it along its lane, tag its
    approach; return the gantry rows (GANTRY_COLUMNS)."""
    aps, _, _ = layout(groups, net_file, paved, **overrides)
    rows = []
    for aid in sorted(aps):
        ap = aps[aid]
        for (_, h, facing), (sx, sy) in zip(ap["heads"], ap["snapped"]):
            h.x, h.y, h.heading, h.approach_id = sx, sy, facing, aid
        rows.append(dict(approach_id=aid, junction_id=ap["junction_id"],
                         post_x=round(ap["post"][0], 3), post_y=round(ap["post"][1], 3),
                         arm_end_x=round(ap["arm_end"][0], 3), arm_end_y=round(ap["arm_end"][1], 3),
                         z=round(ap["z"], 3), heading_deg=round(ap["heading_deg"], 3),
                         arm_len_m=round(ap["arm_len_m"], 2), post_mode=ap["post_mode"],
                         flags=" ".join(ap["flags"])))
    return rows


def write_gantry_table(rows, path):
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=GANTRY_COLUMNS)
        w.writeheader()
        w.writerows(rows)
    return path


def summary(aps):
    vals = list(aps.values())
    lens = sorted(a["arm_len_m"] for a in vals)
    return dict(approaches=len(vals), heads=sum(len(a["heads"]) for a in vals),
                curb=sum(a["post_mode"] == "curb" for a in vals),
                moved_forward=sum(a["forward_m"] > 0 for a in vals),
                floating=sum(a["post_mode"] == "floating" for a in vals),
                arm_over_max=sum("arm_over_max" in a["flags"] for a in vals),
                arm_len_p50=round(lens[len(lens) // 2], 2), arm_len_max=round(lens[-1], 2))


def build(net_file, paved=None, **overrides):
    """Parse the net and lay out every gantry, for review; heads keep their FIXS positions."""
    from extract_sumo_tls_as_table import parse_sumo_tls_from_netxml
    groups, junction_shapes = parse_sumo_tls_from_netxml(net_file)
    aps, road, lanes = layout(groups, net_file, paved, **overrides)
    return aps, road, lanes, junction_shapes


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--net", required=True, help="SUMO .net.xml")
    ap.add_argument("--out", default=None, help="also write the gantry table here")
    ap.add_argument("--paved", default=None, help="the map's RoadRunner GeoJSON; posts keep off its junctions")
    args = ap.parse_args()
    aps, _, _, _ = build(args.net, args.paved)
    print(f"[gantry] {summary(aps)}")
    for aid in sorted(aps):
        a = aps[aid]
        if a["flags"]:
            print(f"[gantry] {aid}: {' '.join(a['flags'])} (arm {a['arm_len_m']:.1f} m)")
    if args.out:
        from extract_sumo_tls_as_table import parse_sumo_tls_from_netxml
        groups, _ = parse_sumo_tls_from_netxml(args.net)
        print("[gantry] wrote", write_gantry_table(apply(groups, args.net, args.paved), args.out))


if __name__ == "__main__":
    main()
