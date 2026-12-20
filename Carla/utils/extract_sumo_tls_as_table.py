import math
import statistics
import xml.etree.ElementTree as ET
import os
import pandas as pd
from shapely.geometry import LineString, Polygon, Point

class SumoTLS:
    def __init__(self, id, x, y, z, heading, link):
        self.id = id
        self.x = x
        self.y = y
        self.z = z
        self.heading = heading
        self.link = link

class SumoTLSGroup:
    def __init__(self, tl_id, x, y, z):
        # this corresponds to the junction id in SUMO
        self.id = tl_id
        self.x = float(x) if x is not None else 0.0
        self.y = float(y) if y is not None else 0.0
        self.z = float(z) if z is not None else 0.0
        self.traffic_lights = {}
    
    def print_tls_info(self):
        for tls in self.traffic_lights.values():
            print(tls.id, tls.x, tls.y, tls.z, tls.heading)

# ------------------------------
# Helpers for 2D/3D coordinates
# ------------------------------
def parse_point_token(token):
    """Parse 'x,y' or 'x,y,z' -> tuple of floats (2D or 3D). Return None if malformed."""
    parts = token.split(',')
    try:
        if len(parts) == 2:
            x, y = map(float, parts)
            return (x, y)
        elif len(parts) == 3:
            x, y, z = map(float, parts)
            return (x, y, z)
    except Exception:
        return None
    return None

def to_xy(seq):
    """Map list of 2D/3D points to list of (x,y)."""
    return [(p[0], p[1]) for p in seq]

def get_z(pt):
    """Get z from a 2D/3D point; default 0.0 if missing."""
    return pt[2] if isinstance(pt, (list, tuple)) and len(pt) >= 3 else 0.0

def compute_perp_offsets(lane_width, count, idx):
    """
    Given:
      - lane_width: total width of that inLane
      - count: total number of markers to place across this lane
      - idx: zero‐based index (0 .. count-1) for the current marker
    Returns offset_along_normal so that markers run from left edge → right edge.
    If count == 1, returns 0.0 (center).
    """
    if count == 1:
        return 0.0
    span = lane_width
    delta = span / (count * 2.0)
    # center them about 0: from -span/2 to +span/2
    return -span/2 + (2 * idx + 1) * delta

def turn_dir_rank(turn_dir):
    """Sort signal heads left-to-right from the driver's perspective."""
    turn_dir = (turn_dir or '').lower()
    if turn_dir == 'l':
        return 0
    if turn_dir in ('s', 't'):
        return 1
    if turn_dir == 'r':
        return 2
    return 1

def parse_sumo_tls_from_netxml(
    sumo_net_file,
    offset_forward=0.0,
    apply_linkwise_offset=True,
    extend_back=50.0,
    default_lane_width=3.2,
    signal_head_spacing=0.5,
    far_side_cap_m=105.0
):

    tree = ET.parse(sumo_net_file)
    root = tree.getroot()

    # 1) Junction polygons (for type="traffic_light")
    junction_shapes = {}
    junction_xyz = {}  # (x,y,z) if present on the junction element (strings here; converted in SumoTLSGroup)
    for jn in root.iter('junction'):
        if jn.get('type') == 'traffic_light':
            shape_str = jn.get('shape')
            if shape_str:
                coords_raw = []
                for tok in shape_str.strip().split():
                    pt = parse_point_token(tok)
                    if pt is not None:
                        coords_raw.append(pt)
                # Use only (x, y) for Polygon, ignore z if present
                if len(coords_raw) >= 3:
                    junction_shapes[jn.get('id')] = Polygon(to_xy(coords_raw))
            # store x, y, z if provided (SUMO may omit z)
            x = jn.get('x')
            y = jn.get('y')
            z = jn.get('z')  # may be None
            junction_xyz[jn.get('id')] = (x, y, z)

    # 2) Lane shapes & widths
    lane_shape = {}   # laneId -> list of 2D/3D tuples
    lane_width = {}   # laneId -> float
    edge_to = {}      # edgeId -> the junction it ends at
    for edge in root.iter('edge'):
        edge_to[edge.get('id')] = edge.get('to')
        for ln in edge.iter('lane'):
            lid = ln.get('id')
            shp = ln.get('shape')
            if shp:
                pts = []
                for tok in shp.strip().split():
                    pt = parse_point_token(tok)
                    if pt is not None:
                        pts.append(pt)
                if len(pts) >= 2:
                    lane_shape[lid] = pts
            w = ln.get('width')
            lane_width[lid] = float(w) if w is not None else default_lane_width

    # 3) Connections by TLS and linkIndex (this replaces traci.trafficlight.getControlledLinks)
    #    build: tls_links[tls_id][linkIndex] -> list of (inLane, outLane, viaLane, turnDir, connSeq)
    tls_links = {}
    conn_seq = 0
    for conn in root.iter('connection'):
        tls_id = conn.get('tl')
        if not tls_id:
            continue  # not controlled by a traffic light
        link_idx = conn.get('linkIndex')
        if link_idx is None:
            link_idx = "0"

        # from/to lane IDs come as indices; reconstruct lane IDs as "<edge>_<index>"
        from_edge = conn.get('from')
        to_edge   = conn.get('to')
        from_lane_idx = conn.get('fromLane')
        to_lane_idx   = conn.get('toLane')
        via_lane = conn.get('via')  # usually present for internal links
        turn_dir = conn.get('dir')

        if from_edge is None or from_lane_idx is None:
            continue
        in_lane = f"{from_edge}_{from_lane_idx}"
        out_lane = f"{to_edge}_{to_lane_idx}" if (to_edge is not None and to_lane_idx is not None) else None

        tls_links.setdefault(tls_id, {})
        tls_links[tls_id].setdefault(int(link_idx), [])
        tls_links[tls_id][int(link_idx)].append((in_lane, out_lane, via_lane, turn_dir, conn_seq))
        conn_seq += 1

    # 4) Build groups & compute positions
    traffic_light_groups = {}
    in_lane_links_total = {}
    in_lane_offset_index = {}

    # Pre-order links per inLane so right-turn heads land on the driver's right.
    in_lane_links = {}
    for _, linkIndexGroups in tls_links.items():
        for link_idx, triplets in linkIndexGroups.items():
            for inLane, _, _, turn_dir, seq in triplets:
                in_lane_links.setdefault(inLane, []).append(
                    (turn_dir_rank(turn_dir), link_idx, seq)
                )
    for inLane, entries in in_lane_links.items():
        ordered = sorted(entries)
        in_lane_links_total[inLane] = len(ordered)
        for offset_idx, (_, _, seq) in enumerate(ordered):
            in_lane_offset_index[seq] = offset_idx

    for tls_id, linkIndexGroups in tls_links.items():
        # ensure we have a group object
        if tls_id not in traffic_light_groups:
            jx, jy, jz = junction_xyz.get(tls_id, (None, None, None))
            traffic_light_groups[tls_id] = SumoTLSGroup(tls_id, jx, jy, jz)

        for link_idx, triplets in sorted(linkIndexGroups.items()):
            for inLane, outLane, viaLane, _, seq in triplets:
                # a TLS id need not equal its junction id; fall back to the junction the lane ends at
                junction_poly = junction_shapes.get(tls_id) or junction_shapes.get(edge_to.get(inLane.rsplit('_', 1)[0]))
                shape_pts = lane_shape.get(inLane)
                if not shape_pts or len(shape_pts) < 2:
                    # cannot compute heading or intersection
                    continue

                # Use XY for geometry, keep Z from the lane end if present
                shape_xy = to_xy(shape_pts)
                (x1, y1) = shape_xy[-2]
                (x2, y2) = shape_xy[-1]
                end_z = get_z(shape_pts[-1])  # Z from lane end if available

                # last segment heading points "into" the junction
                heading = math.atan2(y1 - y2, x1 - x2)
                tx, ty = math.cos(heading), math.sin(heading)  # tangent (toward lane end)
                nx, ny = -ty, tx                               # left-hand normal

                # extend backwards from lane end (reverse of travel) in XY
                reversed_extension = (x2 - extend_back * tx, y2 - extend_back * ty)

                # IMPORTANT: build a proper XY list for Shapely
                extended_coords_xy = list(shape_xy) + [reversed_extension]
                extended_line = LineString(extended_coords_xy)
                if junction_poly is not None and junction_poly.contains(Point(reversed_extension)):
                    # the look-ahead ends inside a junction wider than it; reach across the whole outline
                    bx0, by0, bx1, by1 = junction_poly.bounds
                    reach = extend_back + math.hypot(bx1 - bx0, by1 - by0)
                    extended_line = LineString(list(shape_xy) + [(x2 - reach * tx, y2 - reach * ty)])

                # intersect with junction polygon (if any)
                inter_points = []
                if junction_poly:
                    inter = extended_line.intersection(junction_poly)
                    if isinstance(inter, Point):
                        inter_points = [(inter.x, inter.y)]
                    elif inter.geom_type == 'MultiPoint':
                        inter_points = [(p.x, p.y) for p in inter.geoms]
                    elif inter.geom_type == 'LineString':
                        inter_points = list(inter.coords)

                junction_shift_x = 0.0
                junction_shift_y = 0.0
                stop_to_entry = 0.0

                # Build the signal-head group at the incoming-side junction boundary,
                # then shift the whole group to the opposite side of the junction.
                if inter_points:
                    end_pt = Point(shape_xy[-1])
                    entry_pt = min(inter_points, key=lambda p: Point(p).distance(end_pt))
                    exit_pt = max(inter_points, key=lambda p: Point(p).distance(end_pt))
                    base_x, base_y = entry_pt
                    junction_shift_x = exit_pt[0] - entry_pt[0]
                    junction_shift_y = exit_pt[1] - entry_pt[1]
                    stop_to_entry = Point(entry_pt).distance(end_pt)
                    base_z = end_z  # no z from intersection; keep lane end Z
                else:
                    base_x, base_y = x2, y2
                    base_z = end_z

                # If lane had no Z, fall back to junction Z; if missing, 0.0
                if base_z == 0.0:
                    base_z = traffic_light_groups[tls_id].z if traffic_light_groups[tls_id].z is not None else 0.0

                # Cluster multiple signal heads from the same inLane next to each other.
                L = in_lane_links_total.get(inLane, 1)
                i = in_lane_offset_index.get(seq, 0)
                cluster_width = signal_head_spacing * max(L - 1, 0)
                d_perp = (i * signal_head_spacing) - (cluster_width / 2.0) if apply_linkwise_offset else 0.0

                # forward offset along the tangent
                bx = offset_forward * tx
                by = -offset_forward * ty

                px = base_x + junction_shift_x + bx + d_perp * nx
                py = base_y + junction_shift_y + by + d_perp * ny
                pz = base_z  # keep Z constant (no vertical offset)

                head = SumoTLS(link_idx, px, py, pz, heading, (inLane, outLane, viaLane))
                head.shift, head.stop_to_entry = (junction_shift_x, junction_shift_y), stop_to_entry
                traffic_light_groups[tls_id].traffic_lights.setdefault(link_idx, []).append(head)

    _cap_far_side(traffic_light_groups, far_side_cap_m)
    return traffic_light_groups, junction_shapes


def _cap_far_side(traffic_light_groups, cap_m):
    """Pull an approach's heads back to `cap_m` past its stop line when the far side is further."""
    by_approach = {}
    for tls_id, group in traffic_light_groups.items():
        for heads in group.traffic_lights.values():
            for h in heads:
                by_approach.setdefault((tls_id, h.link[0].rsplit('_', 1)[0]), []).append(h)
    for heads in by_approach.values():
        if statistics.median(h.stop_to_entry + math.hypot(*h.shift) for h in heads) <= cap_m:
            continue
        for h in heads:
            k = 1.0 - max(cap_m - h.stop_to_entry, 0.0) / max(math.hypot(*h.shift), 1e-9)
            h.x -= h.shift[0] * k
            h.y -= h.shift[1] * k


TABLE_COLUMNS = ['junction_id', 'link_id', 'x', 'y', 'z', 'heading']
# Bump when a generated table would change for the same net: cached tables are then
# regenerated (run_cosim.resolve_tl_table) and maps re-placed.
GENERATOR_VERSION = "gantry-2"


def tls_groups_to_df(traffic_light_groups):
    data = []
    gantry = False
    for junction_id, group in traffic_light_groups.items():
        for link_id, link in group.traffic_lights.items():
            for tls in link:
                row = {
                    'junction_id': junction_id,
                    'link_id': link_id,
                    'x': tls.x,
                    'y': tls.y,
                    'z': tls.z,
                    'heading': tls.heading,
                }
                if hasattr(tls, 'approach_id'):
                    row['approach_id'] = tls.approach_id
                    gantry = True
                data.append(row)
    # approach_id goes last: the C++ sync reads the first six columns by position.
    return pd.DataFrame(data, columns=TABLE_COLUMNS + (['approach_id'] if gantry else []))


def generate_table(net_file, out_csv, offset_forward=0.0, apply_linkwise_offset=True,
                   extend_back=50.0, default_lane_width=3.2, gantry=True,
                   far_side_cap_m=105.0, paved=None):
    """Parse the SUMO net and write a traffic_light_table.csv to `out_csv`; returns
    out_csv. Pure-XML parse (ElementTree) - needs pandas/shapely but NOT SUMO
    installed. This is what run_cosim calls to derive the table from the net when
    no CSV is committed.

    With `gantry`, heads sit on one mast arm per approach (tl_gantry.py) and the
    arms are written to tl_gantry.gantry_table_path(out_csv) for the placer.
    `paved` is the map's RoadRunner GeoJSON, if it has one: posts keep off its junctions."""
    import tl_gantry
    groups, _ = parse_sumo_tls_from_netxml(
        net_file, offset_forward=offset_forward,
        apply_linkwise_offset=apply_linkwise_offset,
        extend_back=extend_back, default_lane_width=default_lane_width,
        far_side_cap_m=far_side_cap_m)
    out_dir = os.path.dirname(os.path.abspath(out_csv))
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
    gantry_csv = tl_gantry.gantry_table_path(out_csv)
    if gantry:
        tl_gantry.write_gantry_table(tl_gantry.apply(groups, net_file, paved=paved), gantry_csv)
    elif os.path.isfile(gantry_csv):
        # A stale gantry table would make the placer build arms for heads it no longer moved.
        os.remove(gantry_csv)
    tls_groups_to_df(groups).to_csv(out_csv, index=False)
    return out_csv


def main():
    import argparse
    ap = argparse.ArgumentParser(
        description="Generate traffic_light_table.csv from a SUMO .net.xml.")
    ap.add_argument("--net-file", required=True, help="SUMO .net.xml")
    ap.add_argument("--out", required=True, help="output traffic_light_table.csv path")
    ap.add_argument("--offset-forward", type=float, default=0.0)
    ap.add_argument("--extend-back", type=float, default=50.0)
    ap.add_argument("--default-lane-width", type=float, default=3.2)
    ap.add_argument("--no-linkwise-offset", action="store_true")
    ap.add_argument("--no-gantry", action="store_true",
                    help="leave heads where the net puts them; no mast arms")
    ap.add_argument("--far-side-cap", type=float, default=105.0,
                    help="metres past the stop line beyond which far-side heads are pulled back")
    ap.add_argument("--paved", help="the map's RoadRunner GeoJSON; posts keep off its junctions")
    args = ap.parse_args()
    out = generate_table(args.net_file, args.out,
                         offset_forward=args.offset_forward,
                         apply_linkwise_offset=not args.no_linkwise_offset,
                         extend_back=args.extend_back,
                         default_lane_width=args.default_lane_width,
                         gantry=not args.no_gantry,
                         far_side_cap_m=args.far_side_cap,
                         paved=args.paved)
    print(f"[gen-tls] wrote {out}")


if __name__ == "__main__":
    main()
