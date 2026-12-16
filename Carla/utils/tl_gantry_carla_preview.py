"""
tl_gantry_carla_preview.py - draw tl_gantry.py's layout into a running CARLA map and
photograph it, without touching the map.

Posts and arms are CARLA debug lines (persistent until the map reloads). Each head's
new spot on the arm is a cyan box with a red line from the head CARLA has today.
Arm height comes from the real heads' light boxes; post feet from a ground ray.
On a map with no heads placed, heads are drawn at --head-lift above the lane and the
--offset transform is checked against CARLA's lane centres instead.

Examples:
  python tl_gantry_carla_preview.py --net roosevelt.net.xml --out-dir out --junctions all
  python tl_gantry_carla_preview.py --net Irvine.net.xml --out-dir out --junctions 128 85
"""
import argparse
import math
import os
import queue
import statistics
import sys
import time

import carla

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tl_gantry  # noqa: E402

ARM_CLEAR_M = 0.3
POST_TOP_ABOVE_ARM_M = 0.6
DRAWN_HEAD_H_M = 1.0


def fit_offset(sumo_pts, carla_pts):
    """SUMO (x, y) -> CARLA (x + ox, sy*y + oy); picks sy and refines the offset by
    nearest-neighbour medians. Returns (sy, ox, oy, residuals)."""
    best = None
    for sy in (-1.0, 1.0):
        sx_m = statistics.mean(p[0] for p in sumo_pts)
        sy_m = statistics.mean(sy * p[1] for p in sumo_pts)
        cx_m = statistics.mean(p[0] for p in carla_pts)
        cy_m = statistics.mean(p[1] for p in carla_pts)
        ox, oy = cx_m - sx_m, cy_m - sy_m
        for _ in range(8):
            dx, dy, res = [], [], []
            for x, y in sumo_pts:
                tx, ty = x + ox, sy * y + oy
                c = min(carla_pts, key=lambda q: (q[0] - tx) ** 2 + (q[1] - ty) ** 2)
                dx.append(c[0] - tx); dy.append(c[1] - ty); res.append(math.hypot(c[0] - tx, c[1] - ty))
            ox += statistics.median(dx); oy += statistics.median(dy)
        med = statistics.median(res)
        if best is None or med < best[3]:
            best = (sy, ox, oy, med, res)
    sy, ox, oy, _, res = best
    return sy, ox, oy, res


def head_top_z(tl):
    boxes = tl.get_light_boxes()
    if not boxes:
        return tl.get_transform().location.z
    return max(b.location.z + b.extent.z for b in boxes)


GROUND_LABELS = {"Ground", "Roads", "Sidewalks", "Terrain", "RoadLines"}


def ground_z(world, x, y, z_hint, lane_z):
    # Ground-labelled hit nearest the approach's lane height; some DTs tag tree canopies Terrain.
    hits = world.cast_ray(carla.Location(x, y, z_hint + 30.0), carla.Location(x, y, z_hint - 60.0))
    ground = [h.location.z for h in hits if str(h.label).split(".")[-1] in GROUND_LABELS]
    return min(ground, key=lambda z: abs(z - lane_z)) if ground else None


class _NoDraw:
    def draw_line(self, *a, **k):
        pass

    def draw_box(self, *a, **k):
        pass


def post_obstructions(world, x, y, ground):
    """Labels of anything above a post's foot: a roof means the post is inside a building."""
    hits = world.cast_ray(carla.Location(x, y, ground + 30.0), carla.Location(x, y, ground - 0.5))
    found = set()
    for h in hits:
        lab = str(h.label).split(".")[-1]
        # Some DTs tag tree canopies Terrain; terrain well above the foot is not ground.
        if h.location.z > ground + 0.3 and (lab not in GROUND_LABELS or h.location.z > ground + 1.0):
            found.add(lab)
    return sorted(found)


def capture(world, bp_lib, transform, path, w, h, fov):
    bp = bp_lib.find("sensor.camera.rgb")
    bp.set_attribute("image_size_x", str(w)); bp.set_attribute("image_size_y", str(h))
    bp.set_attribute("fov", str(fov))
    # Debug lines are emissive; bloom and flare wash them out on bright maps.
    bp.set_attribute("bloom_intensity", "0.0"); bp.set_attribute("lens_flare_intensity", "0.0")
    cam = world.spawn_actor(bp, transform)
    q = queue.Queue()
    cam.listen(q.put)
    try:
        # Skip the first frames while exposure settles.
        deadline = time.time() + 6.0
        img = None
        n = 0
        while time.time() < deadline:
            try:
                img = q.get(timeout=2.0); n += 1
            except queue.Empty:
                continue
            if n >= 6:
                break
        if img is None:
            raise RuntimeError("camera produced no frame")
        img.save_to_disk(path)
    finally:
        cam.stop(); cam.destroy()
    return path


def look_at(src, dst):
    dx, dy, dz = dst.x - src.x, dst.y - src.y, dst.z - src.z
    yaw = math.degrees(math.atan2(dy, dx))
    pitch = math.degrees(math.atan2(dz, math.hypot(dx, dy)))
    return carla.Transform(src, carla.Rotation(pitch=pitch, yaw=yaw))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--net", required=True)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--junctions", nargs="+", required=True, help="junction ids, or 'all'")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--res", default="1600x900")
    ap.add_argument("--match-tol", type=float, default=1.0, help="m; head <-> CARLA actor match")
    ap.add_argument("--reload", action="store_true", help="reload the world first (clears old drawings)")
    ap.add_argument("--offset", type=float, nargs=2, default=(0.0, 0.0),
                    help="SUMO->CARLA x/y offset (m) for maps with no placed heads")
    ap.add_argument("--no-draw", action="store_true", help="photograph the map as it is, drawing nothing")
    ap.add_argument("--no-capture", action="store_true", help="skip the camera views")
    ap.add_argument("--check-posts", action="store_true",
                    help="report anything other than ground that a post would stand in")
    ap.add_argument("--head-lift", type=float, default=5.0,
                    help="m above the lane FIXS puts a head (placement.yaml z_offset_cm/100); maps with no heads")
    args = ap.parse_args()
    w, h = map(int, args.res.lower().split("x"))
    os.makedirs(args.out_dir, exist_ok=True)

    aps, *_ = tl_gantry.build(args.net)
    client = carla.Client(args.host, args.port); client.set_timeout(120.0)
    # A reload clears debug lines left by an earlier preview.
    world = client.reload_world() if args.reload else client.get_world()
    try:
        world.wait_for_tick(10.0)  # a new client's actor list is empty until its first snapshot
    except RuntimeError:
        pass  # nobody is ticking a synchronous world; read what there is
    tls = list(world.get_actors().filter("traffic.traffic_light*"))
    print(f"[preview] map {world.get_map().name}: {len(tls)} traffic-light actors")
    # A map placed before gantries has heads where the net puts them; one placed with
    # gantries has them on the arms. Use whichever the map's heads match.
    original = [(hd.x, hd.y) for a in aps.values() for _, hd, _ in a["heads"]]
    on_arm = [s for a in aps.values() for s in a["snapped"]]
    sumo_xy, heads_on_arm = original, False
    if tls:
        carla_xy = [(t.get_transform().location.x, t.get_transform().location.y) for t in tls]
        fits = [(fit_offset(original, carla_xy), False), (fit_offset(on_arm, carla_xy), True)]
        (sy, ox, oy, res), heads_on_arm = min(fits, key=lambda f: statistics.median(f[0][3]))
        sumo_xy = on_arm if heads_on_arm else original
        within = sum(r <= args.match_tol for r in res)
        print(f"[preview] heads in this map are {'on the arms' if heads_on_arm else 'where the net puts them'}")
        print(f"[preview] SUMO->CARLA: y*{sy:+.0f}, offset ({ox:.2f}, {oy:.2f}); head residual "
              f"median {statistics.median(res):.3f} m, max {max(res):.2f} m, "
              f"{within}/{len(res)} within {args.match_tol} m")
    else:
        # No heads placed: use the given transform, drawn heads, and check it against CARLA's roads.
        sy, ox, oy = -1.0, args.offset[0], args.offset[1]
        cmap = world.get_map()

        def road_gap(dx, dy):
            d = []
            for x, y in sumo_xy[::max(1, len(sumo_xy) // 150)]:
                loc = carla.Location(x + ox + dx, sy * y + oy + dy, 0)
                wp = cmap.get_waypoint(loc, project_to_road=True)
                d.append(math.hypot(wp.transform.location.x - loc.x, wp.transform.location.y - loc.y))
            return statistics.median(d)
        print(f"[preview] no heads placed; SUMO->CARLA y*-1 offset ({ox}, {oy}); head spots to nearest "
              f"CARLA lane centre: median {road_gap(0, 0):.2f} m (same check shifted 40 m: "
              f"{road_gap(40, 40):.2f} m)")

    def to_c(x, y):
        return x + ox, sy * y + oy

    wanted = sorted({a["junction_id"] for a in aps.values()}) if args.junctions == ["all"] else args.junctions
    dbg = _NoDraw() if args.no_draw else world.debug
    bp_lib = world.get_blueprint_library()
    palette = [carla.Color(30, 160, 120), carla.Color(120, 110, 180), carla.Color(230, 40, 140),
               carla.Color(100, 170, 30), carla.Color(230, 170, 0), carla.Color(30, 120, 180)]
    for jid in wanted:
        mine = [a for a in aps.values() if a["junction_id"] == jid]
        if not mine:
            print(f"[preview] {jid}: no approaches"); continue
        arm_mids = []
        for i, a in enumerate(sorted(mine, key=lambda a: a["heading_deg"])):
            col = palette[i % len(palette)]
            matched = []
            for (_, hd, _), snap in zip(a["heads"], a["snapped"]):
                if not tls:
                    matched.append(None); continue
                cx, cy = to_c(*snap) if heads_on_arm else to_c(hd.x, hd.y)
                t = min(tls, key=lambda t: (t.get_transform().location.x - cx) ** 2 + (t.get_transform().location.y - cy) ** 2)
                loc = t.get_transform().location
                matched.append(t if math.hypot(loc.x - cx, loc.y - cy) <= args.match_tol else None)
            real = [t for t in matched if t is not None]
            if tls and not real:
                print(f"[preview] {jid} {a['edges']}: no CARLA head matched; skipped"); continue
            if real:
                arm_z = max(head_top_z(t) for t in real) + ARM_CLEAR_M
            else:
                # Drawn heads: lane height (CARLA ground nearest the SUMO z) + FIXS's head lift.
                lanes_z = [ground_z(world, *to_c(sxs, sys_), a["z"] + 10, a["z"]) for sxs, sys_ in a["snapped"]]
                lanes_z = [z for z in lanes_z if z is not None] or [a["z"]]
                arm_z = max(lanes_z) + args.head_lift + DRAWN_HEAD_H_M + ARM_CLEAR_M
            px, py = to_c(*a["post"]); ex, ey = to_c(*a["arm_end"])
            gz = ground_z(world, px, py, arm_z, a["z"])
            if gz is None:
                gz = a["z"]
            post_top = carla.Location(px, py, arm_z + POST_TOP_ABOVE_ARM_M)
            if args.check_posts:
                inside = post_obstructions(world, px, py, gz)
                print(f"[post] {jid} | {' + '.join(a['edges'])} | {', '.join(inside) if inside else 'clear'}")
            dbg.draw_line(carla.Location(px, py, gz), post_top, thickness=0.3, color=col, life_time=0)
            dbg.draw_line(carla.Location(px, py, arm_z), carla.Location(ex, ey, arm_z), thickness=0.2, color=col, life_time=0)
            for t, (sxs, sys_) in zip(matched, a["snapped"]):
                nx, ny = to_c(sxs, sys_)
                if t is None:
                    if not tls:
                        ghost = carla.Location(nx, ny, arm_z - ARM_CLEAR_M - DRAWN_HEAD_H_M / 2)
                        dbg.draw_box(carla.BoundingBox(ghost, carla.Vector3D(0.2, 0.2, DRAWN_HEAD_H_M / 2)),
                                     carla.Rotation(yaw=-a["heading_deg"]), thickness=0.06,
                                     color=carla.Color(0, 220, 255), life_time=0)
                        dbg.draw_line(carla.Location(nx, ny, arm_z), carla.Location(nx, ny, arm_z - ARM_CLEAR_M),
                                      thickness=0.05, color=col, life_time=0)
                    continue
                loc = t.get_transform().location
                top = head_top_z(t)
                drop = top - loc.z
                ghost = carla.Location(nx, ny, arm_z - ARM_CLEAR_M - drop / 2)
                dbg.draw_box(carla.BoundingBox(ghost, carla.Vector3D(0.2, 0.2, max(drop / 2, 0.4))),
                             carla.Rotation(yaw=t.get_transform().rotation.yaw), thickness=0.06,
                             color=carla.Color(0, 220, 255), life_time=0)
                dbg.draw_line(carla.Location(nx, ny, arm_z), carla.Location(nx, ny, arm_z - ARM_CLEAR_M),
                              thickness=0.05, color=col, life_time=0)
                if math.hypot(nx - loc.x, ny - loc.y) > 0.3:
                    dbg.draw_line(carla.Location(loc.x, loc.y, top), carla.Location(nx, ny, arm_z - ARM_CLEAR_M),
                                  thickness=0.04, color=carla.Color(255, 0, 0), life_time=0)
            # Views aim at the heads, which stay put when only the post side changes.
            hc = [to_c(sx_, sy_) for sx_, sy_ in a["snapped"]]
            mid = carla.Location(statistics.mean(p[0] for p in hc), statistics.mean(p[1] for p in hc), arm_z)
            arm_mids.append((a, mid))
            print(f"[preview] {jid} {a['post_mode']:<9} heads {len(a['heads'])} (matched {len(real)}) "
                  f"arm {a['arm_len_m']:.1f} m at z {arm_z:.1f}, post foot z {gz:.1f}")
        if not arm_mids or args.no_capture:
            continue
        cx = statistics.mean(m.x for _, m in arm_mids); cy = statistics.mean(m.y for _, m in arm_mids)
        cz = statistics.mean(m.z for _, m in arm_mids)
        centre = carla.Location(cx, cy, cz - 4)
        safe = "".join(ch if ch.isalnum() or ch in "-_" else "_" for ch in jid)
        world.wait_for_tick()
        capture(world, bp_lib, look_at(carla.Location(cx - 12, cy - 12, cz + 50), centre),
                os.path.join(args.out_dir, f"{safe}_overview.png"), w, h, 70)
        for k, (a, mid) in enumerate(arm_mids):
            # Driver-ish view: back along the approach, a little high, looking at its heads.
            th = math.radians(a["heading_deg"])
            dx, dy = math.cos(th), sy * math.sin(th)
            eye = carla.Location(mid.x - 32 * dx, mid.y - 32 * dy, mid.z - 1.0)
            capture(world, bp_lib, look_at(eye, carla.Location(mid.x, mid.y, mid.z - 1.5)),
                    os.path.join(args.out_dir, f"{safe}_approach{k}.png"), w, h, 60)
            print(f"[preview] {jid} approach{k} = {' + '.join(a['edges'])} ({a['post_mode']})")
        print(f"[preview] {jid}: images in {args.out_dir}")


if __name__ == "__main__":
    main()
