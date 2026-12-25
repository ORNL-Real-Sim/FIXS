import unreal
import sys
import os
import csv
import math
from collections import defaultdict
import importlib

script_dir = os.path.dirname(os.path.abspath(__file__))
sys.path.append(script_dir)
sys.path.append(os.path.join(script_dir, ".."))
# co-sim helpers live alongside in Carla/utils
sys.path.append(os.path.normpath(os.path.join(script_dir, "..", "utils")))

import trafficlight_helper
importlib.reload(trafficlight_helper)
TrafficLightHelper = trafficlight_helper.TrafficLightHelper

# TrafficLightHelper.set_offset((0.06, 328.61)) # this is the offset for the CARLA town01

# ----------------------------
# Blueprints and placement numbers
# ----------------------------
# These used to be literals here. They are now supplied by place_tls.py from the map
# bundle's placement.yaml, because the same hardcoded content path resolves to
# DIFFERENT assets on different installs (a 3-lens head on a pole on stock Windows
# CARLA, a bare head where someone stripped the pole by hand) and the +300 cm lift
# below is only correct for one of them. See FIXS#223 / Digital-Twin-Library#2.
#
# The manifest is read outside Unreal - UE's embedded Python has no pyyaml - so the
# values arrive as environment variables. Nothing is defaulted here: a value that
# failed to cross the boundary must stop the run, not silently become the stock
# asset again, which is the failure this change exists to remove.

def _required_env(name, what):
    value = os.environ.get(name)
    if value is None or not value.strip():
        raise RuntimeError(
            f"{name} is not set, so there is no {what} to place. Launch this through "
            f"place_tls.py, which reads it from the map bundle's placement.yaml."
        )
    return value.strip()


TRAFFICLIGHT_GROUP_BLUEPRINT_PATH = _required_env(
    "FIXS_TL_GROUP_BLUEPRINT", "traffic-light group blueprint")
TRAFFICLIGHT_HEAD_ONLY_BLUEPRINT_PATH = _required_env(
    "FIXS_TL_BLUEPRINT", "traffic-light blueprint")

# Vertical lift applied to every head above the table's z. Belongs next to the
# blueprint it was measured against - the two drifting apart is the bug.
try:
    TRAFFICLIGHT_Z_OFFSET_CM = float(_required_env("FIXS_TL_Z_OFFSET_CM", "z offset"))
except ValueError as exc:
    raise RuntimeError(f"FIXS_TL_Z_OFFSET_CM is not a number: {exc}")

# False keeps the original rotation from traffic_light_table.csv.
# True flips every signal head 180 degrees around yaw.
FLIP_SIGNAL_HEADS_180 = os.environ.get(
    "FLIP_SIGNAL_HEADS_180", "").strip().lower() in {"1", "true", "yes", "on"}

unreal.log_warning(
    f"placing_tls.py: blueprint={TRAFFICLIGHT_HEAD_ONLY_BLUEPRINT_PATH} "
    f"z_offset_cm={TRAFFICLIGHT_Z_OFFSET_CM:g} flip_yaw_180={FLIP_SIGNAL_HEADS_180}"
)

def load_bp_class(path: str):
    cls = unreal.EditorAssetLibrary.load_blueprint_class(path)
    if not cls:
        raise RuntimeError(f"Failed to load blueprint class: {path}")
    return cls


# Labels this script gives what it spawns. Used to find a previous run's actors -
# see clear_previously_placed().
GROUP_LABEL_PREFIX = "TrafficLightGroup"
HEAD_LABEL_PREFIX = "TrafficLight"
GANTRY_LABEL_PREFIX = "FIXS_Gantry_"

# Mast arms from tl_gantry.py's table (place_tls.py passes it when one exists).
GANTRY_TABLE_PATH = os.environ.get("FIXS_TL_GANTRY_TABLE", "").strip()
# Head housing top above the head actor's origin, and the arm's gap above it (cm).
HEAD_TOP_CM = 140.0
ARM_GAP_CM = 25.0
POST_DIAMETER_CM, ARM_DIAMETER_CM, HANGER_DIAMETER_CM = 25.0, 16.0, 6.0
GANTRY_MESH = "/Engine/BasicShapes/Cylinder"
GANTRY_MATERIAL = "/Game/Carla/Static/TrafficLight/Materials/MI_TrafficLight_Pole"


def clear_previously_placed():
    """Delete the traffic lights a previous run of THIS script left behind.

    Placement used to be purely additive: every run spawned a fresh set on top of
    the old one, so re-placing a map doubled its lights (roosevelt_full was found
    holding 134 stock heads AND 134 new ones, with 14 groups for 7 junctions). That
    was survivable only while re-placement was rare - a marker suppressed it after
    the first run. Now that a changed manifest deliberately triggers re-placement,
    additive behaviour would corrupt the map on every manifest edit.

    Matching is by actor LABEL, not class: the previous run may well have used a
    different blueprint (that is the whole point of making the blueprint
    manifest-driven), so class is not a stable identity across runs. The labels
    below are exactly the ones this script assigns, which keeps it from touching
    lights that were authored into the map by hand or shipped with it.
    """
    removed_heads = removed_groups = removed_gantry = 0
    for actor in unreal.EditorLevelLibrary.get_all_level_actors():
        try:
            label = actor.get_actor_label()
        except Exception:
            continue
        if label.startswith(GANTRY_LABEL_PREFIX) and isinstance(actor, unreal.StaticMeshActor):
            if unreal.EditorLevelLibrary.destroy_actor(actor):
                removed_gantry += 1
            continue
        if not label.startswith(HEAD_LABEL_PREFIX):
            continue
        is_group = label.startswith(GROUP_LABEL_PREFIX)
        # Only remove things that are actually traffic lights, so a same-named
        # actor of an unrelated class is left alone.
        if not is_group and not isinstance(actor, unreal.TrafficLightBase):
            continue
        if unreal.EditorLevelLibrary.destroy_actor(actor):
            if is_group:
                removed_groups += 1
            else:
                removed_heads += 1

    if removed_heads or removed_groups or removed_gantry:
        unreal.log_warning(
            f"placing_tls.py: removed {removed_heads} head(s), {removed_groups} "
            f"group(s) and {removed_gantry} gantry part(s) from a previous placement before re-placing."
        )
    return removed_heads, removed_groups

def normalize_degrees(angle):
    return ((angle + 180.0) % 360.0) - 180.0

def make_rotator_like(rot, yaw):
    out_rot = unreal.Rotator(0.0, 0.0, 0.0)
    out_rot.pitch = rot.pitch
    out_rot.yaw = normalize_degrees(yaw)
    out_rot.roll = rot.roll
    return out_rot

def get_signal_head_rotation(rot):
    if not FLIP_SIGNAL_HEADS_180:
        return rot
    return make_rotator_like(rot, rot.yaw + 180.0)

# ----------------------------
# Input CSV
# ----------------------------
TLS_TABLE_PATH = os.environ.get("SUMO_TLS_TABLE_PATH")
if not TLS_TABLE_PATH:
    raise RuntimeError(
        "SUMO_TLS_TABLE_PATH is not set. "
        "Set it in your shell before launching Unreal, or in the Output Log Python console."
    )

if not os.path.isfile(TLS_TABLE_PATH):
    raise RuntimeError(f"SUMO_TLS_TABLE_PATH does not exist: {TLS_TABLE_PATH}")

unreal.log_warning(f"placing_tls.py START: reading {TLS_TABLE_PATH}")

# ----------------------------
# Build groups: junction_id -> list[(unreal_location, unreal_rotation)]
# ----------------------------
trafficlight_groups = defaultdict(list)
approach_heads = defaultdict(list)  # approach_id -> head unreal locations (before the lift)
seen_link_keys = set()  # (junction_id, link_id)

required_cols = {"junction_id", "link_id", "x", "y", "z", "heading"}

with open(TLS_TABLE_PATH, newline="") as f:
    reader = csv.DictReader(f)
    if not reader.fieldnames:
        raise RuntimeError("CSV has no header row / could not read fieldnames")

    missing = required_cols.difference(set(reader.fieldnames))
    if missing:
        raise RuntimeError(f"CSV is missing required columns: {sorted(missing)}. Found: {reader.fieldnames}")

    for row in reader:
        junction_id = str(row["junction_id"]).strip()
        link_id = str(row["link_id"]).strip()

        # Only take the first row per (junction_id, link_id) like values[0]
        key = (junction_id, link_id)
        if key in seen_link_keys:
            continue
        seen_link_keys.add(key)

        try:
            position_x = float(row["x"])
            position_y = float(row["y"])
            position_z = float(row["z"])
            heading = float(row["heading"])
        except ValueError as e:
            unreal.log_warning(f"Skipping row with bad numeric values: {row} ({e})")
            continue

        traffic_sumo_location, traffic_sumo_rotation = TrafficLightHelper.create_sumo_transform(
            position_x, position_y, position_z, heading
        )
        trafficlight_carla_location, trafficlight_carla_rotation = TrafficLightHelper.sumo_transform_to_carla_transform(
            traffic_sumo_location, traffic_sumo_rotation
        )
        trafficlight_unreal_location, trafficlight_unreal_rotation = TrafficLightHelper.carla_transform_to_unreal_transform(
            trafficlight_carla_location, trafficlight_carla_rotation
        )

        trafficlight_groups[junction_id].append((trafficlight_unreal_location, trafficlight_unreal_rotation))
        if (row.get("approach_id") or "").strip():
            approach_heads[row["approach_id"].strip()].append(trafficlight_unreal_location)

unreal.log_warning(
    f"Parsed {len(seen_link_keys)} unique (junction_id, link_id) entries across "
    f"{len(trafficlight_groups)} junctions."
)

# ----------------------------
# Spawn actors
# ----------------------------
group_cls = load_bp_class(TRAFFICLIGHT_GROUP_BLUEPRINT_PATH)
head_cls = load_bp_class(TRAFFICLIGHT_HEAD_ONLY_BLUEPRINT_PATH)

# Placement is a replace, not an append: whatever a previous run put here goes
# first, so re-placing a map (a changed manifest, or --force) cannot double it.
clear_previously_placed()

spawned_groups = 0
spawned_heads = 0

for junction_id, trafficlight_transforms in trafficlight_groups.items():
    if not trafficlight_transforms:
        continue

    group_loc, group_rot = TrafficLightHelper.get_trafficlight_group_transform_from_trafficlight_unreal_transforms(
        trafficlight_transforms
    )

    group_actor = unreal.EditorLevelLibrary.spawn_actor_from_class(group_cls, group_loc, group_rot)
    if not group_actor:
        unreal.log_warning(f"Failed to spawn TrafficLightGroup{junction_id}")
        continue

    group_actor.set_actor_label(f"TrafficLightGroup{junction_id}", mark_dirty=True)
    unreal.log(f"Spawned TrafficLightGroup{junction_id} at {group_loc}")
    spawned_groups += 1

    # Always work with a real list copy
    current_list = list(group_actor.get_editor_property("TrafficLights"))

    for (loc, rot) in trafficlight_transforms:
        spawn_loc = unreal.Vector(loc.x, loc.y, loc.z + TRAFFICLIGHT_Z_OFFSET_CM)

        spawn_rot = get_signal_head_rotation(rot)
        light_actor = unreal.EditorLevelLibrary.spawn_actor_from_class(head_cls, spawn_loc, spawn_rot)
        if not light_actor:
            unreal.log_warning(f"Failed to spawn head for junction {junction_id} at {spawn_loc}")
            continue

        light_actor.set_actor_label(f"TrafficLight{int(spawn_loc.x)}_{int(spawn_loc.y)}", mark_dirty=True)
        unreal.log(f"Spawned TrafficLight{int(spawn_loc.x)}_{int(spawn_loc.y)} at {spawn_loc}")
        spawned_heads += 1

        current_list.append(light_actor)

    group_actor.set_editor_property("TrafficLights", current_list)

unreal.log_warning(f"placing_tls.py DONE: spawned {spawned_groups} groups and {spawned_heads} heads.")


def sumo_to_unreal(x, y, z):
    loc, rot = TrafficLightHelper.create_sumo_transform(x, y, z, 0.0)
    carla_loc, carla_rot = TrafficLightHelper.sumo_transform_to_carla_transform(loc, rot)
    return TrafficLightHelper.carla_transform_to_unreal_transform(carla_loc, carla_rot)[0]


def spawn_segment(label, a, b, diameter_cm, mesh, material):
    """A cylinder from a to b (Unreal cm); the engine cylinder is 100 cm long along its Z."""
    dx, dy, dz = b.x - a.x, b.y - a.y, b.z - a.z
    length = math.sqrt(dx * dx + dy * dy + dz * dz)
    if length < 1.0:
        return None
    rot = unreal.Rotator(roll=0.0, pitch=-math.degrees(math.acos(max(-1.0, min(1.0, dz / length)))),
                         yaw=math.degrees(math.atan2(dy, dx)))
    mid = unreal.Vector((a.x + b.x) / 2, (a.y + b.y) / 2, (a.z + b.z) / 2)
    actor = unreal.EditorLevelLibrary.spawn_actor_from_class(unreal.StaticMeshActor, mid, rot)
    if not actor:
        return None
    comp = actor.static_mesh_component
    comp.set_static_mesh(mesh)
    if material:
        comp.set_material(0, material)
    actor.set_actor_scale3d(unreal.Vector(diameter_cm / 100.0, diameter_cm / 100.0, length / 100.0))
    # Visual only: no collision, so vehicle physics and existing sensors are unchanged.
    comp.set_collision_enabled(unreal.CollisionEnabled.NO_COLLISION)
    actor.set_actor_enable_collision(False)
    actor.set_actor_label(label, mark_dirty=True)
    actor.set_folder_path("FIXS_Gantry")
    return actor


def spawn_gantries(path):
    mesh = unreal.load_asset(GANTRY_MESH)
    if not mesh:
        raise RuntimeError(f"Gantry mesh not found: {GANTRY_MESH}")
    material = unreal.load_asset(GANTRY_MATERIAL)
    if not material:
        unreal.log_warning(f"placing_tls.py: {GANTRY_MATERIAL} not found; gantries keep the default material.")
    spawned = 0
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            aid = row["approach_id"]
            post = sumo_to_unreal(float(row["post_x"]), float(row["post_y"]), float(row["z"]))
            end = sumo_to_unreal(float(row["arm_end_x"]), float(row["arm_end_y"]), float(row["z"]))
            heads = approach_heads.get(aid, [])
            head_z = max((h.z for h in heads), default=post.z) + TRAFFICLIGHT_Z_OFFSET_CM
            arm_z = head_z + HEAD_TOP_CM + ARM_GAP_CM
            tag = GANTRY_LABEL_PREFIX + "".join(c if c.isalnum() or c in "-_" else "_" for c in aid)
            parts = [
                spawn_segment(tag + "_post", unreal.Vector(post.x, post.y, post.z - 30.0),
                              unreal.Vector(post.x, post.y, arm_z + 60.0), POST_DIAMETER_CM, mesh, material),
                spawn_segment(tag + "_arm", unreal.Vector(post.x, post.y, arm_z),
                              unreal.Vector(end.x, end.y, arm_z), ARM_DIAMETER_CM, mesh, material),
            ]
            for k, h in enumerate(heads):
                top = h.z + TRAFFICLIGHT_Z_OFFSET_CM + HEAD_TOP_CM
                parts.append(spawn_segment(f"{tag}_hanger{k}", unreal.Vector(h.x, h.y, top),
                                           unreal.Vector(h.x, h.y, arm_z), HANGER_DIAMETER_CM, mesh, material))
            spawned += sum(1 for p in parts if p)
    unreal.log_warning(f"placing_tls.py: spawned {spawned} gantry part(s) from {path}")


if GANTRY_TABLE_PATH:
    if not os.path.isfile(GANTRY_TABLE_PATH):
        raise RuntimeError(f"FIXS_TL_GANTRY_TABLE does not exist: {GANTRY_TABLE_PATH}")
    spawn_gantries(GANTRY_TABLE_PATH)

# Optional: save all dirty packages, comment out if not needed
unreal.EditorLoadingAndSavingUtils.save_dirty_packages(True, True)
