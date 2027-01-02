"""A library car's licence plate at run time (CarlaSetup.EgoPlate).

CARLA retextures only static-mesh components, by Unreal actor name
(World.apply_color_texture_to_object), so this works on a car whose build gave the plate
its own component (unreal_build.py, from rig/plate.fbx). The image is drawn here, from the
same plate looks the car picker shows (preview.plate_texture): a real state plate from the
vehicle library's plates/ folder, or the plain one.
"""
import os

import numpy as np

from . import catalog, preview

TEXTURE_WIDTH = 512


def own_plate_file(m):
    """The bundle's plate image beside its vehicle.yaml, or the picker's copy, or None."""
    tex = (((m or {}).get("materials") or {}).get("plate") or {}).get("texture")
    if tex and m.get("dir") and os.path.isfile(os.path.join(m["dir"], tex)):
        return os.path.join(m["dir"], tex)
    p = os.path.join(preview.preview_dir(m["id"]), "plate.png") if m and m.get("id") else None
    return p if p and os.path.isfile(p) else None


def texture_color(img, carla, width=TEXTURE_WIDTH):
    """`img` (H, W, 3 uint8, row 0 at the top) as a carla.TextureColor `width` pixels wide."""
    from PIL import Image
    h = max(1, round(img.shape[0] * width / img.shape[1]))
    a = np.asarray(Image.fromarray(np.ascontiguousarray(img[..., :3])).resize((width, h), Image.LANCZOS))
    tex = carla.TextureColor(width, h)
    for y in range(h):
        row = a[y].tolist()
        for x in range(width):
            r, g, b = row[x]
            tex.set(x, y, carla.Color(r, g, b, 255))
    return tex


def actor_prefix(m):
    """Unreal name prefix of a library car's actors: its blueprint class, BP_<asset>_C."""
    return "BP_{}_C".format(m["asset_name"]) if m and m.get("asset_name") else None


def object_name(names, prefix=None, before=None):
    """The Unreal name of the ego among World.get_names_of_all_objects(), or None.

    `before` is that list from just before the spawn: what is new in it is the ego. The
    blueprint prefix narrows it down, and alone finds a car that is the only one of its kind."""
    new = [n for n in names if n not in set(before)] if before is not None else list(names)
    mine = [n for n in new if prefix and (n == prefix or n.startswith(prefix + "_"))]
    if len(mine) == 1:
        return mine[0]
    if not mine and before is not None and len(new) == 1:
        return new[0]
    return None


def configured_carla_root():
    """carla_root of ~/.fixs/carla.json, or None."""
    import json
    try:
        with open(os.path.join(os.path.expanduser("~"), ".fixs", "carla.json"), encoding="utf-8") as fh:
            return json.load(fh).get("carla_root")
    except (OSError, ValueError, AttributeError):
        return None


def has_plate_part(bp_id, carla_root=None):
    """Whether this machine installed `bp_id` with a plate part: True, False, or None (no receipt).

    The receipt of `carla_root` (default: the CARLA in carla.json) decides when there is one."""
    recs = [r for r in catalog.vehicle_receipts(bp_id) if r.get("registered")]
    if not recs:
        return None
    own = catalog.read_receipt(bp_id, carla_root or configured_carla_root())         if (carla_root or configured_carla_root()) else None
    if own is not None and own.get("registered"):
        return bool(own.get("plate_part"))
    return any(r.get("plate_part") for r in recs)


def describe(plate):
    text, style = preview.plate_spec(plate)
    return "'{}' ({})".format((text or preview.DEFAULT_PLATE_TEXT) if style else text,
                              preview.PLATE_STYLES[style]["name"] if style else "the car's own design")


def apply(world, bp_id, plate, carla, before=None, manifest=None):
    """Letter the ego's plate as CarlaSetup.EgoPlate asks. Returns the line to log, or None when
    nothing was asked. Raises nothing it can avoid: a plate never stops a run."""
    text, style = preview.plate_spec(plate)
    if not (text or style):
        return None
    m = manifest
    if m is None:
        from .manifest import ManifestError, for_blueprint
        try:
            m = for_blueprint(bp_id)[0]
        except ManifestError:
            m = None
    if m is None:
        return "WARNING: %s is not a library car; CarlaSetup.EgoPlate ignored" % bp_id
    if not (m.get("materials") or {}).get("plate"):
        return "WARNING: %s has no licence plate; CarlaSetup.EgoPlate ignored" % bp_id
    if has_plate_part(bp_id) is False:
        return ("WARNING: %s was installed without a plate part (re-run import_vehicle.py with this "
                "FIXS, or install a newer cook); CarlaSetup.EgoPlate ignored" % bp_id)
    name = object_name(world.get_names_of_all_objects(), actor_prefix(m), before)
    if name is None:
        return "WARNING: could not tell the ego's Unreal actor apart; CarlaSetup.EgoPlate ignored"
    img = preview.plate_texture(plate, own_plate_file(m))
    world.apply_color_texture_to_object(name, carla.MaterialParameter.Diffuse, texture_color(img, carla))
    line = "Ego plate %s on %s" % (describe(plate), name)
    if style and style != "generic" and style not in preview.plate_templates():
        line += (" - WARNING: the %s plate is not on this machine (fetched with the vehicle library), "
                 "so it is the plain plate" % preview.PLATE_STYLES[style]["name"])
    return line
