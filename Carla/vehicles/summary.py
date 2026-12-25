"""What a front end shows about each ego vehicle: run_cosim --list vehicles.

Reads only what is already on this machine (the cached catalog, the cached bundles and
their receipts), so a window can ask as often as it redraws. Each vehicle carries:

  * its CARLA data set, built from the bundle's vehicle.yaml (dimensions, wheels,
    physics, drivetrain), and
  * any other data sets the library publishes for it in datasets.yaml beside
    vehicle.yaml (a CarMaker vehicle, a Simulink calibration), as display pages.
"""

import json
import os

from . import catalog

DATASETS_SCHEMA = 1
DATASETS_FILE = "datasets.yaml"


def _yaml(path):
    import yaml
    with open(path, "r", encoding="utf-8") as fh:
        return yaml.safe_load(fh) or {}


def _cached_catalog():
    path = os.path.join(catalog.home(), "catalog.json")
    try:
        with open(path, "r", encoding="utf-8") as fh:
            return catalog.parse_catalog(json.load(fh))
    except (OSError, ValueError, catalog.CatalogError):
        return []


def _num(v, nd=3):
    return None if v is None else round(float(v), nd)


def _peak(curve):
    """(peak torque N*m, peak power kW) of a [[rpm, N*m], ...] torque curve."""
    pts = [(float(r), float(t)) for r, t in curve or []]
    if not pts:
        return None, None
    return max(t for _, t in pts), max(r * t for r, t in pts) * 2 * 3.141592653589793 / 60 / 1000


def placeholder_physics(raw):
    """Whether vehicle.yaml text marks its physics as placeholders (in comments, which a
    yaml load drops): the physics block and the comment lines just above it."""
    lines, hit, block = raw.splitlines(), False, []
    for i, line in enumerate(lines):
        if line.startswith("physics:"):
            j = i
            while j > 0 and lines[j - 1].lstrip().startswith("#"):
                j -= 1
            block = lines[j:i + 1]
            for nxt in lines[i + 1:]:
                if nxt and not nxt[0].isspace() and not nxt.startswith("#"):
                    break
                block.append(nxt)
            hit = True
            break
    return hit and "placeholder" in " ".join(block).lower()


def carla_dataset(m, estimate=False):
    """The CARLA data set's display pages, from a vehicle.yaml mapping."""
    d, w, ph, dt = (m.get(k) or {} for k in ("dimensions", "wheels", "physics", "drivetrain"))
    trq, kw = _peak(ph.get("torque_curve"))
    est = estimate

    def f(label, value, unit="", estimate=False):
        return [label, value, unit] + (["estimate"] if estimate else [])

    pages = {
        "Powertrain": [
            {"group": "Drive", "fields": [
                f("Max torque", None if trq is None else round(trq), "N·m"),
                f("Max power", None if kw is None else round(kw), "kW"),
                f("Max motor speed", ph.get("max_rpm"), "rpm"),
                f("Final ratio", ph.get("final_ratio")),
                f("Gears", len(ph.get("forward_gears") or []) or None),
            ]},
            {"group": "Driveline", "fields": [
                f("Differential", dt.get("differential")),
                f("Front torque share", dt.get("front_torque_fraction")),
            ]}],
        "Battery & energy": [],
        "Brakes & regen": [],
        "Tires": [{"group": "Wheels", "fields": [
            f("Radius", _num(w.get("radius_m")), "m"),
            f("Width", _num(w.get("width_m")), "m"),
            f("Max steer, inner wheel", w.get("max_steer_deg"), "deg"),
        ]}],
        "Aero & road load": [{"group": "Aero", "fields": [
            f("Drag coefficient", ph.get("drag_coefficient"), "", est),
        ]}],
        "Body": [
            {"group": "Mass", "fields": [f("Mass", ph.get("mass_kg"), "kg", est)]},
            {"group": "Geometry", "fields": [
                f("Length × width × height", " × ".join(
                    str(_num(d.get(k))) for k in ("length_m", "width_m", "height_m")) if d else None, "m"),
                f("Wheelbase", _num(d.get("wheelbase_m")), "m"),
                f("Track front / rear", "{} / {}".format(_num(d.get("track_front_m")),
                                                         _num(d.get("track_rear_m"))) if d else None, "m"),
            ]}],
    }
    for page in pages.values():
        for g in page:
            g["fields"] = [x for x in g["fields"] if x[1] is not None]
    notes = {"Battery & energy": "CARLA has no battery or energy model.",
             "Brakes & regen": "CARLA's default brake model; no regeneration."}
    return {"id": "carla", "backend": "carla", "title": "CARLA · vehicle.yaml physics",
            "note": "PhysX vehicle physics", "status": "ready",
            "torque_curve": ph.get("torque_curve") or [], "final_ratio": ph.get("final_ratio"),
            "wheel_radius": w.get("radius_m"), "pages": pages, "notes": notes}


def describe(m, bundle):
    """The display and preview fields of a vehicle.yaml mapping `m` whose bundle is `bundle`."""
    src = m.get("source") or {}
    ph = m.get("physics") or {}
    trq, kw = _peak(ph.get("torque_curve"))
    return {
        "id": m.get("id"), "bundle": bundle,
        "title": m.get("title") or m.get("id"), "make": m.get("make"), "model": m.get("model"),
        "colors": (m.get("factory") or {}).get("recommended_colors") or [],
        "credit": m.get("credit") or {},
        "peak_torque": trq, "peak_power": kw, "mass": ph.get("mass_kg"),
        "dimensions": m.get("dimensions") or {},
        "drive": (m.get("drivetrain") or {}).get("differential"),
        "electric": (m.get("factory") or {}).get("special_type") == "electric",
        "model_file": os.path.normpath(os.path.join(bundle, src["file"])) if src.get("file") else None,
        "model_format": src.get("format"), "model_scale": src.get("scale", 1.0),
        "model_forward": src.get("forward", "+x"), "model_up": src.get("up", "+z"),
        "model_dedupe": bool(src.get("dedupe_twins")),
        "materials": m.get("materials") or {},
    }


def from_bundle(bundle):
    """describe() of the vehicle.yaml in `bundle`."""
    return describe(_yaml(os.path.join(bundle, "vehicle.yaml")), bundle)


def library_datasets(bp_id, bundle):
    """(data sets, kpis) from datasets.yaml in the bundle, else the copy fetched beside it."""
    for path in (os.path.join(bundle, DATASETS_FILE),
                 os.path.join(catalog.vehicle_dir(bp_id), DATASETS_FILE)):
        if os.path.isfile(path):
            try:
                doc = _yaml(path)
            except Exception:
                return [], {}
            if doc.get("schema") != DATASETS_SCHEMA:
                return [], {}
            return ([ds for ds in doc.get("datasets") or [] if isinstance(ds, dict) and ds.get("id")],
                    doc.get("kpis") or {})
    return [], {}


def vehicle(bp_id, title=None, carla_root=None):
    """One vehicle's summary; stock or not-yet-downloaded vehicles carry no manifest."""
    bundle = catalog.bundle_dir(bp_id)
    man = os.path.join(bundle, "vehicle.yaml")
    out = {"id": bp_id, "title": title or bp_id, "stock": bp_id in catalog.STOCK_IDS,
           "cached": os.path.isfile(man), "installed": bp_id in catalog.installed_ids(carla_root)
           if carla_root else bp_id in catalog.installed_ids(), "bundle": bundle if os.path.isfile(man) else None}
    if not out["cached"]:
        return out
    try:
        m = _yaml(man)
        with open(man, "r", encoding="utf-8") as fh:
            est = placeholder_physics(fh.read())
    except Exception as exc:
        out["error"] = str(exc)
        return out
    out.update(describe(m, bundle))
    extra, kpis = library_datasets(bp_id, bundle)
    out["datasets"] = [carla_dataset(m, est)] + extra
    out["kpis"] = kpis
    return out


def listing(carla_root=None, mode=None, stock_picks=()):
    """--list vehicles: library vehicles (catalog + anything cached), then stock picks."""
    seen, out = set(), []
    for ent in _cached_catalog():
        seen.add(ent["id"])
        out.append(vehicle(ent["id"], ent.get("title"), carla_root))
    home = catalog.home()
    for d in sorted(os.listdir(home)) if os.path.isdir(home) else []:
        if d.startswith("vehicle.") and d not in seen and os.path.isfile(
                os.path.join(home, d, "bundle", "vehicle.yaml")):
            seen.add(d)
            out.append(vehicle(d, None, carla_root))
    for bp in stock_picks:
        if bp not in seen:
            out.append(vehicle(bp, None, carla_root))
    return {"carla_mode": mode, "cache": home, "vehicles": out}
