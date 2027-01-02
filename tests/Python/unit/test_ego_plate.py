"""A library car's licence plate set at run time (#78): the plate built as its own part, the
--ego-plate flags into CarlaSetup.EgoPlate, and the bridge's image -> TextureColor -> actor.

    python -m pytest tests/Python/unit/test_ego_plate.py
"""
import copy
import os
import sys
import tarfile
import types

import numpy as np
import pytest

HERE = os.path.dirname(__file__)
ROOT = os.path.join(HERE, "..", "..", "..")
sys.path.insert(0, os.path.join(ROOT, "Carla"))
sys.path.insert(0, os.path.join(ROOT, "scripts", "cosim"))
sys.path.insert(0, ROOT)
sys.path.insert(0, HERE)
import import_vehicle  # noqa: E402
import run_cosim  # noqa: E402
from vehicles import catalog, cooked, factory, mesh, plate, preview  # noqa: E402
from vehicles import manifest as vm  # noqa: E402

from test_vehicle_library import MANIFEST, _box, toy_car  # noqa: E402

EV6 = "vehicle.kia.ev6"


def plate_manifest():
    raw = copy.deepcopy(MANIFEST)
    raw["materials"]["plate"] = {"match": "Plate", "texture": "plate/T_Plate.png", "roughness": 0.9}
    return vm.validate(raw, "v.yaml")


def car_with_plate():
    chunks, mats = toy_car()
    P, N, UV = _box((-0.2, 1.99, 0.4), (0.2, 2.0, 0.5))
    chunks.append({"group": "body", "material": "Plate", "P": P, "N": N, "UV": UV})
    mats["Plate"] = {"name": "Plate", "color": [1, 1, 1, 1], "texture": None}
    return mesh.to_vehicle_frame(chunks, 1.0, "-y", "+z"), mats


# ---------------------------------------------------------------- build

def test_the_plate_is_split_out_of_the_body():
    chunks, mats = car_with_plate()
    arrays, meta = mesh.build_parts(chunks, mats, plate_manifest())
    assert [(p["bone"], p["slot"]) for p in meta["plate_parts"]] == [("Vehicle_Base", "M_LicensePlate")]
    assert all(p["slot"] != "M_LicensePlate" for p in meta["parts"])
    assert "M_LicensePlate" not in meta["slots"]                 # the body FBX has no plate slot
    assert "M_LicensePlate" in {s["slot"] for s in meta["slot_info"]}   # the editor still makes its MI
    i = meta["plate_parts"][0]["idx"]
    assert arrays["v%d" % i][:, 0].max() < -1.9                 # the rear plate, alone
    assert mesh.measure(meta)["triangles"] == sum(p["tris"] for p in meta["parts"] + meta["plate_parts"])


def test_without_split_the_plate_stays_in_the_body():
    chunks, mats = car_with_plate()
    _, meta = mesh.build_parts(chunks, mats, plate_manifest(), split_plate=False)
    assert meta["plate_parts"] == [] and "M_LicensePlate" in meta["slots"]


def test_a_car_without_a_plate_has_no_plate_part():
    chunks, mats = toy_car()
    _, meta = mesh.build_parts(mesh.to_vehicle_frame(chunks, 1.0, "-y", "+z"), mats, plate_manifest())
    assert meta["plate_parts"] == []


@pytest.mark.parametrize("exists, has_part, wants, plan", [
    (False, False, False, "create"), (True, False, False, "reuse"),
    (False, False, True, "duplicate"), (True, True, True, "reuse"), (True, False, True, "rebuild")])
def test_blueprint_plan(exists, has_part, wants, plan):
    assert factory.blueprint_plan(exists, has_part, wants) == plan


def test_the_job_carries_the_plate_part(tmp_path):
    m = dict(plate_manifest(), dir=str(tmp_path))
    rig = tmp_path / "rig"
    rig.mkdir()
    (rig / "vehicle.fbx").write_bytes(b"x")
    (rig / "materials.json").write_text('{"slots": []}', encoding="utf-8")
    assert import_vehicle.rig_inputs(m)[3] is None              # an older rig: no plate part
    (rig / "plate.fbx").write_bytes(b"x")
    fbx, slots, tex, plate_fbx = import_vehicle.rig_inputs(m)
    assert plate_fbx == os.path.join(str(tmp_path), vm.RIG_PLATE_FBX)
    job = import_vehicle.unreal_job(m, slots, "install", [], True, "r.json", tex, fbx, plate_fbx)
    assert job["plate_fbx"] == plate_fbx and job["plate_component"] == "Body"
    assert job["stock"]["parts_pawn"].endswith("/BaseUSDImportVehicle")
    assert import_vehicle.unreal_job(m, slots, "install", [], True, "r.json", tex, fbx)["plate_fbx"] is None


def test_the_editor_script_builds_the_plate_part():
    src = open(os.path.join(ROOT, "Carla", "vehicles", "unreal_build.py"), encoding="utf-8").read()
    assert 'PLATE_TEXTURE_PARAM = "BaseColor"' in src           # what apply_textures_to_object sets
    assert "factory.blueprint_plan(" in src and "import_plate(job, mats)" in src


def test_a_cook_ships_the_plate_image_and_says_which_cars_have_the_part(tmp_path):
    bundle = tmp_path / "b"
    (bundle / "plate").mkdir(parents=True)
    (bundle / "plate" / "T_Plate.png").write_bytes(b"png")
    import yaml
    raw = copy.deepcopy(MANIFEST)
    raw["materials"]["plate"] = {"match": "Plate", "texture": "plate/T_Plate.png"}
    (bundle / "vehicle.yaml").write_text(yaml.safe_dump(raw), encoding="utf-8")
    files = cooked.plate_files({MANIFEST["id"]: str(bundle / "vehicle.yaml")})
    assert list(files) == ["manifests/vehicle.acme.roadster/plate/T_Plate.png"]
    assert all(cooked.allowed_member(n) for n in files)
    assert not cooked.allowed_member("manifests/x/plate/../../evil.png")
    assert cooked.plate_mesh_rel("/Game/FIXS/Vehicles/KiaEV6") == \
        "CarlaUE4/Content/FIXS/Vehicles/KiaEV6/SM_KiaEV6_Plate.uasset"


# ---------------------------------------------------------------- flags -> setup -> yaml

def test_plate_flags_are_saved_into_the_setup_and_reach_the_args():
    args = run_cosim.build_parser().parse_args(["--ego-plate", "cave 1", "--ego-plate-style", "TN"])
    rec = {}
    run_cosim._apply_cli(rec, args)
    assert rec["ego_plate"] == {"text": "cave 1", "style": "TN"}
    back = types.SimpleNamespace(sumo_gui=None)
    run_cosim._rec_to_args(rec, back)
    assert back.ego_plate == {"text": "cave 1", "style": "TN"}


def test_one_plate_flag_keeps_the_other_half_and_empty_clears():
    saved = {"text": "CAVE 1", "style": "TN"}
    assert run_cosim.parse_ego_plate("ORNL", None, saved) == {"text": "ORNL", "style": "TN"}
    assert run_cosim.parse_ego_plate(None, "own", saved) == {"text": "CAVE 1", "style": None}
    assert run_cosim.parse_ego_plate("", None, saved) is None
    rec = {"ego_plate": saved}
    run_cosim._apply_cli(rec, run_cosim.build_parser().parse_args(["--ego-plate", ""]))
    assert "ego_plate" not in rec
    with pytest.raises(SystemExit, match="needs --ego-plate"):
        run_cosim.parse_ego_plate(None, "TN", None)


def test_the_run_copy_carries_the_plate(tmp_path, monkeypatch):
    import yaml
    monkeypatch.setattr(run_cosim, "_RUN", None)
    monkeypatch.setattr(run_cosim.app_catalog, "app_root", lambda: str(tmp_path))
    src = tmp_path / "config.yaml"
    src.write_text("CarlaSetup:\n  EgoBlueprint: vehicle.kia.ev6\n  EgoPlate: {text: OLD, style: IL}\n",
                   encoding="utf-8")
    out = run_cosim.write_run_config(str(src), {"CarlaSetup": {"EgoPlate": {"text": "NEW", "style": None}}},
                                     "vehicle")
    assert yaml.safe_load(open(out, encoding="utf-8"))["CarlaSetup"]["EgoPlate"] == {"text": "NEW", "style": None}


@pytest.mark.parametrize("value, want", [
    (None, None), ("", None), ("cave 1", {"text": "cave 1", "style": None}),
    ({"text": "A1", "style": "CA"}, {"text": "A1", "style": "CA"}),
    ({"style": "AZ"}, {"text": None, "style": "AZ"}), (1234, None)])
def test_ego_plate_yaml_forms(value, want):
    from CommonLib.ConfigHelper import parseEgoPlate
    if value == 1234:
        with pytest.raises(SystemExit):
            parseEgoPlate(value)
        return
    assert parseEgoPlate(value) == want


def test_a_bad_plate_style_is_refused():
    from CommonLib.ConfigHelper import parseEgoPlate
    with pytest.raises(SystemExit, match="style"):
        parseEgoPlate({"text": "A", "style": "XX"})


def test_gui_request_passes_the_plate():
    from gui import core
    req = core.RunRequest(setup="s", plate={"text": "CAVE 1", "style": None})
    assert req.args() == ["--profile", "s", "--ego-plate", "CAVE 1", "--ego-plate-style", "own"]


# ---------------------------------------------------------------- the bridge

class FakeCarla:
    class Color:
        def __init__(self, r, g, b, a=255):
            self.rgba = (r, g, b, a)

    class TextureColor:
        def __init__(self, w, h):
            self.width, self.height = w, h
            self.px = {}

        def set(self, x, y, c):
            assert 0 <= x < self.width and 0 <= y < self.height
            self.px[(x, y)] = c.rgba

    MaterialParameter = types.SimpleNamespace(Diffuse="Tex_Diffuse")


class FakeWorld:
    def __init__(self, names):
        self.names, self.applied = names, []

    def get_names_of_all_objects(self):
        return list(self.names)

    def apply_color_texture_to_object(self, name, param, tex):
        self.applied.append((name, param, tex))


def test_texture_color_keeps_rows_top_down():
    img = np.zeros((40, 80, 3), np.uint8)
    img[:20] = (255, 0, 0)                              # top half red
    tex = plate.texture_color(img, FakeCarla, width=16)
    assert (tex.width, tex.height) == (16, 8)
    assert tex.px[(3, 0)] == (255, 0, 0, 255) and tex.px[(3, 7)] == (0, 0, 0, 255)
    assert len(tex.px) == 16 * 8


@pytest.mark.parametrize("names, before, want", [
    (["BP_KiaEV6_C_0", "BP_TeslaM3_C_3"], None, "BP_KiaEV6_C_0"),          # the only one of its kind
    (["BP_KiaEV6_C_0", "BP_KiaEV6_C_1"], None, None),                      # two: cannot tell
    (["BP_KiaEV6_C_0", "BP_KiaEV6_C_1"], ["BP_KiaEV6_C_0"], "BP_KiaEV6_C_1"),
    (["Road_1", "Thing_7"], ["Road_1"], "Thing_7"),                        # prefix guess wrong: what is new
    (["BP_KiaEV6_C_10"], ["BP_KiaEV6_C_1"], "BP_KiaEV6_C_10")])
def test_the_ego_is_found_by_name(names, before, want):
    assert plate.object_name(names, "BP_KiaEV6_C", before) == want


def test_apply_letters_the_ego(monkeypatch, tmp_path):
    m = {"id": EV6, "asset_name": "KiaEV6", "dir": str(tmp_path),
         "materials": {"plate": {"texture": "plate/T.png"}}}
    monkeypatch.setattr(plate, "has_plate_part", lambda bp: True)
    w = FakeWorld(["BP_KiaEV6_C_0", "SM_Road_4"])
    line = plate.apply(w, EV6, {"text": "cave 1", "style": "TN"}, FakeCarla, manifest=m)
    assert "CAVE 1" in line and "Tennessee" in line and "BP_KiaEV6_C_0" in line
    (name, param, tex), = w.applied
    assert name == "BP_KiaEV6_C_0" and param == "Tex_Diffuse" and tex.width == plate.TEXTURE_WIDTH


def test_apply_warns_and_skips_without_a_plate_part(monkeypatch):
    m = {"id": EV6, "asset_name": "KiaEV6", "materials": {"plate": {"texture": "plate/T.png"}}}
    monkeypatch.setattr(plate, "has_plate_part", lambda bp: False)
    w = FakeWorld(["BP_KiaEV6_C_0"])
    line = plate.apply(w, EV6, {"text": "A1"}, FakeCarla, manifest=m)
    assert line.startswith("WARNING") and "plate part" in line and not w.applied
    assert plate.apply(w, EV6, None, FakeCarla, manifest=m) is None       # nothing asked
    line = plate.apply(w, EV6, {"text": "A1"}, FakeCarla,
                       manifest={"id": EV6, "asset_name": "KiaEV6", "materials": {}})
    assert "no licence plate" in line and not w.applied


def test_receipts_say_whether_the_plate_part_is_there(monkeypatch):
    recs = []
    monkeypatch.setattr(catalog, "vehicle_receipts", lambda bp: recs)
    monkeypatch.setattr(plate, "configured_carla_root", lambda: None)
    assert plate.has_plate_part(EV6) is None
    recs.append({"registered": True, "carla_root": "C:/old"})     # installed before plate parts
    assert plate.has_plate_part(EV6) is False
    recs.append({"registered": True, "plate_part": True, "carla_root": "C:/new"})
    assert plate.has_plate_part(EV6) is True
    assert plate.has_plate_part(EV6, "C:/old") is False           # the CARLA in use decides


def test_plate_texture_follows_the_picker():
    own = np.full((100, 200, 3), 240, np.uint8)
    own[30:70, 40:160] = 20                                # dark letters on a light plate
    assert plate.preview.plate_texture(None, own) is None
    assert plate.preview.plate_texture({"text": None, "style": "CA"}).shape[:2] == (512, 1024)
    assert plate.preview.plate_texture("AB 12", own).shape == own.shape
    assert plate.preview.plate_texture("AB 12").shape[:2] == (512, 1024)   # no own plate: plain


def test_backend_applies_the_plate_once_after_the_ego_spawns(monkeypatch):
    pytest.importorskip("carla", reason="needs the CARLA PythonAPI")
    from Carla.VirEnv import CarlaBackend as cb
    calls = []
    monkeypatch.setattr(plate, "apply", lambda world, bp, p, carla, before=None, manifest=None:
                        calls.append((bp, p, before)) or "Ego plate 'A1'")
    monkeypatch.setitem(sys.modules, "Carla.vehicles.plate", plate)
    b = cb.CarlaBackend.__new__(cb.CarlaBackend)
    b._world, b._egoPlate = FakeWorld(["X_1"]), {"text": "A1", "style": None}
    before = b._namesBeforeSpawn()
    b._applyEgoPlate(EV6, before)
    assert calls == [(EV6, {"text": "A1", "style": None}, ["X_1"])]
    monkeypatch.setattr(plate, "apply", lambda *a, **k: 1 / 0)
    b._applyEgoPlate(EV6, before)                          # an error is one warning, not a crash


def test_state_plates_come_from_the_library_and_only_changed_files_are_fetched(tmp_path, monkeypatch):
    import json as _json
    import subprocess
    monkeypatch.setenv("FIXS_VEHICLE_CACHE", str(tmp_path / "vehicles"))
    files = {"plates.json": _json.dumps({"schema": 1, "plates": {
        "TN": {"name": "Tennessee", "file": "TN.jpg", "box": [0.05, 0.33, 0.95, 0.76]}}}).encode(),
        "TN.jpg": b"jpegbytes"}
    calls = []

    def run(cmd, **kw):
        url = cmd[2]
        calls.append(url)
        if url.startswith("repos/o/r/contents/plates?"):
            listing = [{"name": n, "type": "file", "sha": "s-" + n} for n in files] + [{"name": "x", "type": "dir"}]
            return subprocess.CompletedProcess(cmd, 0, _json.dumps(listing), "")
        name = url.split("/plates/")[1].split("?")[0]
        return subprocess.CompletedProcess(cmd, 0, files[name], b"")
    monkeypatch.setattr(catalog.shutil, "which", lambda _n: "gh")
    monkeypatch.setattr(catalog.subprocess, "run", run)
    assert catalog.fetch_plates("o/r") == 1
    assert open(os.path.join(catalog.plates_dir(), "TN.jpg"), "rb").read() == b"jpegbytes"
    assert len(calls) == 3
    calls.clear()
    assert catalog.fetch_plates("o/r") == 1 and len(calls) == 1      # nothing changed: listing only
    monkeypatch.setattr(catalog.shutil, "which", lambda _n: None)
    assert catalog.fetch_plates("o/r") == 1                          # offline: the cached plates
