"""--list vehicles summaries and the repaintable vehicle preview (the FIXS window's car picker)."""
import json
import os
import struct
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "..", "Carla"))
from vehicles import catalog, preview, summary  # noqa: E402

MANIFEST = """schema: 1
id: vehicle.acme.box
make: Acme
model: Box
title: Acme Box
source: {file: source/model.glb, format: gltf, scale: 1.0, forward: +x, up: +z}
materials:
  paint: [Body]
  glass: [Glass]
  plate: {match: Plate, texture: plate/plate.png}
dimensions: {length_m: 4.0, width_m: 1.8, height_m: 1.5, wheelbase_m: 2.6, track_front_m: 1.5, track_rear_m: 1.5}
wheels: {radius_m: 0.35, width_m: 0.22, max_steer_deg: 38}
physics:
  mass_kg: 1800.0       # placeholder
  drag_coefficient: 0.3
  max_rpm: 12000
  final_ratio: 9.0
  forward_gears: [{ratio: 1.0, down_ratio: 0.0, up_ratio: 0.0}]
  torque_curve: [[0, 400], [4000, 400], [12000, 133]]
drivetrain: {differential: limited_slip_4w, front_torque_fraction: 0.5}
factory: {special_type: electric, recommended_colors: [[200, 10, 10], [10, 10, 200]]}
credit: {license: Test licence, notice: "Test only. Second sentence."}
"""

DATASETS = """schema: 1
kpis: {battery_kwh: 60}
datasets:
  - id: carmaker.Box
    backend: carmaker
    title: "CarMaker · Box"
    pages:
      Powertrain:
        - group: Motors
          fields:
            - [Motor, 150, kW]
            - [Frontal area, 2.2, "m²", estimate]
"""


def _glb(path, parts=None):
    """A binary glTF of (node name, material, positions (n, 3) in glTF axes, uvs or None)
    parts; by default a 'Body' triangle (paint), a 'Glass' triangle and a front 'Plate' quad."""
    if parts is None:
        tri = np.array([[0, 0, 0], [4, 0, 0], [0, 1.5, 0]], np.float32)
        quad = np.array([[4.01, 0.3, 0.15], [4.01, 0.3, -0.15], [4.01, 0.45, -0.15],     # facing +x
                         [4.01, 0.3, 0.15], [4.01, 0.45, -0.15], [4.01, 0.45, 0.15]], np.float32)
        uv = np.array([[0, 1], [1, 1], [1, 0], [0, 1], [1, 0], [0, 0]], np.float32)   # glTF v runs down
        parts = [("body", "Body", tri, None), ("glass", "Glass", tri + [0, 0, 1], None),
                 ("plate", "Plate", quad, uv)]
    binary, views, accessors, meshes = b"", [], [], []

    def add(arr, kind, ctype):
        nonlocal binary
        views.append({"buffer": 0, "byteOffset": len(binary), "byteLength": arr.nbytes})
        binary += arr.tobytes() + b"\0" * (-arr.nbytes % 4)
        accessors.append({"bufferView": len(views) - 1, "componentType": ctype, "count": len(arr), "type": kind})
        return len(accessors) - 1

    mats = []
    for _name, mat, pos, uv in parts:
        attrs = {"POSITION": add(np.asarray(pos, np.float32), "VEC3", 5126)}
        if uv is not None:
            attrs["TEXCOORD_0"] = add(np.asarray(uv, np.float32), "VEC2", 5126)
        ind = add(np.arange(len(pos), dtype=np.uint16), "SCALAR", 5123)
        if mat not in mats:
            mats.append(mat)
        meshes.append({"primitives": [{"attributes": attrs, "indices": ind, "material": mats.index(mat)}]})
    doc = {"asset": {"version": "2.0"}, "scene": 0, "scenes": [{"nodes": list(range(len(parts)))}],
           "nodes": [{"mesh": i, "name": p[0]} for i, p in enumerate(parts)], "meshes": meshes,
           "materials": [{"name": m, "pbrMetallicRoughness": {"baseColorFactor": [0.5, 0.5, 0.5, 1]}}
                         for m in mats],
           "buffers": [{"byteLength": len(binary)}], "bufferViews": views, "accessors": accessors}
    js = json.dumps(doc).encode()
    js += b" " * (-len(js) % 4)
    body = struct.pack("<I4s", len(js), b"JSON") + js + struct.pack("<I4s", len(binary), b"BIN\x00") + binary
    with open(path, "wb") as f:
        f.write(b"glTF" + struct.pack("<II", 2, 12 + len(body)) + body)


def _plate_png(path):
    """A 200 x 100 plate: left half red, right half blue, so its orientation shows on the car."""
    from PIL import Image
    a = np.zeros((100, 200, 3), np.uint8)
    a[:, :100] = (220, 0, 0)
    a[:, 100:] = (0, 0, 220)
    Image.fromarray(a).save(path)


@pytest.fixture
def cache(tmp_path, monkeypatch):
    monkeypatch.setenv("FIXS_VEHICLE_CACHE", str(tmp_path / "vehicles"))
    bundle = tmp_path / "vehicles" / "vehicle.acme.box" / "bundle"
    (bundle / "source").mkdir(parents=True)
    (bundle / "plate").mkdir()
    (bundle / "vehicle.yaml").write_text(MANIFEST, encoding="utf-8")
    _glb(bundle / "source" / "model.glb")
    _plate_png(bundle / "plate" / "plate.png")
    return tmp_path / "vehicles"


def test_listing_has_library_and_stock_cars(cache):
    doc = summary.listing(None, None, stock_picks=("vehicle.tesla.model3",))
    ids = [v["id"] for v in doc["vehicles"]]
    assert ids == ["vehicle.acme.box", "vehicle.tesla.model3"]
    box, stock = doc["vehicles"]
    assert box["cached"] and not box["stock"] and stock["stock"] and not stock["cached"]
    assert box["peak_torque"] == 400 and box["peak_power"] == pytest.approx(400 * 4000 * 2 * np.pi / 60 / 1000)
    assert box["colors"] == [[200, 10, 10], [10, 10, 200]]
    assert [d["id"] for d in box["datasets"]] == ["carla"]
    json.dumps(doc)                                   # the engine prints it as JSON


def test_carla_dataset_flags_placeholder_physics(cache):
    ds = summary.vehicle("vehicle.acme.box")["datasets"][0]
    body = {g["group"]: g["fields"] for g in ds["pages"]["Body"]}
    assert body["Mass"][0][:3] == ["Mass", 1800.0, "kg"] and body["Mass"][0][3] == "estimate"
    assert ds["pages"]["Battery & energy"] == [] and "no battery" in ds["notes"]["Battery & energy"]


def test_library_datasets_from_the_bundle_or_the_fetched_copy(cache):
    (cache / "vehicle.acme.box" / "datasets.yaml").write_text(DATASETS, encoding="utf-8")
    v = summary.vehicle("vehicle.acme.box")
    assert [d["id"] for d in v["datasets"]] == ["carla", "carmaker.Box"] and v["kpis"]["battery_kwh"] == 60
    (cache / "vehicle.acme.box" / "datasets.yaml").write_text("schema: 99\ndatasets: []\n", encoding="utf-8")
    assert [d["id"] for d in summary.vehicle("vehicle.acme.box")["datasets"]] == ["carla"]


def test_glb_reader_returns_triangles_in_blender_axes(cache):
    chunks, mats = preview.read_glb(str(cache / "vehicle.acme.box" / "bundle" / "source" / "model.glb"))
    assert [mats[c["material"]]["name"] for c in chunks] == ["Body", "Glass", "Plate"]
    tri = chunks[0]["P"][0]
    assert tri.shape == (3, 3) and np.allclose(tri[2], [0, 0, 1.5])   # glTF +Y became +Z
    assert np.allclose(chunks[2]["UV"][0], [[0, 0], [1, 0], [1, 1]])    # v flipped to run up


def test_render_caches_and_repaints_only_the_paint(cache):
    v = summary.vehicle("vehicle.acme.box")
    assert preview.can_render(v) and preview.cached(v) is None
    d = preview.render(v)
    assert preview.cached(v) == d
    red, blue = preview.compose(d, (220, 0, 0)), preview.compose(d, (0, 0, 220))
    m = np.asarray(__import__("PIL.Image", fromlist=["Image"]).open(os.path.join(d, "paint_mask.png"))) > 250
    solid = red[..., 3] == 255
    assert (m & solid).any()
    assert (red[m & solid][:, 0] > red[m & solid][:, 2]).all() and (blue[m & solid][:, 2] > blue[m & solid][:, 0]).all()
    other = solid & (np.asarray(__import__("PIL.Image", fromlist=["Image"]).open(os.path.join(d, "paint_mask.png"))) == 0)
    assert (red[other] == blue[other]).all()          # glass is not repainted


def test_a_shipped_preview_is_used_when_there_is_no_source(cache):
    v = summary.vehicle("vehicle.acme.box")
    shipped = preview.render(v, out_dir=os.path.join(v["bundle"], "preview"))
    os.remove(v["model_file"])
    v = summary.vehicle("vehicle.acme.box")
    assert not preview.can_render(v) and preview.cached(v) == shipped


def _plate_pixels(d, frame=None):
    z = np.load(os.path.join(d, "plate.npz" if frame is None else f"turntable/f{frame:02d}_plate.npz"))
    (r0, c0), cov = z["origin"], z["cov"]
    return r0, c0, cov


def test_the_plate_is_drawn_from_its_texture_and_reads_left_to_right(cache):
    v = summary.vehicle("vehicle.acme.box")
    d = preview.render(v)
    assert os.path.isfile(os.path.join(d, "plate.png"))
    r0, c0, cov = _plate_pixels(d)
    full = cov > 250
    assert full.sum() > 20
    img = preview.compose(d, (0, 200, 0))[r0:r0 + cov.shape[0], c0:c0 + cov.shape[1]]
    red = full & (img[..., 0] > img[..., 2] + 40)
    blue = full & (img[..., 2] > img[..., 0] + 40)
    assert red.any() and blue.any()
    cols = np.arange(cov.shape[1])[None, :].repeat(cov.shape[0], 0)
    assert cols[red].mean() < cols[blue].mean()       # the texture's left half on the viewer's left


def test_plate_text_changes_only_the_plate(cache):
    v = summary.vehicle("vehicle.acme.box")
    d = preview.render(v)
    own, typed = preview.compose(d, (0, 200, 0)), preview.compose(d, (0, 200, 0), "AB 12")
    r0, c0, cov = _plate_pixels(d)
    outside = np.ones(own.shape[:2], bool)
    outside[r0:r0 + cov.shape[0], c0:c0 + cov.shape[1]] = cov == 0
    assert (own[outside] == typed[outside]).all() and not (own == typed).all()


def test_custom_plate_replaces_the_main_characters():
    from PIL import Image, ImageDraw
    im = Image.new("RGB", (400, 200), (20, 30, 90))
    draw = ImageDraw.Draw(im)
    draw.rectangle((40, 12, 360, 30), fill=(240, 240, 240))          # a state-name band on top
    for x in (60, 150, 240):                                         # three big white characters
        draw.rectangle((x, 70, x + 60, 150), fill=(245, 245, 245))
    tex = np.asarray(im)
    ink, (x0, y0, x1, y1) = preview._text_layout(tex)
    assert ink.min() > 200 and x0 <= 60 and x1 >= 300 and y0 <= 70 and y1 >= 150 and y0 > 30
    out = preview.custom_plate(tex, "x-9")
    assert (out[:40] == tex[:40]).all()                             # the top band is kept
    assert not (out[60:160] == tex[60:160]).all()
    assert preview.clean_plate_text("  ab  c-9!é ") == "AB C-9" and preview.clean_plate_text("!!") is None
    assert preview.clean_plate_text("ABCDEFGHIJ") == "ABCDEFGH"


def test_turntable_renders_front_first_resumes_and_caches(cache):
    v = summary.vehicle("vehicle.acme.box")
    assert preview.frame_order(6) == [0, 1, 5, 2, 4, 3]
    assert sorted(preview.frame_order(24)) == list(range(24))
    seen = []
    d = preview.render_turntable(v, frames=4, progress=lambda done, total: seen.append((done, total)))
    assert seen == [(1, 4), (2, 4), (3, 4), (4, 4)]
    assert preview.turntable(v) == (d, [0, 1, 2, 3], 4)
    assert preview.compose(d, (200, 0, 0), frame=2).shape == (preview.TURN_SIZE[1], preview.TURN_SIZE[0], 4)
    seen.clear()
    preview.render_turntable(v, frames=4, progress=lambda done, total: seen.append(done))
    assert seen == []                                               # nothing left to render
    meta = os.path.join(d, "turntable", "meta.json")
    doc = json.load(open(meta, encoding="utf-8"))
    doc["done"] = [0, 1]
    json.dump(doc, open(meta, "w", encoding="utf-8"))
    preview.render_turntable(v, frames=4, progress=lambda done, total: seen.append(done))
    assert seen == [3, 4]                                           # an interrupted render resumes
    doc = json.load(open(meta, encoding="utf-8"))
    doc["version"] = preview.VERSION - 1
    json.dump(doc, open(meta, "w", encoding="utf-8"))
    assert preview.turntable(v) is None                             # an older renderer's frames are redone


def test_one_scale_for_every_turntable_frame(monkeypatch):
    lo, hi = np.array([-2.0, -1.0, 0.0]), np.array([2.0, 1.0, 1.5])     # a 4 m x 2 m box
    c = np.array([[x, y, z] for x in (0, 1) for y in (0, 1) for z in (0, 1)], float) * (hi - lo) + lo
    faces = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1),
             (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    P = c[np.array(faces)]
    scene = {"P": P, "C": np.full((len(P), 3), 0.5), "kind": np.zeros(len(P), np.uint8),
             "UV": np.zeros((len(P), 3, 2)), "cull": np.zeros(len(P), bool), "plate_texture": None}
    monkeypatch.setattr(preview, "AZIMUTH", 0.0)
    fit = preview.turntable_fit(scene, frames=4)
    side, end = (np.ptp(np.nonzero(np.asarray(preview._raster(scene, az, preview.TURN_SIZE, fit)[0])[..., 3])[1])
                 for az in (0.0, 90.0))
    assert side / end == pytest.approx(2.0, rel=0.03)               # not each fitted to the frame


def test_an_older_still_is_shown_but_rendered_again(cache):
    v = summary.vehicle("vehicle.acme.box")
    d = preview.render(v)
    preview.render_turntable(v, frames=preview.TURN_FRAMES)
    assert not preview.needs_render(v)
    meta = os.path.join(d, "meta.json")
    doc = json.load(open(meta, encoding="utf-8"))
    doc["version"] = 2
    json.dump(doc, open(meta, "w", encoding="utf-8"))
    assert preview.cached(v) == d and preview.needs_render(v)


def _plates(folder):
    """Two state backgrounds as the library ships them: plates.json + images."""
    from PIL import Image
    os.makedirs(folder, exist_ok=True)
    Image.new("RGB", (600, 300), (24, 35, 81)).save(os.path.join(folder, "TN.jpg"))
    Image.new("RGB", (600, 300), (230, 238, 246)).save(os.path.join(folder, "IL.jpg"))
    doc = {"schema": 1, "plates": {
        "TN": {"name": "Tennessee", "file": "TN.jpg", "box": [0.05, 0.33, 0.95, 0.76], "gap": [0.37, 0.52],
               "ink": [242, 242, 242]},
        "IL": {"name": "Illinois", "file": "IL.jpg", "box": [0.06, 0.33, 0.94, 0.78], "ink": [98, 48, 70],
               "emboss": True},
        "XX": {"name": "Nowhere", "file": "XX.jpg", "box": [0, 0, 1, 1]}}}
    json.dump(doc, open(os.path.join(folder, "plates.json"), "w", encoding="utf-8"))


def test_state_plates_are_the_library_backgrounds_with_the_text(cache):
    assert preview.plate_spec(None) == (None, None) and preview.plate_spec("ab") == ("AB", None)
    assert preview.plate_spec({"text": "x 1", "style": "IL"}) == ("X 1", "IL")
    assert preview.plate_spec({"text": None, "style": "Atlantis"}) == (None, None)
    plain = preview.styled_plate("generic", "AAA")
    assert (preview.styled_plate("TN", "AAA") == plain).all()          # no backgrounds yet: plain
    assert preview.available_styles() == ["generic"]
    _plates(str(cache / "plates"))
    assert preview.available_styles() == ["generic", "IL", "TN"]     # XX: no image, not a style
    a, b = preview.styled_plate("TN", "AAA 111"), preview.styled_plate("TN", "BBB 222")
    assert a.shape == (preview.PLATE_SIZE[1], preview.PLATE_SIZE[0], 3) and not (a == b).all()
    assert (a[:int(0.3 * a.shape[0])] == b[:int(0.3 * b.shape[0])]).all()     # only the box changes
    mid = a[int(0.4 * a.shape[0]):int(0.7 * a.shape[0]), int(0.40 * a.shape[1]):int(0.49 * a.shape[1])]
    assert (np.abs(mid.astype(int) - (24, 35, 81)).sum(-1) < 30).all()  # the gap stays clear
    assert (a[0, 0] == (24, 35, 81)).all() or np.abs(a[0, 0].astype(int) - (24, 35, 81)).sum() < 12
    assert not (preview.styled_plate("IL", "AAA") == a).all()
    v = summary.vehicle("vehicle.acme.box")
    d = preview.render(v)
    assert (preview.plate_image(d, {"text": "AAA 111", "style": "TN"}) == a).all()
    own = preview.compose(d, None)
    assert not (preview.compose(d, None, {"text": None, "style": "GA"}) == own).all()
