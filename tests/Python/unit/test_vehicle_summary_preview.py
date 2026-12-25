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


def _glb(path):
    """A two-triangle binary glTF: one 'Body' triangle (paint), one 'Glass' triangle."""
    pos = np.array([[0, 0, 0], [4, 0, 0], [0, 1.5, 0], [0, 0, 1], [4, 0, 1], [0, 1.5, 1]], np.float32)
    idx = np.array([0, 1, 2, 0, 1, 2], dtype=np.uint16)
    binary = pos.tobytes() + idx.tobytes()
    doc = {"asset": {"version": "2.0"}, "scene": 0, "scenes": [{"nodes": [0, 1]}],
           "nodes": [{"mesh": 0, "name": "body"}, {"mesh": 1, "name": "glass"}],
           "meshes": [{"primitives": [{"attributes": {"POSITION": 0}, "indices": 1, "material": 0}]},
                      {"primitives": [{"attributes": {"POSITION": 2}, "indices": 3, "material": 1}]}],
           "materials": [{"name": "Body", "pbrMetallicRoughness": {"baseColorFactor": [0.5, 0.5, 0.5, 1]}},
                         {"name": "Glass"}],
           "buffers": [{"byteLength": len(binary)}],
           "bufferViews": [{"buffer": 0, "byteOffset": 0, "byteLength": 36},
                           {"buffer": 0, "byteOffset": 72, "byteLength": 6},
                           {"buffer": 0, "byteOffset": 36, "byteLength": 36},
                           {"buffer": 0, "byteOffset": 78, "byteLength": 6}],
           "accessors": [{"bufferView": 0, "componentType": 5126, "count": 3, "type": "VEC3"},
                         {"bufferView": 1, "componentType": 5123, "count": 3, "type": "SCALAR"},
                         {"bufferView": 2, "componentType": 5126, "count": 3, "type": "VEC3"},
                         {"bufferView": 3, "componentType": 5123, "count": 3, "type": "SCALAR"}]}
    js = json.dumps(doc).encode()
    js += b" " * (-len(js) % 4)
    binary += b"\0" * (-len(binary) % 4)
    body = struct.pack("<I4s", len(js), b"JSON") + js + struct.pack("<I4s", len(binary), b"BIN\x00") + binary
    with open(path, "wb") as f:
        f.write(b"glTF" + struct.pack("<II", 2, 12 + len(body)) + body)


@pytest.fixture
def cache(tmp_path, monkeypatch):
    monkeypatch.setenv("FIXS_VEHICLE_CACHE", str(tmp_path / "vehicles"))
    bundle = tmp_path / "vehicles" / "vehicle.acme.box" / "bundle"
    (bundle / "source").mkdir(parents=True)
    (bundle / "vehicle.yaml").write_text(MANIFEST, encoding="utf-8")
    _glb(bundle / "source" / "model.glb")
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
    assert [mats[c["material"]]["name"] for c in chunks] == ["Body", "Glass"]
    tri = chunks[0]["P"][0]
    assert tri.shape == (3, 3) and np.allclose(tri[2], [0, 0, 1.5])   # glTF +Y became +Z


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
