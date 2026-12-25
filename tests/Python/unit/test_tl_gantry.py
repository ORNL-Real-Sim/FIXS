"""Mast arms from tl_gantry.py: every head hangs from its approach's arm, heads move only
along their road, posts stand off the road, the table stays readable by both syncs,
and a changed table makes place_tls re-place.

    python -m pytest tests/Python/unit/test_tl_gantry.py
"""
from __future__ import annotations

import csv
import math
import os
import sys

import pytest

HERE = os.path.dirname(__file__)
REPO = os.path.normpath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, os.path.join(REPO, "Carla", "utils"))
sys.path.insert(0, os.path.join(REPO, "Carla"))
sys.path.insert(0, os.path.join(REPO, "scripts", "cosim"))
pytest.importorskip("shapely")
pytest.importorskip("pandas")
import extract_sumo_tls_as_table as gen  # noqa: E402
import tl_gantry  # noqa: E402

# Kept beside the tests: the unit-test CI checks out only tests/Python of tests/.
NETS = [os.path.join(HERE, "tl_gantry_nets", "ShallowfordRd_RL.net.xml"),
        os.path.join(HERE, "tl_gantry_nets", "junction.net.xml")]


def _rows(path):
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


@pytest.fixture(params=NETS, ids=["shallowford", "junction"])
def tables(request, tmp_path):
    net = request.param
    plain = gen.generate_table(net, str(tmp_path / "plain.csv"), gantry=False)
    with_arms = gen.generate_table(net, str(tmp_path / "tl_table.csv"))
    return net, _rows(plain), _rows(with_arms), _rows(tl_gantry.gantry_table_path(with_arms))


def test_same_rows_and_sync_columns_first(tables):
    _, plain, arms, _ = tables
    assert len(plain) == len(arms) > 0
    assert list(arms[0])[:6] == gen.TABLE_COLUMNS  # the C++ sync reads these by position
    assert [(r["junction_id"], r["link_id"]) for r in plain] == [(r["junction_id"], r["link_id"]) for r in arms]


def test_every_head_on_its_arm_and_moved_only_along_the_road(tables):
    _, plain, arms, gantries = tables
    by_id = {g["approach_id"]: g for g in gantries}
    assert {r["approach_id"] for r in arms} == set(by_id)
    for before, after in zip(plain, arms):
        g = by_id[after["approach_id"]]
        th = math.radians(float(g["heading_deg"]))
        d, r = (math.cos(th), math.sin(th)), (math.sin(th), -math.cos(th))
        px, py = float(g["post_x"]), float(g["post_y"])
        hx, hy = float(after["x"]), float(after["y"])
        # On the arm line, between the post and the arm's end (table is rounded to mm).
        assert abs((hx - px) * d[0] + (hy - py) * d[1]) < 0.01
        ex, ey = float(g["arm_end_x"]), float(g["arm_end_y"])
        span = math.hypot(ex - px, ey - py)
        assert math.hypot(hx - px, hy - py) <= span + 0.01
        # Across the road it stays over its lane.
        dx, dy = hx - float(before["x"]), hy - float(before["y"])
        assert abs(dx * r[0] + dy * r[1]) < 0.01


def test_posts_stand_off_the_road(tables):
    net, _, _, gantries = tables
    lanes, polys = tl_gantry.load_net(net)
    road = tl_gantry.Road(polys)
    for g in gantries:
        if g["post_mode"] == "curb":
            assert road.clear(float(g["post_x"]), float(g["post_y"]), tl_gantry.DEFAULTS["clear_m"] - 1e-3)


def test_output_is_deterministic(tmp_path):
    a = gen.generate_table(NETS[0], str(tmp_path / "a.csv"))
    b = gen.generate_table(NETS[0], str(tmp_path / "b.csv"))
    for x, y in ((a, b), (tl_gantry.gantry_table_path(a), tl_gantry.gantry_table_path(b))):
        with open(x, "rb") as fa, open(y, "rb") as fb:
            assert fa.read() == fb.read()


def test_no_gantry_removes_a_stale_gantry_table(tmp_path):
    out = gen.generate_table(NETS[0], str(tmp_path / "t.csv"))
    assert os.path.isfile(tl_gantry.gantry_table_path(out))
    gen.generate_table(NETS[0], out, gantry=False)
    assert not os.path.isfile(tl_gantry.gantry_table_path(out))
    assert "approach_id" not in _rows(out)[0]


def test_heads_face_back_up_their_lane():
    # A lane ending in a short kink: the head faces along the last 10 m, not the kink.
    shape = [(0.0, 0.0), (20.0, 0.0), (20.3, 0.3)]

    def off(a, b):
        return abs((math.degrees(a) - b + 180.0) % 360.0 - 180.0)
    assert off(tl_gantry.lane_facing(shape, 10.0), 180.0) < 3.0
    assert off(tl_gantry.lane_facing(shape, 0.01), -135.0) < 1.0


def test_cached_table_follows_the_net(tmp_path, monkeypatch, capsys):
    import shutil
    import env_setup as env
    import run_cosim
    monkeypatch.setattr(env, "CONFIG_PATH", str(tmp_path / "fixs" / "carla.json"))
    net = tmp_path / "scn" / "junction.net.xml"
    net.parent.mkdir()
    shutil.copy(NETS[1], net)
    cfg = net.parent / "junction.sumocfg"
    cfg.write_text('<configuration><input><net-file value="junction.net.xml"/></input></configuration>',
                   encoding="utf-8")

    def resolve(force=False):
        capsys.readouterr()
        path = run_cosim.resolve_tl_table(str(cfg), force=force, cache_name="m")
        return path, capsys.readouterr().out

    table, out = resolve()
    assert "generated from" in out and os.path.isfile(table + ".source")
    assert "cached" in resolve()[1]
    net.write_text(net.read_text(encoding="utf-8").replace("<net ", "<net  ", 1), encoding="utf-8")
    assert "regenerating" in resolve()[1]                 # the library shipped a new net
    assert "cached" in resolve()[1]
    assert "generated from" in resolve(force=True)[1]     # --reimport


def test_maps_not_placed_here_keep_the_layout_they_were_placed_with(tmp_path, monkeypatch):
    # A packaged CARLA runs heads cooked elsewhere: it gets the pre-arm layout, cached apart
    # from the source build's, unless the cooked map ships the table it was placed from.
    import shutil
    import env_setup as env
    import import_map
    import run_cosim
    monkeypatch.setattr(env, "CONFIG_PATH", str(tmp_path / "fixs" / "carla.json"))
    net = tmp_path / "scn" / "junction.net.xml"
    net.parent.mkdir()
    shutil.copy(NETS[1], net)
    cfg = net.parent / "junction.sumocfg"
    cfg.write_text('<configuration><input><net-file value="junction.net.xml"/></input></configuration>',
                   encoding="utf-8")

    arms = run_cosim.resolve_tl_table(str(cfg), cache_name="m")
    plain = run_cosim.resolve_tl_table(str(cfg), cache_name="m", gantry=False)
    assert arms != plain and os.path.isfile(arms)
    assert "approach_id" in _rows(arms)[0] and "approach_id" not in _rows(plain)[0]
    expected = gen.generate_table(NETS[1], str(tmp_path / "ref.csv"), gantry=False)
    assert _rows(plain) == _rows(expected)

    packaged = {"mode": "packaged", "carla_root": str(tmp_path / "carla")}
    assert run_cosim.shipped_tl_table(packaged, "m") is None
    shipped = os.path.join(import_map.cooked_content_dir(packaged["carla_root"], "m", mode="packaged"),
                           "tl_table.csv")
    os.makedirs(os.path.dirname(shipped))
    shutil.copy(arms, shipped)
    assert run_cosim.shipped_tl_table(packaged, "m") == shipped
    assert run_cosim.shipped_tl_table({"mode": "source", "carla_root": packaged["carla_root"]}, "m") is None


def test_changed_table_means_not_placed(tmp_path, monkeypatch):
    import place_tls
    marker = tmp_path / "marker"
    monkeypatch.setattr(place_tls, "tls_marker", lambda root, name: str(marker))
    table = gen.generate_table(NETS[1], str(tmp_path / "tl_table.csv"))
    digest = place_tls.table_digest(table)

    marker.write_text("placed\n", encoding="utf-8")
    assert place_tls.tls_placed("root", "m") is True                  # no inputs to compare
    assert place_tls.tls_placed("root", "m", table=digest) is False   # placed before tables were recorded

    marker.write_text(f"placed\ntable={digest}\n", encoding="utf-8")
    assert place_tls.tls_placed("root", "m", table=digest) is True
    with open(tl_gantry.gantry_table_path(table), "a", encoding="utf-8") as f:
        f.write("\n")                                                 # arms changed
    assert place_tls.tls_placed("root", "m", table=place_tls.table_digest(table)) is False


def _xy(rows, *keys):
    return [tuple(round(float(r[k]), 3) for k in keys) for r in rows]


def test_tls_id_need_not_be_the_junction_id(tmp_path):
    # netconvert can give a signal controller an id its junction does not have (McLean's 322 runs 296)
    import re
    text = open(NETS[0], encoding="utf-8").read()
    renamed = re.sub(r'( tl=")([^"]+)"', r'\1TLS_\2"', re.sub(r'(<tlLogic id=")([^"]+)"', r'\1TLS_\2"', text))
    net = tmp_path / "renamed.net.xml"
    net.write_text(renamed, encoding="utf-8")
    orig = gen.generate_table(NETS[0], str(tmp_path / "orig.csv"))
    ren = gen.generate_table(str(net), str(tmp_path / "ren.csv"))
    a, b = _rows(orig), _rows(ren)
    assert [r["junction_id"] for r in b] == ["TLS_" + r["junction_id"] for r in a]
    assert _xy(a, "x", "y", "z", "heading") == _xy(b, "x", "y", "z", "heading")
    ga, gb = _rows(tl_gantry.gantry_table_path(orig)), _rows(tl_gantry.gantry_table_path(ren))
    assert _xy(ga, "post_x", "post_y", "arm_end_x", "arm_end_y") == _xy(gb, "post_x", "post_y", "arm_end_x", "arm_end_y")


def test_look_ahead_reaches_across_a_junction_wider_than_it(tmp_path):
    # with a 2 m look-ahead every lane's line stops inside the junction; heads still land on the far side
    full = gen.generate_table(NETS[1], str(tmp_path / "full.csv"), gantry=False)
    short = gen.generate_table(NETS[1], str(tmp_path / "short.csv"), gantry=False, extend_back=2.0)
    assert _xy(_rows(full), "x", "y") == _xy(_rows(short), "x", "y")


def _lane_ends(net):
    import xml.etree.ElementTree as ET
    out = {}
    for ln in ET.parse(net).getroot().iter("lane"):
        pts = [tuple(map(float, p.split(",")[:2])) for p in ln.get("shape").split()]
        out[ln.get("id")] = (pts[-2], pts[-1])
    return out


@pytest.mark.parametrize("net", NETS, ids=["shallowford", "junction"])
def test_far_side_heads_are_capped_past_the_stop_line(net):
    groups, _ = gen.parse_sumo_tls_from_netxml(net)
    uncapped, _ = gen.parse_sumo_tls_from_netxml(net, far_side_cap_m=1e9)
    flat = lambda g: [(h.x, h.y) for grp in g.values() for hs in grp.traffic_lights.values() for h in hs]
    assert flat(groups) == flat(uncapped)          # these nets' far sides are within the default cap
    capped, _ = gen.parse_sumo_tls_from_netxml(net, far_side_cap_m=5.0)
    ends = _lane_ends(net)
    past = []
    for grp in capped.values():
        for hs in grp.traffic_lights.values():
            for h in hs:
                (x1, y1), (x2, y2) = ends[h.link[0]]
                n = math.hypot(x2 - x1, y2 - y1)
                past.append(((h.x - x2) * (x2 - x1) + (h.y - y2) * (y2 - y1)) / n)
    assert past and max(past) <= 5.0 + 1e-6


class _Head:
    def __init__(self, x, y):
        self.x, self.y, self.z, self.link = x, y, 0.0, ("l_0",)


def test_post_goes_left_when_the_right_is_paved_too_far():
    # driving +x, so the driver's right is -y: pavement from y=-60 to y=4.5 leaves the left curb at y>4.5
    from shapely.geometry import box
    heads = [(0, _Head(0.0, 0.0), 0.0), (1, _Head(0.0, 3.5), 0.0)]
    ap = dict(heads=heads, heading=0.0)
    tl_gantry.layout_approach(ap, tl_gantry.Road([box(-50, -60, 50, 4.5)]), dict(tl_gantry.DEFAULTS))
    assert ap["post_mode"] == "curb_left"
    assert ap["post"][1] > 4.5 and ap["arm_end"][1] < 0.0
    assert ap["arm_len_m"] == pytest.approx(abs(ap["post"][1] - ap["arm_end"][1]))


def _geojson_square(net, cx, cy, half, path):
    """A RoadRunner-style GeoJSON with one Junction square (SUMO frame) around (cx, cy)."""
    import json
    import xml.etree.ElementTree as ET
    from pyproj import Transformer
    loc = ET.parse(net).getroot().find("location")
    ox, oy = map(float, loc.get("netOffset").split(","))
    to_ll = Transformer.from_crs(loc.get("projParameter"), "EPSG:4326", always_xy=True)
    ring = [to_ll.transform(x - ox, y - oy) for x, y in
            ((cx - half, cy - half), (cx + half, cy - half), (cx + half, cy + half), (cx - half, cy + half), (cx - half, cy - half))]
    feats = [{"type": "Feature", "properties": {"Type": "Junction"},
              "geometry": {"type": "MultiPolygon", "coordinates": [[[list(p) for p in ring]]]}},
             {"type": "Feature", "properties": {"Type": "Surface"},   # grass: must not count as road
              "geometry": {"type": "MultiPolygon", "coordinates": [[[list(p) for p in ring]]]}}]
    with open(path, "w", encoding="utf-8") as f:
        json.dump({"type": "FeatureCollection", "features": feats}, f)
    return str(path)


def test_posts_keep_off_roadrunner_junction_areas(tmp_path):
    pytest.importorskip("pyproj")
    from shapely.geometry import Point
    base = _rows(tl_gantry.gantry_table_path(gen.generate_table(NETS[0], str(tmp_path / "base.csv"))))
    g = next(r for r in base if r["post_mode"] == "curb")
    px, py = float(g["post_x"]), float(g["post_y"])
    paved = _geojson_square(NETS[0], px, py, 3.0, tmp_path / "map.geojson")
    with_paved = _rows(tl_gantry.gantry_table_path(
        gen.generate_table(NETS[0], str(tmp_path / "paved.csv"), paved=paved)))
    moved = next(r for r in with_paved if r["approach_id"] == g["approach_id"])
    assert moved["post_mode"] in ("curb", "curb_left")
    _, polys = tl_gantry.load_net(NETS[0], paved)
    assert len(polys) == len(tl_gantry.load_net(NETS[0])[1]) + 1     # the Junction only, not the Surface
    assert polys[-1].distance(Point(float(moved["post_x"]), float(moved["post_y"]))) >= tl_gantry.DEFAULTS["clear_m"] - 1e-3


def test_no_projection_means_no_paved_areas(tmp_path, capsys):
    # junction.net.xml has projParameter="!": nothing to place lon/lat by, so the GeoJSON is skipped
    path = tmp_path / "map.geojson"
    path.write_text('{"type":"FeatureCollection","features":[]}', encoding="utf-8")
    assert len(tl_gantry.load_net(NETS[1], str(path))[1]) == len(tl_gantry.load_net(NETS[1])[1])
    assert "no projection" in capsys.readouterr().out


def test_cached_table_follows_the_map_geojson(tmp_path, monkeypatch, capsys):
    import shutil
    import env_setup as env
    import run_cosim
    monkeypatch.setattr(env, "CONFIG_PATH", str(tmp_path / "fixs" / "carla.json"))
    net = tmp_path / "scn" / "junction.net.xml"
    net.parent.mkdir()
    shutil.copy(NETS[1], net)
    cfg = net.parent / "junction.sumocfg"
    cfg.write_text('<configuration><input><net-file value="junction.net.xml"/></input></configuration>',
                   encoding="utf-8")
    run_cosim.resolve_tl_table(str(cfg), cache_name="m")
    geo = tmp_path / "fixs" / "maps" / "m" / "carla" / "m.geojson"
    geo.parent.mkdir(parents=True)
    geo.write_text('{"type":"FeatureCollection","features":[]}', encoding="utf-8")
    real_find_spec = run_cosim.importlib.util.find_spec
    monkeypatch.setattr(run_cosim.importlib.util, "find_spec",
                        lambda name, *a: None if name == "pyproj" else real_find_spec(name, *a))
    capsys.readouterr()
    run_cosim.resolve_tl_table(str(cfg), cache_name="m")
    out = capsys.readouterr().out
    assert "pyproj is not installed" in out and "cached" in out       # GeoJSON unusable: same table as before
    monkeypatch.setattr(run_cosim.importlib.util, "find_spec", real_find_spec)
    pytest.importorskip("pyproj")
    run_cosim.resolve_tl_table(str(cfg), cache_name="m")
    assert "regenerating" in capsys.readouterr().out                  # pyproj installed: the GeoJSON now counts
    run_cosim.resolve_tl_table(str(cfg), cache_name="m")
    assert "cached" in capsys.readouterr().out
