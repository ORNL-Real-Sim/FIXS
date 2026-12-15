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
    import carla_env_setup as env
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
    import carla_env_setup as env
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
