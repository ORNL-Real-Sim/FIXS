"""The FIXS window's map view and route editor (#78): the OpenDRIVE reader, routing on
the SUMO network, and run_cosim --ego-route.

The xodr and engine tests need nothing installed beyond the FIXS env; routing needs
sumolib, the Qt test PySide6, and the Roosevelt tests the cached roosevelt_ring bundle
(~/.fixs/maps/roosevelt_ring) - each skips when its piece is missing."""
import json
import math
import os
import sys
import types

import pytest

ROOT = os.path.join(os.path.dirname(__file__), "..", "..", "..")
sys.path.insert(0, os.path.join(ROOT, "scripts", "cosim"))
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from gui import routing, tiles, xodr  # noqa: E402

SIMPLE_LOOP = os.path.join(ROOT, "tests", "Vissim", "SimpleEcho", "simple_loop.xodr")
JUNCTION_LOOP = os.path.join(ROOT, "tests", "Vissim", "SimpleEcho", "simple_loop_elevation.xodr")
RING = os.path.expanduser("~/.fixs/maps/roosevelt_ring")
RING_XODR = os.path.join(RING, "carla", "roosevelt_ring.xodr")
RING_NET = os.path.join(RING, "sumo", "roosevelt_ring.net.xml")
needs_ring = pytest.mark.skipif(not (os.path.isfile(RING_XODR) and os.path.isfile(RING_NET)),
                                reason="roosevelt_ring bundle not cached here")


def _xodr(tmp_path, geometry, length, marks="solid"):
    """A one-road xodr with one geometry element and one 3.5 m right driving lane."""
    p = tmp_path / "one.xodr"
    p.write_text(f"""<?xml version="1.0"?>
<OpenDRIVE><header revMajor="1" revMinor="4"/>
<road id="1" length="{length}" junction="-1">
 <planView><geometry s="0" x="0" y="0" hdg="0" length="{length}">{geometry}</geometry></planView>
 <lanes><laneSection s="0">
  <center><lane id="0" type="none"><roadMark sOffset="0" type="{marks}" color="yellow"/></lane></center>
  <right><lane id="-1" type="driving"><width sOffset="0" a="3.5" b="0" c="0" d="0"/>
   <roadMark sOffset="0" type="broken" color="standard"/></lane></right>
 </laneSection></lanes>
</road></OpenDRIVE>""")
    return str(p)


def _ends(tmp_path, geometry, length):
    import xml.etree.ElementTree as ET
    m = xodr.load(_xodr(tmp_path, geometry, length))
    pv = ET.parse(m.path).getroot().find("road/planView")
    s, x, y, h = xodr.reference_line(pv, ds=0.25)
    return x[-1], y[-1], h[-1], m


# --------------------------------------------------------------------------- #
# OpenDRIVE reader
# --------------------------------------------------------------------------- #
def test_line_and_lane_polygon(tmp_path):
    x, y, h, m = _ends(tmp_path, "<line/>", 50)
    assert (x, y, h) == pytest.approx((50, 0, 0), abs=1e-9)
    (typ, poly), = m.lanes
    assert typ == "driving"
    assert poly[:, 1].min() == pytest.approx(-3.5) and poly[:, 1].max() == pytest.approx(0)


def test_arc_quarter_circle_ends_where_it_should(tmp_path):
    R = 20.0
    x, y, h, _ = _ends(tmp_path, f'<arc curvature="{1 / R}"/>', math.pi / 2 * R)
    assert (x, y, h) == pytest.approx((R, R, math.pi / 2), abs=1e-6)


def test_constant_spiral_equals_the_arc(tmp_path):
    R = 20.0
    x, y, _h, _ = _ends(tmp_path, f'<spiral curvStart="{1 / R}" curvEnd="{1 / R}"/>', math.pi / 2 * R)
    assert (x, y) == pytest.approx((R, R), abs=0.02)


def test_param_poly3_normalized_and_arclength(tmp_path):
    L = 30.0
    for rng, b in (("normalized", L), ("arcLength", 1.0)):
        g = f'<paramPoly3 aU="0" bU="{b}" cU="0" dU="0" aV="0" bV="0" cV="0" dV="0" pRange="{rng}"/>'
        x, y, h, _ = _ends(tmp_path, g, L)
        assert (x, y, h) == pytest.approx((L, 0, 0), abs=1e-9)


def test_marks_solid_and_broken_dashes(tmp_path):
    m = xodr.load(_xodr(tmp_path, "<line/>", 60))
    yellow = [p for c, p in m.marks if c == "yellow"]
    white = [p for c, p in m.marks if c == "white"]
    assert len(yellow) == 1                          # solid centre line, one piece
    assert len(white) == 5                           # 60 m of 3 m dash + 9 m gap
    assert all(3.5 > math.dist(p[0], p[-1]) >= 1.9 for p in white)   # quantized by the 1 m sampling


def test_committed_loop_closes():
    m = xodr.load(SIMPLE_LOOP)
    assert m.roads >= 1 and m.lanes and m.geo is None
    xmin, ymin, xmax, ymax = m.bounds()
    assert xmax - xmin == pytest.approx(206, abs=8) and ymax - ymin == pytest.approx(206, abs=8)


def test_junction_loop_reads():
    m = xodr.load(JUNCTION_LOOP)
    assert m.roads > 1 and m.lanes


def test_not_opendrive(tmp_path):
    p = tmp_path / "x.xodr"
    p.write_text("<foo/>")
    with pytest.raises(xodr.XodrError):
        xodr.load(str(p))


@needs_ring
def test_roosevelt_is_georeferenced_onto_chicago():
    pytest.importorskip("pyproj")
    m = xodr.load(RING_XODR)
    assert m.roads == 413 and len(m.lanes) > 400 and m.crosswalks
    lon, lat = m.to_lonlat([[0, 1000]])[0]
    assert -87.66 < lon < -87.60 and 41.85 < lat < 41.88


# --------------------------------------------------------------------------- #
# tiles
# --------------------------------------------------------------------------- #
def test_tile_math_round_trip():
    x, y = tiles.merc(-87.64, 41.866)
    z = 16
    (tx, ty), = tiles.tiles_for(x, y, x + 1, y + 1, z)
    x0, y0, x1, y1 = tiles.tile_bounds(z, tx, ty)
    assert x0 <= x <= x1 and y0 <= y <= y1
    assert tiles.zoom_for(tiles.tile_size_m(z) / 256, "osm") == z


# --------------------------------------------------------------------------- #
# routing
# --------------------------------------------------------------------------- #
@needs_ring
def test_two_clicks_give_the_eb_route():
    pytest.importorskip("sumolib")
    net = routing.RouteNetwork(RING_NET)
    edges = net.shortest("-e3", "-e120")
    assert len(edges) == 21 and edges[0] == "-e3" and edges[-1] == "-e120"
    assert net.connected(edges)
    lane, points = net.route_points(edges)
    assert lane == 1 and points[0] == [0.5, 1062.8]


@needs_ring
def test_via_route_and_dead_end():
    pytest.importorskip("sumolib")
    net = routing.RouteNetwork(RING_NET)
    assert net.route(["-e64", "-e66", "-e71"]) == ["-e64", "-e63", "-e66", "-e68", "-e71"]
    assert net.route(["-e3", "-e71", "-e120"]) is None        # -e71 leads out of the network


@needs_ring
def test_snap_and_route_file_round_trip(tmp_path):
    pytest.importorskip("sumolib")
    net = routing.RouteNetwork(RING_NET)
    eid, (px, py), d = net.snap(800, 1065)
    assert eid in net.edges and d < 15
    pins = [{"kind": "end", "edge": "-e120", "x": 0, "y": 0},
            {"kind": "start", "edge": "-e3", "x": 0, "y": 0}]
    route = net.make_route("roosevelt_ring", pins)
    path = route.save(str(tmp_path / "r.json"))
    back = routing.EgoRoute.load(path)
    assert back.edges == route.edges and back.map == "roosevelt_ring" and back.points
    with pytest.raises(routing.RouteError):
        net.make_route("roosevelt_ring", pins[:1])


# --------------------------------------------------------------------------- #
# run_cosim --ego-route
# --------------------------------------------------------------------------- #
@pytest.fixture
def rc():
    import run_cosim
    return run_cosim


def _route_file(tmp_path, map_name="roosevelt_ring"):
    p = tmp_path / "route.json"
    p.write_text(json.dumps({"map": map_name, "edges": ["a", "b"], "points": [[0, 0], [1, 1]]}))
    return str(p)


def test_ego_route_arg(tmp_path, rc):
    assert rc._ego_route_arg("none") is None and rc._ego_route_arg("") is None
    assert rc._ego_route_arg(_route_file(tmp_path)) == os.path.abspath(_route_file(tmp_path))
    bad = tmp_path / "bad.json"
    bad.write_text("{}")
    with pytest.raises(SystemExit):
        rc._ego_route_arg(str(bad))


def test_ego_route_needs_an_app_that_takes_it(tmp_path, rc, monkeypatch):
    path = _route_file(tmp_path)
    monkeypatch.delenv("COSIM_EGO_ROUTE", raising=False)
    assert rc.ego_route_for_run(path, {"id": "x"}, "roosevelt_ring") is None
    assert "COSIM_EGO_ROUTE" not in os.environ
    assert rc.ego_route_for_run(path, {"id": "x", "custom_route": True}, "other_map") is None
    route = rc.ego_route_for_run(path, {"id": "x", "custom_route": True}, "roosevelt_ring")
    assert route["edges"] == ["a", "b"] and os.environ["COSIM_EGO_ROUTE"] == path
    assert rc.ego_route_for_run(None, {"id": "x", "custom_route": True}, "m") is None
    assert "COSIM_EGO_ROUTE" not in os.environ


def test_ego_route_overlay_only_for_carla_scenarios(tmp_path, rc):
    carla = tmp_path / "c.yaml"
    carla.write_text("CarlaSetup:\n  EnableCosimulation: true\n")
    sumo = tmp_path / "s.yaml"
    sumo.write_text("SimulationSetup:\n  EnableRealSim: true\n")
    route = {"edges": ["a"], "points": [[0, 0], [1, 1]]}
    assert rc.ego_route_overlay(route, str(carla)) == {"CarlaSetup": {"EgoRoutePoints": [[0, 0], [1, 1]]}}
    assert rc.ego_route_overlay(route, str(sumo)) == {}
    assert rc.ego_route_overlay(None, str(carla)) == {}


def test_apply_cli_saves_and_clears_the_route(tmp_path, rc):
    path = _route_file(tmp_path)
    args = rc.build_parser().parse_args(["--ego-route", path])
    rec = {"map": "roosevelt_ring"}
    rc._apply_cli(rec, args)
    assert rec["ego_route"] == os.path.abspath(path)
    rc._apply_cli(rec, rc.build_parser().parse_args(["--ego-route", "none"]))
    assert "ego_route" not in rec
    rec["ego_route"] = path
    rc._apply_cli(rec, rc.build_parser().parse_args(["--map", "mlk_no_signal"]))
    assert "ego_route" not in rec                # a route belongs to its map


def test_run_request_flag():
    from gui import core
    assert core.RunRequest(setup="s", ego_route="C:/r.json").args()[-2:] == ["--ego-route", "C:/r.json"]
    assert core.RunRequest(setup="s", ego_route="").args()[-2:] == ["--ego-route", "none"]
    assert "--ego-route" not in core.RunRequest(setup="s").args()


def test_map_view_files(tmp_path, rc, monkeypatch):
    root = tmp_path / "maps" / "demo"
    (root / "sumo").mkdir(parents=True)
    (root / "carla" / "demo").mkdir(parents=True)
    (root / "sumo" / "demo.net.xml").write_text(
        '<net><location netOffset="0,0" convBoundary="0,0,10,10" '
        'origBoundary="-87.70,41.80,-87.60,41.90" projParameter="!"/></net>')
    (root / "carla" / "demo" / "demo.xodr").write_text("<OpenDRIVE/>")
    monkeypatch.setenv("FIXS_MAP_CACHE", str(tmp_path / "maps"))
    info = rc.map_view_files("demo", "Demo Rd (Chicago, IL)")
    assert info["net"].endswith("demo.net.xml") and info["xodr"].endswith("demo.xodr")
    assert info["place"] == "Chicago, IL" and info["center"] == [-87.65, 41.85]


# --------------------------------------------------------------------------- #
# the Qt map view
# --------------------------------------------------------------------------- #
@pytest.fixture
def qt():
    pytest.importorskip("gui.mapview", exc_type=ImportError)
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def test_map_view_without_network(qt):
    from gui import mapview
    dlg = mapview.MapDialog({"name": "loop", "xodr": SIMPLE_LOOP}, "route")
    assert dlg.view.mode == "track"                    # no SUMO network: nothing to route on
    assert not dlg.view.set_underlay("osm")            # not geo-referenced: no tiles
    before = dlg.view.transform().m11()
    dlg.view.zoom_by(2.0)
    assert dlg.view.transform().m11() == pytest.approx(2 * before)


@needs_ring
def test_route_editing_in_the_view(qt):
    pytest.importorskip("sumolib")
    from gui import mapview
    info = {"name": "roosevelt_ring", "xodr": RING_XODR, "net": RING_NET}
    dlg = mapview.MapDialog(info, "route")
    v, d = dlg.view, dlg.data
    seen = []
    v.routeChanged.connect(seen.append)

    def at(edge, frac):
        sh = d.network.edges[edge]["shape"]
        return d.to_scene(*d.net_to_disp(*sh[int(frac * (len(sh) - 1))]))

    v._place("start", at("-e3", 0.2))
    assert v.route is None and dlg.view.tool == "end"      # the dialog offers the end next
    v._place("end", at("-e120", 0.8))
    assert len(v.route.edges) == 21 and seen[-1] is v.route
    v._place("via", at("-e71", 0.5))
    assert v.route is None and dlg.msg.text()          # dead end: no path, said so
    v.clear_vias()
    assert len(v.route.edges) == 21
    dlg._use_route()
    assert dlg.result_route.edges == v.route.edges
