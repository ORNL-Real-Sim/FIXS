"""The map window's forgiving route clicks, its rotation and looks, and the Run tab's live
map (#78). A click near a road may land on either carriageway or direction; the pins go
to whichever combination routes shortest. Needs sumolib and the cached roosevelt_ring /
uci_full bundles (~/.fixs/maps); each test skips when its piece is missing."""
import itertools
import math
import os
import random
import sys

import pytest

ROOT = os.path.join(os.path.dirname(__file__), "..", "..", "..")
sys.path.insert(0, os.path.join(ROOT, "scripts", "cosim"))
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from gui import routing  # noqa: E402

MAPS = os.path.expanduser("~/.fixs/maps")
RING_XODR = os.path.join(MAPS, "roosevelt_ring", "carla", "roosevelt_ring.xodr")
RING_NET = os.path.join(MAPS, "roosevelt_ring", "sumo", "roosevelt_ring.net.xml")
UCI_NET = os.path.join(MAPS, "uci_full", "sumo", "Irvine.net.xml")
SIMPLE_LOOP = os.path.join(ROOT, "tests", "Vissim", "SimpleEcho", "simple_loop.xodr")
needs_ring = pytest.mark.skipif(not (os.path.isfile(RING_XODR) and os.path.isfile(RING_NET)),
                                reason="roosevelt_ring bundle not cached here")
needs_uci = pytest.mark.skipif(not os.path.isfile(UCI_NET), reason="uci_full bundle not cached here")

_NETS = {}


def _net(path):
    pytest.importorskip("sumolib")
    if path not in _NETS:
        _NETS[path] = routing.RouteNetwork(path)
    return _NETS[path]


def _click(net, edge, frac):
    """A pin dict as a click on the middle lane of `edge` leaves it."""
    x, y = net.point_along(edge, frac)
    return {"edge": edge, "x": x, "y": y, "cx": x, "cy": y}


def _pins(*clicks):
    kinds = ["start"] + ["via"] * (len(clicks) - 2) + ["end"]
    return [dict(c, kind=k) for c, k in zip(clicks, kinds)]


def test_heading_words():
    assert routing.heading_word(1, 0) == "east" and routing.heading_word(0, 1) == "north"
    assert routing.heading_word(-1, -1) == "southwest" and routing.heading_word(0.2, -1) == "south"


# --------------------------------------------------------------------------- #
# candidates and the joint choice (toolkit-free)
# --------------------------------------------------------------------------- #
@needs_ring
def test_a_click_gathers_both_directions():
    net = _net(RING_NET)
    x, y = net.point_along("-e3", 0.2)
    cands = net.candidates(x, y, 30)
    assert cands[0]["edge"] == "-e3" and cands[0]["d"] == pytest.approx(0, abs=1e-6)
    near = {k["edge"]: k for k in cands if k["tier"] == 0}
    assert "-e1" in near                                  # the westbound carriageway beside it
    assert near["-e1"]["hx"] * near["-e3"]["hx"] < 0      # running the other way
    opp = net.opposite(cands[0])
    assert opp["edge"] == "-e1"


@needs_ring
def test_wrong_carriageway_clicks_still_route_the_short_way():
    net = _net(RING_NET)
    start = net.opposite(net.project("-e3", *net.point_along("-e3", 0.2)))
    end = net.opposite(net.project("-e120", *net.point_along("-e120", 0.8)))
    pins = _pins(dict(start, cx=start["x"], cy=start["y"]), dict(end, cx=end["x"], cy=end["y"]))
    got, ok = net.resolve(pins)
    assert ok and [p["edge"] for p in got] == ["-e3", "-e120"]
    assert net.route([p["edge"] for p in got]) == net.shortest("-e3", "-e120")
    assert routing.heading_word(got[0]["hx"], got[0]["hy"]) == "east"


@needs_ring
def test_fixed_pins_are_kept_and_a_lone_start_takes_the_nearest():
    net = _net(RING_NET)
    start = _click(net, "-e1", 0.66)
    fixed = dict(start, kind="start")
    del fixed["cx"], fixed["cy"]                         # no click: a direction the user chose
    end = dict(_click(net, "-e120", 0.8), kind="end")
    got, ok = net.resolve([fixed, end])
    assert got[0]["edge"] == "-e1"
    assert ok == (net.route(["-e1", got[1]["edge"]]) is not None)
    got, ok = net.resolve([dict(start, kind="start")])
    assert ok and got[0]["edge"] == "-e1"


def _brute(net, opts):
    return any(net.route([k["edge"] for k in combo]) is not None and
               all(net.leg_length(a, b) is not None for a, b in zip(combo[:-1], combo[1:]))
               for combo in itertools.product(*opts))


@pytest.mark.parametrize("path", [pytest.param(RING_NET, marks=needs_ring),
                                  pytest.param(UCI_NET, marks=needs_uci)])
def test_never_no_route_when_some_direction_works(path):
    """Starts clicked on the opposite carriageway: whenever any combination of the clicked
    roads' edges routes, resolve() finds one, and it is never longer than the naive one."""
    net = _net(path)
    rnd = random.Random(7)
    eids = sorted(e for e in net.edges if net.edges[e]["len"] > 30)
    tried = rescued = 0
    while tried < 60:
        s, t = rnd.sample(eids, 2)
        opp = net.opposite(net.project(s, *net.point_along(s, 0.5)), 30)
        if opp is None:
            continue
        tried += 1
        pins = _pins(dict(opp, cx=opp["x"], cy=opp["y"]), _click(net, t, 0.5))
        got, ok = net.resolve(pins, 30)
        opts = [net.candidates(p["cx"], p["cy"], 30) for p in pins]
        assert ok == _brute(net, opts), (opp["edge"], t)
        if not ok:
            continue
        cand = [net.project(p["edge"], p["x"], p["y"]) for p in got]
        naive = net.leg_length(net.project(opp["edge"], opp["x"], opp["y"]),
                               net.project(t, *net.point_along(t, 0.5)))
        if naive is None:
            rescued += 1
        else:
            assert net.leg_length(*cand) <= naive + 3 * 30 + 1e-6
    assert rescued > 0                                     # some only route the other way round


@needs_uci
def test_uci_wrong_carriageway_start():
    net = _net(UCI_NET)
    s = net.project("-10889", *net.point_along("-10889", 0.5))
    opp = net.opposite(s, 30)
    end = _click(net, "-10569", 0.5)
    assert opp is not None and net.route([opp["edge"], "-10569"]) is None
    got, ok = net.resolve(_pins(dict(opp, cx=opp["x"], cy=opp["y"]), end), 30)
    assert ok and net.route([p["edge"] for p in got]) is not None


# --------------------------------------------------------------------------- #
# Qt: the map window
# --------------------------------------------------------------------------- #
@pytest.fixture
def qt():
    pytest.importorskip("gui.mapview", exc_type=ImportError)
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def _dialog(app_route=None):
    from gui import mapview
    info = {"name": "roosevelt_ring", "xodr": RING_XODR, "net": RING_NET}
    dlg = mapview.MapDialog(info, "route", app_route=app_route)
    dlg.resize(1200, 800)
    return dlg


@needs_ring
def test_clicking_the_wrong_carriageway_in_the_window(qt):
    pytest.importorskip("sumolib")
    dlg = _dialog()
    v, d = dlg.view, dlg.data
    x, y = d.network.point_along("-e1", 0.66)
    v._place("start", d.to_scene(*d.net_to_disp(x, y)))
    start = next(p for p in v.pins if p.kind == "start")
    assert start.edge == "-e1" and start.dir_scene is not None      # alone: where it was clicked
    v.place_on_edge("end", "-e120", 0.8)
    assert start.edge == "-e3" and v.route.edges == d.network.shortest("-e3", "-e120")
    assert start.screen_dir()[0] > 0.9                                # its arrow points east
    assert v.pin_dicts()[0]["cx"] == pytest.approx(x, abs=0.01)       # still free to move


@needs_ring
def test_drive_the_other_way_and_undo(qt):
    pytest.importorskip("sumolib")
    dlg = _dialog()
    v = dlg.view
    v.place_on_edge("start", "-e3", 0.2)
    v.place_on_edge("end", "-e120", 0.8)
    before = list(v.route.edges)
    start = next(p for p in v.pins if p.kind == "start")
    assert v.opposite(start)["edge"] == "-e1"
    assert v.flip_pin(start)
    assert start.edge == "-e1" and start.click is None               # kept on the user's direction
    assert "cx" not in v.pin_dicts()[0]
    assert v.route is not None and v.route.edges[0] == "-e1" and v.route.edges != before
    v.place_on_edge("end", "-e120", 0.85)                             # other pins move, it stays
    assert next(p for p in v.pins if p.kind == "start").edge == "-e1"
    v.undo()
    v.undo()
    assert v.route.edges == before and next(p for p in v.pins if p.kind == "start").edge == "-e3"


@needs_ring
def test_app_route_pins_are_exact(qt):
    pytest.importorskip("sumolib")
    net = _net(RING_NET)
    app_edges = net.route(["-e64", "-e66", "-e71"])
    dlg = _dialog(app_route=app_edges)
    v = dlg.view
    v.place_on_edge("start", "-e1", 0.5)
    assert v.start_from_app_route() and v.route.edges == app_edges
    assert all("cx" not in p for p in v.pin_dicts())


@needs_ring
def test_rotation_keeps_the_centre_and_the_scale(qt):
    dlg = _dialog()
    v = dlg.view
    c = v.viewport().rect().center()
    before, s = v.mapToScene(c), v.scale_now()
    v.rotate_by(30)
    assert v.angle() == pytest.approx(30, abs=1e-6) and v.scale_now() == pytest.approx(s)
    after = v.mapToScene(c)
    assert (after - before).manhattanLength() < 1e-6 * max(1.0, abs(before.x()))
    v.zoom_by(2)
    assert v.scale_now() == pytest.approx(2 * s) and v.angle() == pytest.approx(30, abs=1e-6)
    v.north_up()
    assert v.angle() == pytest.approx(0, abs=1e-6)
    v.rotate_by(-200)
    assert v.angle() == pytest.approx(160, abs=1e-6)


@needs_ring
def test_roads_restyle_per_underlay(qt):
    from gui import mapview
    dlg = _dialog()
    v = dlg.view
    assert v.roads.look in ("light", "dark") and not v.roads.casing.isVisible()
    v.set_underlay("sat")
    assert v.roads.look == "sat" and v.roads.casing.isVisible()
    assert v.backgroundBrush().color().name() == mapview.LOOKS["sat"]["bg"].lower()
    v.set_underlay("none")
    assert not v.roads.casing.isVisible()


# --------------------------------------------------------------------------- #
# Qt: the Run tab's live map
# --------------------------------------------------------------------------- #
def test_preview_message_and_map(qt):
    from gui import mapview
    prev = mapview.MapPreview()
    prev.resize(520, 260)
    seen = []
    prev.openRequested.connect(lambda: seen.append(1))
    prev.set_message("Loading the map…")
    assert prev.message() == "Loading the map…" and not prev.has_map()
    data = mapview.map_data({"name": "loop", "xodr": SIMPLE_LOOP})
    prev.set_map(data)
    assert prev.has_map() and prev.message() == ""
    roads = prev.canvas.roads
    prev.set_map(data)
    assert prev.canvas.roads is roads                     # same map: nothing rebuilt
    from PySide6.QtCore import QPoint, Qt
    from PySide6.QtTest import QTest
    QTest.mouseClick(prev.canvas.viewport(), Qt.MouseButton.LeftButton, pos=QPoint(200, 120))
    assert seen == [1]                                    # a click opens the map
    vp = prev.canvas.viewport()
    QTest.mousePress(vp, Qt.MouseButton.LeftButton, pos=QPoint(200, 120))
    QTest.mouseMove(vp, QPoint(260, 150))
    QTest.mouseRelease(vp, Qt.MouseButton.LeftButton, pos=QPoint(260, 150))
    assert seen == [1]                                    # a drag only pans
    prev.set_message("Pick a map")
    QTest.mouseClick(prev, Qt.MouseButton.LeftButton, pos=QPoint(100, 100))
    assert seen == [1, 1]
    prev.set_map(data)
    prev.canvas.rotate_by(45)
    prev.canvas.fit_north()
    assert prev.canvas.angle() == pytest.approx(0, abs=1e-6)
    assert prev.sizeHint().width() == 520


@needs_ring
def test_preview_draws_both_routes_and_follows_the_theme(qt):
    pytest.importorskip("sumolib")
    from PySide6.QtGui import QColor, QPalette
    from gui import mapview
    data = mapview.map_data({"name": "roosevelt_ring", "xodr": RING_XODR, "net": RING_NET})
    net = data.network
    app_edges = net.route(["-e64", "-e66", "-e71"])
    route = net.route_like("roosevelt_ring", net.shortest("-e3", "-e120"))
    prev = mapview.MapPreview()
    prev.resize(520, 260)
    prev.set_map(data, route, app_edges)
    c = prev.canvas
    assert c.app_route_shown() and c._route_scene is not None and len(c._route_ends) == 2
    assert c.legend.shown == {"custom": True, "app": True, "signal": True}
    prev.set_map(data, None, None)
    assert not c.app_route_shown() and c._route_scene is None and not c.legend.shown["custom"]
    pal = QPalette(prev.palette())
    pal.setColor(QPalette.ColorRole.Window, QColor("#202020"))
    pal.setColor(QPalette.ColorRole.WindowText, QColor("#F0F0F0"))
    c.setPalette(pal)
    assert c.look() == "dark" and c.backgroundBrush().color().name() == mapview.LOOKS["dark"]["bg"].lower()
    pal.setColor(QPalette.ColorRole.Window, QColor("#F3F3F3"))
    pal.setColor(QPalette.ColorRole.WindowText, QColor("#101010"))
    c.setPalette(pal)
    assert c.look() == "light" and c.roads.look == "light"


@needs_ring
def test_signal_dots_shrink_zoomed_out(qt):
    from gui import mapview
    data = mapview.map_data({"name": "roosevelt_ring", "xodr": RING_XODR, "net": RING_NET})
    prev = mapview.MapPreview()
    prev.resize(520, 260)
    prev.set_map(data)
    c = prev.canvas
    far = c._signal_items[0].r
    c.zoom_by(40)
    assert c._signal_items[0].r > far
    assert math.isfinite(c.metres_per_pixel())
