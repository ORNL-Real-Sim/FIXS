"""The FIXS window's map window (#78): the app's own route, reproducing it with pins,
run_cosim --fetch-map, the map library's access status, thumbnails and the dialog's
result. Qt tests run offscreen; the Roosevelt ones need the cached roosevelt_ring bundle."""
import json
import os
import subprocess
import sys
import types
import zipfile

import pytest

ROOT = os.path.join(os.path.dirname(__file__), "..", "..", "..")
sys.path.insert(0, os.path.join(ROOT, "scripts", "cosim"))
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from gui import core, routing  # noqa: E402

SIMPLE_LOOP = os.path.join(ROOT, "tests", "Vissim", "SimpleEcho", "simple_loop.xodr")
JUNCTION_LOOP = os.path.join(ROOT, "tests", "Vissim", "SimpleEcho", "simple_loop_elevation.xodr")
RING = os.path.expanduser("~/.fixs/maps/roosevelt_ring")
RING_XODR = os.path.join(RING, "carla", "roosevelt_ring.xodr")
RING_NET = os.path.join(RING, "sumo", "roosevelt_ring.net.xml")
needs_ring = pytest.mark.skipif(not (os.path.isfile(RING_XODR) and os.path.isfile(RING_NET)),
                                reason="roosevelt_ring bundle not cached here")


# --------------------------------------------------------------------------- #
# the app's own route
# --------------------------------------------------------------------------- #
def _rou(path, body):
    path.write_text(f"<?xml version='1.0'?>\n<routes>{body}</routes>")
    return str(path)


def test_app_route_by_reference_and_inline(tmp_path):
    app = tmp_path / "app"
    app.mkdir()
    _rou(app / "ego.rou.xml", '<route id="r" edges="a b  c"/><vehicle id="lead" route="x"/>'
                              '<vehicle id="ego" route="r" depart="0"/>')
    assert routing.app_route(str(app)) == ["a", "b", "c"]
    f = _rou(tmp_path / "inline.rou.xml", '<vehicle id="car7" depart="0"><route edges="e1 e2"/></vehicle>')
    assert routing.app_route(f) == ["e1", "e2"]          # no 'ego': the first vehicle
    assert routing.app_route(str(tmp_path / "missing")) is None
    assert routing.app_route(_rou(tmp_path / "none.rou.xml", "")) is None
    assert routing.app_route(None) is None


def test_app_route_naming_a_map_route(tmp_path):
    app = tmp_path / "app"
    app.mkdir()
    _rou(app / "ego.rou.xml", '<route id="route1" repeat="20"/><vehicle id="ego" route="route1"/>')
    sumo = tmp_path / "sumo"
    sumo.mkdir()
    (sumo / "m.net.xml").write_text("<net/>")
    _rou(sumo / "demand.rou.xml", '<vehicle id="v0" depart="0"><route edges="q"/></vehicle>'
                                  '<route id="route1" edges="x y z"/>')
    assert routing.app_route(str(app)) is None             # no net: nowhere to look it up
    assert routing.app_route(str(app), str(sumo / "m.net.xml")) == ["x", "y", "z"]


@needs_ring
def test_pins_reproduce_a_detour():
    pytest.importorskip("sumolib")
    net = routing.RouteNetwork(RING_NET)
    want = net.route(["-e64", "-e66", "-e71"])
    pins, exact = net.pins_for(want + ["no_such_edge"])
    assert exact and pins[0]["kind"] == "start" and pins[-1]["kind"] == "end"
    assert net.route([p["edge"] for p in pins]) == want
    straight = net.shortest("-e3", "-e120")
    pins, exact = net.pins_for(straight)
    assert exact and len(pins) == 2                        # already the shortest: no stops
    route = net.route_like("roosevelt_ring", straight)
    assert route.edges == straight and net.drive_time(route.edges) > 0
    with pytest.raises(routing.RouteError):
        net.route_like("roosevelt_ring", ["nope"])


# --------------------------------------------------------------------------- #
# run_cosim --fetch-map
# --------------------------------------------------------------------------- #
@pytest.fixture
def rc():
    import run_cosim
    return run_cosim


def _bundle(path):
    with zipfile.ZipFile(path, "w") as z:
        z.writestr("carla/demo/demo.xodr", "<OpenDRIVE/>")
        z.writestr("sumo/demo.net.xml", '<net><location netOffset="0,0" convBoundary="0,0,1,1" '
                                        'origBoundary="0,0,0,0" projParameter="!"/></net>')
        z.writestr("sumo/demo.sumocfg", "<configuration/>")
    return str(path)


def _fake_library(monkeypatch, tmp_path, download):
    import import_map
    entry = {"map_name": "demo_full", "location": "demo", "release": "demo", "asset": "demo_full.zip",
             "title": "Demo Rd (Springfield, IL)"}
    monkeypatch.setattr(import_map, "resolve_map_source", lambda repo=None, prefix=None: ("org/lib", ""))
    monkeypatch.setattr(import_map, "fetch_catalog", lambda repo: [entry])
    monkeypatch.setattr(import_map, "download_release_zip", download)
    monkeypatch.setenv("FIXS_MAP_CACHE", str(tmp_path / "maps"))


def test_fetch_map_downloads_and_unpacks(tmp_path, rc, monkeypatch, capsys):
    calls = []

    def download(repo, tag, force_redownload=False, cache_name=None, asset=None):
        calls.append((repo, tag, cache_name, asset))
        d = tmp_path / "maps" / cache_name
        d.mkdir(parents=True, exist_ok=True)
        return _bundle(d / asset)
    _fake_library(monkeypatch, tmp_path, download)
    assert rc.fetch_map("demo") == 0                       # by location; cached by map_name
    assert calls == [("org/lib", "demo", "demo_full", "demo_full.zip")]
    files = rc.map_view_files("demo_full")
    assert files["net"].endswith("demo.net.xml")
    assert "is ready" in capsys.readouterr().out


def test_fetch_map_failures(tmp_path, rc, monkeypatch, capsys):
    def download(*_a, **_k):
        sys.exit("[import] `gh release download demo` failed (rc=1).")
    _fake_library(monkeypatch, tmp_path, download)
    assert rc.fetch_map("demo") == 1
    assert "could not fetch 'demo_full'" in capsys.readouterr().err
    assert rc.fetch_map("elsewhere") == 2
    assert "not in the map library" in capsys.readouterr().err


def test_fetch_map_flag(rc):
    assert rc.build_parser().parse_args(["--fetch-map", "uci"]).fetch_map == "uci"
    assert core.fetch_map_args("uci") == ["--fetch-map", "uci"]


# --------------------------------------------------------------------------- #
# map library status (toolkit-free)
# --------------------------------------------------------------------------- #
def _runner(answers):
    seen = []

    def run(cmd, **_kw):
        seen.append(cmd[1:3])
        rc, out = answers[tuple(cmd[1:3])]
        return types.SimpleNamespace(returncode=rc, stdout=out, stderr="")
    return run, seen


def test_library_status_without_gh():
    st = core.library_status(repo="org/lib", which=lambda _n: None, run=None)
    assert st["gh"] is None and st["signed_in"] is None and st["can_list"] is None
    assert "not installed" in st["detail"]


def test_library_status_not_signed_in():
    run, seen = _runner({("auth", "status"): (1, "You are not logged into any GitHub hosts.")})
    st = core.library_status(repo="org/lib", which=lambda _n: "gh", run=run)
    assert st["signed_in"] is False and st["can_list"] is None and seen == [["auth", "status"]]


def test_library_status_signed_in_and_listing():
    run, _ = _runner({("auth", "status"): (0, "github.com\n  ✓ Logged in to github.com account octo (keyring)"),
                      ("release", "list"): (0, json.dumps([{"tagName": "a"}, {"tagName": "b"}]))})
    st = core.library_status(repo="org/lib", which=lambda _n: "gh", run=run)
    assert st["signed_in"] and st["account"] == "octo" and st["can_list"] and st["releases"] == 2


def test_library_status_private_repo_not_visible():
    run, _ = _runner({("auth", "status"): (0, "Logged in to github.com as octo (oauth_token)"),
                      ("release", "list"): (1, "HTTP 404: Not Found")})
    st = core.library_status(repo="org/lib", which=lambda _n: "gh", run=run)
    assert st["account"] == "octo" and st["can_list"] is False and "private" in st["detail"]


def test_gh_login_opens_its_own_console():
    got = {}

    def popen(cmd, **kw):
        got.update(cmd=cmd, kw=kw)
        return "proc"
    assert core.open_gh_login(which=lambda _n: "C:/gh.exe", popen=popen) == "proc"
    assert got["cmd"] == ["C:/gh.exe", "auth", "login", "--web", "-h", "github.com"]
    if os.name == "nt":
        assert got["kw"]["creationflags"] & subprocess.CREATE_NEW_CONSOLE
    with pytest.raises(FileNotFoundError):
        core.open_gh_login(which=lambda _n: None, popen=popen)


# --------------------------------------------------------------------------- #
# Qt: thumbnails, the dialog's result, editing
# --------------------------------------------------------------------------- #
@pytest.fixture
def qt():
    pytest.importorskip("gui.mapview", exc_type=ImportError)
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def test_thumbnail_size_and_theme(qt):
    from PySide6.QtGui import QColor
    from gui import mapview
    data = mapview.MapData(SIMPLE_LOOP, name="loop")
    img = mapview.thumbnail(data, size=(360, 220), dark=True, dpr=1.5)
    assert (img.width(), img.height()) == (540, 330) and img.devicePixelRatio() == 1.5
    assert img.pixelColor(1, 1) == QColor(mapview.THUMB[True]["bg"])
    assert mapview.thumbnail(data, size=(200, 100), dark=False).pixelColor(1, 1) == \
        QColor(mapview.THUMB[False]["bg"])
    colours = {img.pixel(x, y) for x in range(0, 540, 9) for y in range(0, 330, 9)}
    assert len(colours) > 2                                # roads drawn, not a blank box


@needs_ring
def test_thumbnail_with_routes(qt):
    pytest.importorskip("sumolib")
    from gui import mapview
    data = mapview.MapData(RING_XODR, RING_NET, name="roosevelt_ring")
    edges = data.network.shortest("-e3", "-e120")
    route = data.network.route_like("roosevelt_ring", edges)
    img = mapview.thumbnail(data, route, app_route=edges + ["unknown"], size=(360, 220), dpr=2)
    assert img.width() == 720 and not img.isNull()


def test_map_status_words():
    pytest.importorskip("gui.mapview", exc_type=ImportError)
    from gui import mapview
    assert mapview.map_status({"net": "n", "cooked": True}) == "road files here, in CARLA"
    assert mapview.map_status({"library": True}) == "in the library, not downloaded"
    assert mapview.map_status({"cooked": True}) == "in CARLA only, no road files"
    assert mapview.fetch_words("[import]   into cache C:/x ...") is None
    assert mapview.fetch_words("[cosim]   12 MB in the cache so far") == "Downloading … 12 MB so far"


def test_dialog_switches_map_and_returns_it(qt):
    from gui import mapview
    maps = [{"name": "loop", "xodr": SIMPLE_LOOP, "title": "Loop"},
            {"name": "junction", "xodr": JUNCTION_LOOP, "title": "Junction"},
            {"name": "far", "library": True, "title": "Far Away (Nowhere)"}]
    dlg = mapview.MapDialog(maps[0], "track", maps=maps)
    assert dlg.ok_btn.text() == "Close"
    dlg.map_box.setCurrentIndex(dlg.map_box.findData("far"))
    dlg._map_picked(0)
    assert dlg.stack.currentIndex() == 1 and dlg.fetch_btn.isVisibleTo(dlg) and dlg.data is None
    dlg.map_box.setCurrentIndex(dlg.map_box.findData("junction"))
    dlg._map_picked(0)
    assert dlg.stack.currentIndex() == 0 and dlg.data.name == "junction"
    assert dlg.ok_btn.text() == "Use this map"
    dlg._ok()
    assert dlg.result == mapview.MapResult(True, None, "junction", None)


def test_dialog_cancel_keeps_what_was_there(qt):
    from gui import mapview
    dlg = mapview.MapDialog({"name": "loop", "xodr": SIMPLE_LOOP}, "track")
    dlg.reject()
    assert dlg.result.accepted is False and dlg.result.map_name == "loop" and dlg.result.route is None


@needs_ring
def test_route_editor_result_and_app_route(qt):
    pytest.importorskip("sumolib")
    from gui import mapview
    info = {"name": "roosevelt_ring", "xodr": RING_XODR, "net": RING_NET}
    net = routing.RouteNetwork(RING_NET)
    app_edges = net.route(["-e64", "-e66", "-e71"])
    dlg = mapview.MapDialog(info, "route", app_route=app_edges)
    v = dlg.view
    assert v.app_route_shown() and dlg.app_btn.isVisibleTo(dlg) and not dlg.ok_btn.isEnabled()
    assert v.next_action() == "start"
    v.place_on_edge("start", "-e3", 0.2)
    assert v.next_action() == "end" and v.route is None
    v.place_on_edge("end", "-e120", 0.8)
    assert len(v.route.edges) == 21 and dlg.ok_btn.isEnabled() and v.next_action() is None
    v.undo()
    assert v.route is None and not v.has("end")
    v.place_on_edge("end", "-e120", 0.8)
    dlg._from_app()
    assert v.route.edges == app_edges                     # the app's route, reproduced by pins
    v.remove_pin(next(p for p in v.pins if p.kind == "end"))
    assert v.route is None
    v.undo()
    assert v.route.edges == app_edges
    dlg._use_route()
    r = dlg.result
    assert r.accepted and r.map_name == "roosevelt_ring" and r.route.edges == app_edges
    dlg2 = mapview.MapDialog(info, "route", route=r.route)
    assert dlg2.own_btn.isVisibleTo(dlg2)
    dlg2._use_app_route()
    assert dlg2.result.accepted and dlg2.result.route is None
    v2 = mapview.MapDialog(info, "route").view
    v2.place_on_edge("start", "-e3", 0.2)
    v2.clear()
    assert not v2.pins and v2.can_undo()


def test_library_panel_offers_the_next_step(qt, monkeypatch):
    from gui import library
    answers = iter([{"repo": "org/lib", "gh": None, "signed_in": None, "account": None,
                     "can_list": None, "releases": None, "detail": ""},
                    {"repo": "org/lib", "gh": "gh", "signed_in": False, "account": None,
                     "can_list": None, "releases": None, "detail": ""},
                    {"repo": "org/lib", "gh": "gh", "signed_in": True, "account": "octo",
                     "can_list": True, "releases": 3, "detail": ""}])
    monkeypatch.setattr(core, "library_status", lambda **_kw: next(answers))
    seen = []
    pnl = library.LibraryPanel(lambda fn, cb: cb(fn()))
    pnl.statusChanged.connect(seen.append)
    assert pnl.install_btn.isVisibleTo(pnl) and not pnl.login_btn.isVisibleTo(pnl) and not pnl.ok()
    pnl.check()
    assert pnl.login_btn.isVisibleTo(pnl) and not pnl.install_btn.isVisibleTo(pnl)
    pnl.check()
    assert pnl.ok() and not pnl.login_btn.isVisibleTo(pnl) and "octo" in pnl.rows["signed_in"][1].text()
    assert len(seen) == 2


def test_map_result_still_unpacks_as_the_old_pair():
    pytest.importorskip("gui.mapview", exc_type=ImportError)
    from gui import mapview
    ok, route = mapview.MapResult(True, None, "m")
    assert ok is True and route is None and mapview.MapResult(True, None, "m").map_name == "m"
