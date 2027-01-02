"""The Run tab's track card and the map window's answer (#78): a route drawn there is
passed to the run, a map picked there becomes the run's map, a refreshed list is kept."""
import os
import sys

import pytest

HERE = os.path.dirname(__file__)
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "scripts", "cosim"))
sys.path.insert(0, HERE)
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("gui.app", exc_type=ImportError)

import test_gui_window as tw  # noqa: E402
from gui import app as gui_app, core, mapview, routing  # noqa: E402


class Backend(tw.FakeBackend):
    def list_apps(self, **_):
        doc = super().list_apps()
        doc["apps"][0]["custom_route"] = True
        return doc

    def list_maps(self, **_):
        doc = super().list_maps()
        doc["maps"].append({"name": "mlk_uturn", "cooked": True, "cached": True, "library": True,
                            "title": "MLK U-turn"})
        return doc


@pytest.fixture
def rt(qapp, tmp_path, monkeypatch):
    monkeypatch.setattr(routing, "routes_dir", lambda: str(tmp_path / "routes"))
    win = gui_app.MainWindow(engine="run_cosim.py", backend=Backend())
    tw._pump(qapp, lambda: win.run_tab.setups)
    yield win.run_tab
    win.close()


qapp = tw.qapp


def _answer(monkeypatch, result):
    seen = {}

    def fake(m, route=None, parent=None, data=None, **kw):
        seen.update(kw, map=m["name"])
        return result
    monkeypatch.setattr(mapview, "edit_route", fake)
    monkeypatch.setattr(mapview, "open_track", fake)
    return seen


def test_a_route_from_the_map_window_reaches_the_run(rt, monkeypatch):
    route = routing.EgoRoute("mlk_no_signal", ["e1", "e2"], [[0, 0], [10, 0]], length=10.0)
    seen = _answer(monkeypatch, mapview.MapResult(True, route, "mlk_no_signal"))
    rt._open_map("route")
    assert seen["map"] == "mlk_no_signal" and seen["route_editable"] is True
    assert seen["maps"] is rt.maps and seen["data_cache"] is rt._mapdata
    args = rt.request().args()
    assert "--ego-route" in args and args[args.index("--ego-route") + 1].endswith(".json")
    assert "your own" in rt.route_text.text()


def test_a_map_picked_in_the_window_becomes_the_runs(rt, monkeypatch):
    _answer(monkeypatch, mapview.MapResult(True, None, "mlk_uturn"))
    rt._open_map("track")
    assert rt.map_box.currentText() == "mlk_uturn"
    assert rt.request().args()[-2:] == ["--map", "mlk_uturn"]


def test_cancel_keeps_everything_but_a_refreshed_map_list(rt, monkeypatch):
    before = rt.request().args()
    fresh = rt.maps + [{"name": "i24_full", "library": True, "cached": True, "net": "x.net.xml"}]
    _answer(monkeypatch, mapview.MapResult(False, None, "i24_full", fresh))
    rt._open_map("track")
    assert rt.request().args() == before
    assert any(m["name"] == "i24_full" for m in rt.maps)
