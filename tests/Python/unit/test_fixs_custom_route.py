"""A route drawn in the FIXS window replaces the app's ego route inside
fixs.sumo.scenario(), so an app with an ego.rou.xml takes it unchanged."""
import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", ".."))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "..", "scripts", "cosim"))
from CommonLib.fixs.sumo import build  # noqa: E402
import app_catalog  # noqa: E402


def test_the_drawn_route_replaces_the_apps(tmp_path, monkeypatch):
    route = tmp_path / "r.json"
    route.write_text(json.dumps({"map": "m", "edges": ["a", "b", "c"]}))
    ego = {"route_from": "route1", "repeat": "20", "depart": "29100"}
    monkeypatch.delenv("COSIM_EGO_ROUTE", raising=False)
    assert build._with_custom_route(ego) == ego
    monkeypatch.setenv("COSIM_EGO_ROUTE", str(route))
    assert build._with_custom_route(ego) == {"depart": "29100", "route_edges": "a b c"}
    assert build._with_custom_route({}) == {}                    # an app with no ego is left alone
    route.write_text("not json")
    assert build._with_custom_route(ego) == ego


def test_an_app_with_an_ego_file_takes_a_custom_route(tmp_path, monkeypatch):
    for name, ego in (("tour", True), ("plain", False)):
        d = tmp_path / "apps" / name
        d.mkdir(parents=True)
        (d / "run.py").write_text("")
        if ego:
            (d / "ego.rou.xml").write_text("<routes/>")
    doc = {"apps": [{"id": n, "title": n, "dir": n, "launch": "run.py"} for n in ("tour", "plain")]}
    (tmp_path / "apps" / "apps.json").write_text(json.dumps(doc))
    monkeypatch.setenv("FIXS_APPS_JSON", str(tmp_path / "apps" / "apps.json"))
    apps = {a["id"]: a for a in app_catalog.load_catalog(str(tmp_path))}
    assert apps["tour"]["custom_route"] and not apps["plain"]["custom_route"]
