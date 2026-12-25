"""--ego / --ego-color and the summary's vehicle row: swap the ego CARLA drives, and its
paint, without editing the scenario yaml."""
import os
import sys
import types

import pytest

HERE = os.path.dirname(__file__)
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "scripts", "cosim"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "Carla"))
import import_vehicle  # noqa: E402
import run_cosim  # noqa: E402
import run_profile  # noqa: E402
from vehicles import catalog as vcat  # noqa: E402

EV6, RAV4 = "vehicle.kia.ev6", "vehicle.toyota.rav4_prime"
LIBRARY = [{"id": EV6, "title": "2023 Kia EV6", "release": "r1", "asset": "a1"},
           {"id": RAV4, "title": "2021 Toyota RAV4 Prime", "release": "r2", "asset": "a2"}]
YAML = "SimulationSetup:\n  SimulationEndTime: 100\nCarlaSetup:\n  EnableCosimulation: true\n  EgoBlueprint: {}\n"


def _yaml(tmp_path, ego=EV6, carla=True):
    p = tmp_path / "config.yaml"
    p.write_text(YAML.format(ego) if carla else "SimulationSetup:\n  SimulationEndTime: 100\n",
                 encoding="utf-8")
    return str(p)


def test_row_shows_only_for_a_scenario_with_an_ego():
    keys = lambda d: [k for k, _ in run_profile.visible_slots({"mode": "packaged"}, d)]
    assert keys({"ego_yaml": EV6})[-1] == "ego"
    assert "ego" not in keys({"ego_yaml": None})
    assert "ego" not in keys({"ego_yaml": EV6, "sumo_only": True})
    assert keys({"ego_yaml": EV6})[:-1] == keys({"ego_yaml": None})


def test_row_says_whose_vehicle_and_paint_it_is():
    assert "scenario's own" in run_profile._fmt("ego", {}, None, {"ego_yaml": EV6})
    text = run_profile._fmt("ego", {"ego": RAV4, "ego_color": "20,40,85"}, None, {"ego_yaml": EV6})
    assert text.startswith(RAV4) and "instead of the scenario's " + EV6 in text
    assert "paint 20,40,85" in text


def test_scenario_ego_is_read_from_the_yaml(tmp_path):
    assert run_cosim.yaml_ego_blueprint(_yaml(tmp_path)) == EV6
    assert run_cosim.yaml_ego_blueprint(_yaml(tmp_path, carla=False)) is None
    assert run_cosim.derived_from_yaml(_yaml(tmp_path), [])["ego_yaml"] == EV6
    assert run_cosim.derived_from_yaml(None, [])["ego_yaml"] is None


def _menu(monkeypatch, answer, current=None):
    monkeypatch.setattr(vcat, "fetch_catalog", lambda repo: (LIBRARY, repo))
    monkeypatch.setattr(vcat, "resolve_repo", lambda repo=None, app_root=None: "lib")
    monkeypatch.setattr(import_vehicle, "install_state", lambda bp, root, mode: "missing")
    return run_cosim.edit_ego(current, EV6, {"mode": "packaged", "carla_root": "/c"},
                              ask=lambda prompt, default=None: answer)


def test_menu_lists_own_then_library_then_stock(monkeypatch, capsys):
    assert _menu(monkeypatch, "") is None
    text = capsys.readouterr().out
    order = [text.index(b) for b in (EV6, RAV4, "vehicle.tesla.model3")]
    assert order == sorted(order) and "installed on its first run" in text
    assert _menu(monkeypatch, "2") == RAV4
    assert _menu(monkeypatch, "1", current=RAV4) is None


def test_menu_takes_a_typed_model_name_or_any_blueprint(monkeypatch, capsys):
    assert _menu(monkeypatch, "rav4_prime") == RAV4
    assert _menu(monkeypatch, "vehicle.acme.nope") == "vehicle.acme.nope"
    assert "neither stock CARLA nor in the library" in capsys.readouterr().out


def test_preflight_installs_the_chosen_vehicle(monkeypatch, tmp_path):
    seen = []
    monkeypatch.setattr(import_vehicle, "ensure_for_run",
                        lambda bp, *a, **k: seen.append(bp) or "installed")
    args = types.SimpleNamespace(sumo_only=False, serve=False, ego=RAV4)
    run_cosim._ensure_ego_vehicle(args, {"mode": "packaged", "carla_root": "/c"}, _yaml(tmp_path))
    args.ego = None
    run_cosim._ensure_ego_vehicle(args, {"mode": "packaged", "carla_root": "/c"}, _yaml(tmp_path))
    assert seen == [RAV4, EV6]


def test_cli_name_resolves_to_the_library_id(monkeypatch):
    monkeypatch.setattr(vcat, "fetch_catalog", lambda repo: (LIBRARY, repo))
    monkeypatch.setattr(vcat, "resolve_repo", lambda repo=None, app_root=None: "lib")
    assert run_cosim.resolve_ego("rav4_prime") == RAV4
    assert run_cosim.resolve_ego(RAV4) == RAV4


def test_flags_are_saved_into_the_setup(monkeypatch):
    monkeypatch.setattr(vcat, "fetch_catalog", lambda repo: (LIBRARY, repo))
    monkeypatch.setattr(vcat, "resolve_repo", lambda repo=None, app_root=None: "lib")
    args = run_cosim.build_parser().parse_args(["--ego", "rav4_prime", "--ego-color", "20, 40,85"])
    rec = {}
    run_cosim._apply_cli(rec, args)
    assert rec["ego"] == RAV4 and rec["ego_color"] == "20,40,85"
    back = types.SimpleNamespace(sumo_gui=None)
    run_cosim._rec_to_args(rec, back)
    assert back.ego == RAV4 and back.ego_color == "20,40,85"


@pytest.mark.parametrize("bad", ["red", "1,2", "1,2,300", "-1,2,3"])
def test_a_bad_colour_is_refused(bad):
    with pytest.raises(SystemExit):
        run_cosim.parse_ego_color(bad)


def test_the_run_copy_carries_the_car_and_paint(tmp_path, monkeypatch):
    """The per-run overlay is the mechanism main() uses; it must land in CarlaSetup."""
    import yaml
    monkeypatch.setattr(run_cosim, "_RUN", None)
    monkeypatch.setattr(run_cosim.app_catalog, "app_root", lambda: str(tmp_path))
    src = _yaml(tmp_path)
    out = run_cosim.write_run_config(src, {"CarlaSetup": {"EgoBlueprint": RAV4, "EgoColor": "20,40,85"}},
                                     "vehicle")
    doc = yaml.safe_load(open(out, encoding="utf-8"))
    assert doc["CarlaSetup"]["EgoBlueprint"] == RAV4 and doc["CarlaSetup"]["EgoColor"] == "20,40,85"
    assert doc["CarlaSetup"]["EnableCosimulation"] is True
    assert yaml.safe_load(open(src, encoding="utf-8"))["CarlaSetup"]["EgoBlueprint"] == EV6
