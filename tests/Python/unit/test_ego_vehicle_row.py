"""The run summary's vehicle row: swap the ego CARLA drives without editing the scenario yaml."""
import os
import sys
import types

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "..", "Carla"))
import import_vehicle  # noqa: E402
import run_cosim  # noqa: E402
import run_profile  # noqa: E402
from vehicles import catalog as vcat  # noqa: E402

EV6, RAV4 = "vehicle.kia.ev6", "vehicle.toyota.rav4_prime"
LIBRARY = [{"id": EV6, "title": "2023 Kia EV6", "release": "r1", "asset": "a1"},
           {"id": RAV4, "title": "2021 Toyota RAV4 Prime", "release": "r2", "asset": "a2"}]
YAML = "SimulationSetup:\n  SimulationEndTime: 100\nCarlaSetup:\n  EgoBlueprint: {}\n"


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
    # Last, so the rows before it keep the numbers people already type.
    assert keys({"ego_yaml": EV6})[:-1] == keys({"ego_yaml": None})


def test_row_says_whose_vehicle_it_is():
    assert "scenario's own" in run_profile._fmt("ego", {}, None, {"ego_yaml": EV6})
    assert "scenario's own" in run_profile._fmt("ego", {"ego": EV6}, None, {"ego_yaml": EV6})
    text = run_profile._fmt("ego", {"ego": RAV4}, None, {"ego_yaml": EV6})
    assert text.startswith(RAV4) and "instead of the scenario's " + EV6 in text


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
    assert _menu(monkeypatch, "") is None                       # Enter keeps the scenario's
    text = capsys.readouterr().out
    order = [text.index(b) for b in (EV6, RAV4, "vehicle.tesla.model3")]
    assert order == sorted(order) and "installed on its first run" in text
    assert _menu(monkeypatch, "2") == RAV4
    assert _menu(monkeypatch, "1", current=RAV4) is None        # back to the scenario's own


def test_menu_takes_a_typed_model_name_or_any_blueprint(monkeypatch, capsys):
    assert _menu(monkeypatch, "rav4_prime") == RAV4
    assert _menu(monkeypatch, "vehicle.lincoln.mkz_2017") == "vehicle.lincoln.mkz_2017"
    assert _menu(monkeypatch, "vehicle.acme.nope") == "vehicle.acme.nope"
    assert "neither stock CARLA nor in the library" in capsys.readouterr().out


def test_enter_keeps_a_previous_pick(monkeypatch):
    assert _menu(monkeypatch, "", current=RAV4) == RAV4


def test_preflight_installs_the_chosen_vehicle(monkeypatch, tmp_path):
    """The library check must look for the vehicle that will actually be driven."""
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


def test_app_default_vehicle_fills_a_setup_with_no_vehicle_answer(monkeypatch):
    """`--app X` and setups saved before X had a default skip the app menu, so binding fills it."""
    anl = {"id": "anl", "defaults": {"ego": RAV4}}
    monkeypatch.setattr(run_cosim.app_catalog, "find_app", lambda apps, i: anl if i == "anl" else None)
    monkeypatch.setattr(run_cosim.app_catalog, "stage_configs", lambda app: [])
    bind = lambda rec: run_cosim._bind_app(rec, [anl], {}) and rec
    assert bind({"app": "anl"})["ego"] == RAV4
    assert bind({"app": "anl", "ego": EV6})["ego"] == EV6          # a pick or --ego wins
    assert bind({"app": "anl", "ego": None})["ego"] is None         # "the scenario's own" was a pick
    anl["defaults"] = {}
    assert "ego" not in bind({"app": "anl"})
