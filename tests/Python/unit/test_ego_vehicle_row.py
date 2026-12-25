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


def _setups(monkeypatch, *recs):
    doc = {"setups": {"s%d" % i: r for i, r in enumerate(recs)}}
    monkeypatch.setattr(run_profile, "load_doc", lambda: doc)
    monkeypatch.setattr(run_profile, "order", lambda d: list(d["setups"]))   # s0 is the latest


def test_batch_vehicle_defaults_to_the_latest_saved_setup_for_the_app(monkeypatch, tmp_path):
    installs = []
    monkeypatch.setattr(import_vehicle, "ensure_for_run",
                        lambda bp, *a, **k: installs.append((bp, k["interactive"])) or "installed")
    cfg = {"mode": "packaged", "carla_root": "/c"}
    planned = [{"app": "roosevelt", "yaml": _yaml(tmp_path)}]
    _setups(monkeypatch, {"app": "other", "ego": "vehicle.x"}, {"app": "roosevelt", "ego": RAV4})
    assert run_cosim._batch_ego(planned, False, cfg) == RAV4             # --yes: the saved car
    assert installs == [(RAV4, False)]                                   # checked before any run
    _setups(monkeypatch, {"app": "roosevelt", "ego": None}, {"app": "roosevelt", "ego": RAV4})
    assert run_cosim._batch_ego(planned, False, cfg) is None             # latest chose the scenario's
    _setups(monkeypatch)
    assert run_cosim._batch_ego(planned, False, cfg) is None
    seen = []
    monkeypatch.setattr(run_cosim, "edit_ego", lambda cur, own, c, ask=None: seen.append((cur, own)) or RAV4)
    _setups(monkeypatch, {"app": "roosevelt", "ego": RAV4})
    assert run_cosim._batch_ego(planned, True, cfg) == RAV4 and seen == [(RAV4, EV6)]
    assert run_cosim._batch_ego([{"app": "roosevelt", "yaml": _yaml(tmp_path, carla=False)}],
                                True, cfg) is None                       # no CARLA ego: not asked


def test_a_batch_gives_every_run_the_picked_vehicle_unless_ego_was_passed(tmp_path, monkeypatch):
    pytest = __import__("pytest")
    pytest.importorskip("openpyxl")
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", ".."))
    import app_catalog
    from CommonLib.fixs import batch
    scen = tmp_path / "apps" / "demo"
    scen.mkdir(parents=True)
    (scen / "c.yaml").write_text("SimulationSetup:\n  TrafficSimulatorPort: 1337\n", encoding="utf-8")
    monkeypatch.setattr(app_catalog, "apps_home", lambda app_id=None: str(tmp_path / "home" / (app_id or "")))
    apps = [app_catalog._normalize_app({"id": "demo", "maps": ["m"], "configs": ["c.yaml"]})]
    sheet = tmp_path / "s.csv"
    sheet.write_text("app\ndemo\ndemo\n", encoding="utf-8")
    ran, asked = [], []
    monkeypatch.setattr(batch, "run_sheet", lambda planned, *a, **k: ran.append(planned) or
                        [{"status": "ok"} for _ in planned])
    pick = lambda planned, ask_user: asked.append(ask_user) or RAV4
    go = lambda **kw: batch.sheet_main(str(sheet), root=str(tmp_path), apps=apps,
                                       interactive=False, yes=True, pick_ego=pick,
                                       out=lambda m: None, **kw)
    assert go() == 0 and asked == [False]
    assert all(p["argv"][-2:] == ["--ego", RAV4] for p in ran[0]) and len(ran[0]) == 2
    assert go(forwarded=["--ego", EV6]) == 0 and asked == [False]       # --ego given: not asked
    assert all(p["argv"].count("--ego") == 1 for p in ran[1])
