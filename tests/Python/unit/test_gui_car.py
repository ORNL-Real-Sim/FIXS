"""The Run tab's car row and the car picker (#78): scenario facts, the flags a car choice
becomes, and the dialog's result. Window parts skip where PySide6 is missing."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "..", "scripts", "cosim"))
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from gui import core  # noqa: E402

L2 = """SimulationSetup:
  SelectedTrafficSimulator: "SUMO"
XilSetup:
  EnableXil: false
EgoSetup:
  Dynamics: virenv
  ActuationSource: user
  Controller: apps/roosevelt/ego_agent_controller.py --command-shape speed
CarlaSetup:
  EnableCosimulation: true
  EgoBlueprint: vehicle.kia.ev6
  EgoColor: "150,20,30"
"""


def test_scenario_summary_of_an_l2_yaml(tmp_path):
    p = tmp_path / "c.yaml"
    p.write_text(L2, encoding="utf-8")
    s = core.scenario_summary(str(p))
    assert s["ego_blueprint"] == "vehicle.kia.ev6" and s["ego_color"] == "150,20,30"
    assert s["driver"] == "your controller: ego_agent_controller.py"
    assert s["simulators"] == ["SUMO", "CARLA"] and s["ego_owner"] == "CARLA"
    assert core.scenario_summary(str(tmp_path / "missing.yaml")) == {}


def test_traffic_only_scenario_has_no_car(tmp_path):
    p = tmp_path / "c.yaml"
    p.write_text("SimulationSetup:\n  SelectedTrafficSimulator: SUMO\n", encoding="utf-8")
    s = core.scenario_summary(str(p))
    assert s["ego_blueprint"] is None and s["driver"] == "SUMO drives the ego"


def test_car_flags():
    req = core.RunRequest(setup="s", ego="vehicle.toyota.rav4_prime", ego_color="20,40,85")
    assert req.args() == ["--profile", "s", "--ego", "vehicle.toyota.rav4_prime",
                          "--ego-color", "20,40,85"]
    assert core.RunRequest(setup="s").args() == ["--profile", "s"]


def test_car_choice_is_kept_per_scenario(tmp_path, monkeypatch):
    monkeypatch.setattr(core, "gui_state_path", lambda: str(tmp_path / "gui_state.json"))
    a, b = str(tmp_path / "a.yaml"), str(tmp_path / "b.yaml")
    core.set_car_choice(a, "vehicle.toyota.rav4_prime", "20,40,85")
    assert core.car_choice(a) == {"ego": "vehicle.toyota.rav4_prime", "ego_color": "20,40,85"}
    assert core.car_choice(b) == {}
    core.set_car_choice(a, None, None)
    assert core.car_choice(a) == {}


# ---------------------------------------------------------------- window
VEHICLES = [
    {"id": "vehicle.kia.ev6", "title": "2023 Kia EV6", "stock": False, "cached": False,
     "installed": True, "colors": [[150, 20, 30], [20, 40, 85]], "peak_power": 239.5,
     "kpis": {"battery_kwh": 77.4}, "drive": "limited_slip_4w",
     "datasets": [{"id": "carla", "backend": "carla", "title": "CARLA", "pages": {
         "Body": [{"group": "Mass", "fields": [["Mass", 2050, "kg", "estimate"]]}]}},
                  {"id": "carmaker.EV6", "backend": "carmaker", "title": "CarMaker", "pages": {}}]},
    {"id": "vehicle.toyota.rav4_prime", "title": "RAV4 Prime", "stock": False, "cached": False,
     "colors": [[168, 171, 175]], "datasets": []},
    {"id": "vehicle.tesla.model3", "title": "vehicle.tesla.model3", "stock": True, "cached": False},
]


@pytest.fixture
def qapp():
    pytest.importorskip("gui.app", exc_type=ImportError)
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def test_dialog_keeps_the_scenario_car_until_another_is_picked(qapp):
    from gui import carview
    dlg = carview.CarDialog(VEHICLES, "vehicle.kia.ev6", "150,20,30", scenario_owner="CARLA")
    assert dlg.result_choice() == (None, None)
    assert dlg.ds_box.count() == 2 and "this scenario's" in dlg.ds_box.itemText(0)
    dlg._select("vehicle.toyota.rav4_prime")
    dlg._set_paint([168, 171, 175])
    assert dlg.result_choice() == ("vehicle.toyota.rav4_prime", "168,171,175")
    dlg._select("vehicle.kia.ev6")
    dlg._set_paint(None)
    assert dlg.result_choice() == (None, None)


def test_dialog_shows_estimates_and_stock_cars(qapp):
    from gui import carview
    dlg = carview.CarDialog(VEHICLES, "vehicle.kia.ev6", None, scenario_owner="CARLA")
    body = dlg.pages.tabs.widget(carview.PAGES.index("Body")).widget()
    texts = " ".join(w.text() for w in body.findChildren(__import__("PySide6.QtWidgets", fromlist=["QLabel"]).QLabel))
    assert "2050" in texts and "estimate" in texts
    dlg._select("vehicle.tesla.model3")
    assert "Stock CARLA vehicle" in dlg.picture.text()


def test_run_tab_passes_the_picked_car(qapp, tmp_path, monkeypatch):
    sys.path.insert(0, os.path.dirname(__file__))
    import test_gui_window as tw
    from gui import app as gui_app
    monkeypatch.setattr(core, "gui_state_path", lambda: str(tmp_path / "gui_state.json"))
    yaml_path = tmp_path / "scen_a.yaml"
    yaml_path.write_text(L2, encoding="utf-8")

    class Backend(tw.FakeBackend):
        def list_setups(self, **_):
            doc = super().list_setups()
            doc["setups"][0]["config"] = str(yaml_path)
            return doc

        def list_apps(self, **_):
            doc = super().list_apps()
            doc["apps"][0]["configs"][0]["staged"] = str(yaml_path)
            return doc

        def list_vehicles(self, **_):
            return {"vehicles": VEHICLES}

    win = gui_app.MainWindow(engine="run_cosim.py", backend=Backend())
    tw._pump(qapp, lambda: win.run_tab.setups and win.run_tab.vehicles)
    rt = win.run_tab
    assert "2023 Kia EV6" in rt.car_text.text() and rt.car_btn.isEnabled()
    assert "--ego" not in rt.request().args()
    core.set_car_choice(str(yaml_path), "vehicle.toyota.rav4_prime", "20,40,85")
    rt._changed()
    args = rt.request().args()
    assert args[-4:] == ["--ego", "vehicle.toyota.rav4_prime", "--ego-color", "20,40,85"]
    assert "RAV4 Prime" in rt.car_text.text()
    assert "your controller" in rt.driver_text.text() and "SUMO + CARLA" in rt.sims_text.text()
    win.close()
