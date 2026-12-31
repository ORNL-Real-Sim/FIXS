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


def test_dialog_returns_the_plate_only_when_asked(qapp):
    from gui import carview
    dlg = carview.CarDialog(VEHICLES, "vehicle.kia.ev6", None, plate={"text": "ab-1", "style": "TN"})
    assert dlg.result_choice() == (None, None)                     # two values, as before
    assert dlg.result_choice(plate=True) == (None, None, {"text": "AB-1", "style": "TN"})
    assert dlg.plate_style_box.currentData() == "TN"
    dlg.plate_edit.setText("")
    dlg._plate_changed()
    assert dlg.result_choice(plate=True)[2] == {"text": None, "style": "TN"}
    dlg._own_plate()
    assert dlg.result_choice(plate=True)[2] is None                 # the car's own plate
    typed = carview.CarDialog(VEHICLES, "vehicle.kia.ev6", None, plate="xy")
    assert typed.result_choice(True)[2] == {"text": "XY", "style": None}


@pytest.fixture
def box_car(tmp_path, monkeypatch):
    """The synthetic library car of test_vehicle_summary_preview, rendered with 4 views."""
    sys.path.insert(0, os.path.dirname(__file__))
    import test_vehicle_summary_preview as tp
    monkeypatch.setenv("FIXS_VEHICLE_CACHE", str(tmp_path / "vehicles"))
    bundle = tmp_path / "vehicles" / "vehicle.acme.box" / "bundle"
    (bundle / "source").mkdir(parents=True)
    (bundle / "plate").mkdir()
    (bundle / "vehicle.yaml").write_text(tp.MANIFEST, encoding="utf-8")
    tp._glb(bundle / "source" / "model.glb")
    tp._plate_png(bundle / "plate" / "plate.png")
    v = tp.summary.vehicle("vehicle.acme.box")
    tp.preview.render(v)
    tp.preview.render_turntable(v, frames=4)
    tp._plates(str(tmp_path / "vehicles" / "plates"))
    return v


def test_dialog_turns_the_car_and_letters_the_plate(qapp, box_car):
    from gui import carview
    dlg = carview.CarDialog([box_car], "vehicle.acme.box", None)
    dlg.resize(1000, 700)
    assert dlg.angle.isEnabled() and dlg.angle.maximum() == 3 and dlg.picture.can_turn
    first = dlg.picture.pixmap().toImage()
    dlg.picture.turned.emit(1)                                      # a drag step to the right
    assert dlg.frame == 1 and dlg.angle.value() == 1
    assert dlg.picture.pixmap().toImage() != first
    dlg.left_btn.click()
    dlg.left_btn.click()
    assert dlg.frame == 3                                           # turning wraps around
    assert not dlg.plate_edit.isHidden() and not dlg.plate_pic.pixmap().isNull()
    own = dlg.plate_pic.pixmap().toImage()
    dlg.plate_edit.setText("FIXS")
    dlg._plate_changed()
    lettered = dlg.plate_pic.pixmap().toImage()
    assert lettered != own
    assert [dlg.plate_style_box.itemData(i) for i in range(dlg.plate_style_box.count())] ==         [None, "generic", "IL", "TN"]                     # the state plates on this machine
    dlg.plate_style_box.setCurrentIndex(dlg.plate_style_box.findData("TN"))
    assert dlg.plate_pic.pixmap().toImage() != lettered
    assert dlg.result_choice(plate=True) == (None, None, {"text": "FIXS", "style": "TN"})


def test_dialog_hides_plate_and_turning_for_stock_cars(qapp):
    from gui import carview
    dlg = carview.CarDialog(VEHICLES, "vehicle.kia.ev6", None)
    dlg._select("vehicle.tesla.model3")
    assert dlg.plate_box.isHidden() and dlg.turn_bar.isHidden() and not dlg.angle.isEnabled()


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
    opened = []

    class Dialog:
        def __init__(self, *a, **k):
            opened.append(a[1])

        def exec(self):
            return 0
    monkeypatch.setattr(gui_app.carview, "CarDialog", Dialog)
    from PySide6.QtCore import Qt
    from PySide6.QtTest import QTest
    QTest.mouseClick(rt.car_thumb, Qt.MouseButton.LeftButton)
    assert opened == [rt.scen["ego_blueprint"]]          # the car picture opens the picker
    core.set_car_choice(str(yaml_path), "vehicle.toyota.rav4_prime", "20,40,85")
    rt._changed()
    args = rt.request().args()
    assert args[-4:] == ["--ego", "vehicle.toyota.rav4_prime", "--ego-color", "20,40,85"]
    assert "RAV4 Prime" in rt.car_text.text()
    assert "your controller" in rt.driver_text.text() and "SUMO + CARLA" in rt.sims_text.text()
    win.close()


def test_the_plate_is_kept_with_the_car_and_shown(tmp_path, monkeypatch):
    monkeypatch.setattr(core, "gui_state_path", lambda: str(tmp_path / "gui_state.json"))
    a = str(tmp_path / "a.yaml")
    core.set_car_choice(a, None, None, {"text": "CAVE 1", "style": "CA"})
    assert core.car_choice(a)["plate"] == {"text": "CAVE 1", "style": "CA"}
    core.set_car_choice(a, None, None, None)
    assert core.car_choice(a) == {}
