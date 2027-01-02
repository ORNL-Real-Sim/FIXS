"""The FIXS window's form -> engine flags, with a canned backend (#78).

Skipped where PySide6 is not installed: the window is optional, and core.py (where
the flags and the process handling live) is covered by test_gui_core.py without
it. Runs headless (QT_QPA_PLATFORM=offscreen)."""
import os
import sys
import time

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__),
                                "..", "..", "..", "scripts", "cosim"))
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

# gui.app readies Qt's DLL search itself before it imports PySide6, so it is the
# module to probe for; importing PySide6 first would skip that step.
gui_app = pytest.importorskip("gui.app", exc_type=ImportError)
from PySide6.QtWidgets import QApplication  # noqa: E402


class FakeBackend:
    """What the engine's --list/--version/--doctor would answer."""

    def list_setups(self, **_):
        return {"last": "mlk_headless", "setups": [
            {"name": "mlk_headless", "app": "mlk", "map": "mlk_no_signal",
             "config": "C:/fixs/apps/mlk/scen_a.yaml", "sumo_gui": False,
             "summary": "mlk | mlk_no_signal | scen_a.yaml | headless"},
            {"name": "uga_default", "app": None, "map": "uga_untextured",
             "config": None, "sumo_gui": True, "summary": "no app | uga"}]}

    def list_apps(self, **_):
        return {"apps": [
            {"id": "mlk", "title": "MLK eco-driving", "maps": ["mlk", "mlk_uturn"],
             "launch": "eco.py --rate 0.0",
             "configs": [{"title": "L2 (default)", "source": "s/scen_a.yaml",
                          "staged": "C:/fixs/apps/mlk/scen_a.yaml", "engine": "py"},
                         {"title": "SUMO only", "source": "s/scen_b.yaml",
                          "staged": "C:/fixs/apps/mlk/scen_b.yaml", "engine": "py"}]},
            {"id": "roosevelt", "title": "Roosevelt", "maps": ["roosevelt"],
             "launch": None, "configs": []}]}

    def list_maps(self, **_):
        return {"maps": [{"name": "mlk_no_signal", "cooked": True, "cached": True,
                          "library": True, "title": "MLK"},
                         {"name": "uga_untextured", "cooked": True, "cached": False,
                          "library": True, "title": "UGA"}]}

    def version(self, **_):
        return {"fixs": "v0.10.0", "host": "box", "python": sys.executable,
                "modules": {"carla": True, "traci": False}, "carla_mode": "source",
                "carla_root": "C:/carla", "ue4_root": "C:/ue4",
                "carla_host": "localhost", "carla_port": 2000}

    def doctor(self, **_):
        return {"worst": "WARN", "host": "box", "role": "traffic", "rows": [
            {"section": "SUMO", "label": "binary", "status": "OK", "detail": "x"},
            {"section": "CARLA", "label": "reachable", "status": "WARN",
             "detail": "not up"}]}


@pytest.fixture(scope="module")
def qapp():
    return QApplication.instance() or QApplication([])


@pytest.fixture(autouse=True)
def _own_gui_state(tmp_path, monkeypatch):
    """The window remembers panels, cars and CARLA folders; keep that out of ~/.fixs."""
    from gui import core
    monkeypatch.setattr(core, "gui_state_path", lambda: str(tmp_path / "gui_state.json"))


@pytest.fixture
def win(qapp):
    w = gui_app.MainWindow(engine="run_cosim.py", backend=FakeBackend())
    _pump(qapp, lambda: w.run_tab.setups and w.fp)
    yield w
    w.close()


def _pump(qapp, pred, timeout=10):
    end = time.time() + timeout
    while time.time() < end:
        qapp.processEvents()
        if pred():
            return
        time.sleep(0.02)
    raise AssertionError("the window never finished loading")


def _args(w):
    return w.run_tab.request().args()


def test_opens_on_the_last_setup_and_runs_it_as_is(win):
    rt = win.run_tab
    assert rt.setup_list.currentItem().data(0x0100) == "mlk_headless"
    assert rt.map_box.currentText() == "mlk_no_signal"
    assert rt.config_box.currentData() == "C:/fixs/apps/mlk/scen_a.yaml"
    assert not rt.sumo_gui.isChecked()
    assert _args(win) == ["--profile", "mlk_headless"]
    assert rt.command.toPlainText().endswith("--profile mlk_headless")


def test_only_what_changed_is_passed(win):
    rt = win.run_tab
    rt.map_box.setEditText("mlk_uturn")
    rt.sumo_gui.setChecked(True)
    rt.app_args.setText("--rate 0.3")
    assert _args(win) == ["--profile", "mlk_headless", "--map", "mlk_uturn",
                          "--sumo-gui", "--app-args", "--rate 0.3"]


def test_new_run_starts_on_the_apps_first_scenario(win):
    rt = win.run_tab
    rt.setup_list.setCurrentRow(0)                       # + New run
    assert rt.app_box.currentData() == "mlk"
    assert rt.map_box.currentText() == "mlk"
    assert _args(win) == ["--fresh", "--app", "mlk", "--map", "mlk",
                          "--config", "C:/fixs/apps/mlk/scen_a.yaml"]


def test_app_without_a_program_takes_no_arguments(win):
    rt = win.run_tab
    rt.setup_list.setCurrentRow(0)
    rt.app_box.setCurrentIndex(rt.app_box.findData("roosevelt"))
    assert not rt.app_args.isEnabled()
    assert rt.config_box.currentData() is None          # automatic
    assert _args(win) == ["--fresh", "--app", "roosevelt", "--map", "roosevelt"]


def test_scenario_tab_follows_the_run_form(win):
    assert win.scenario_tab.path == "C:/fixs/apps/mlk/scen_a.yaml"


def test_machine_tab_prefills_setup_and_shows_doctor(win, qapp):
    mt = win.machine_tab
    assert mt._mode() == "source"
    assert mt.ue4_root.text() == os.path.normpath("C:/ue4")
    mt.run_doctor()
    _pump(qapp, lambda: mt.tree.topLevelItemCount() == 2)
    assert "warnings" in mt.verdict.text()
    assert "reachable: not up" in mt.rows["carla"].problem.text()
    assert not mt.report.isVisibleTo(mt)                  # the full report stays folded


def test_log_filter(qapp):
    log = gui_app.LogView()
    for line in ("[SUMO] up", "[TL] warm-up", "[cosim]   DEAD SUMO exited",
                 "[APP] ok"):
        log.add(line)
    log._flush()
    assert log.view.toPlainText().count("\n") == 3
    log.filter.setCurrentText("Problems only")
    assert log.view.toPlainText() == "[cosim]   DEAD SUMO exited"
    log.filter.setCurrentText("SUMO")
    assert log.view.toPlainText() == "[SUMO] up"


def test_a_saved_carla_change_reaches_the_run_tab(win, qapp):
    """The Machine tab's save re-reads the machine; the Run tab and header follow."""
    rt, mt = win.run_tab, win.machine_tab
    assert "Source build" in rt.carla_text.text()
    reloads = []
    win.machineChanged.connect(lambda: reloads.append(1))
    win.backend.version = lambda **_: {**FakeBackend().version(), "carla_mode": "packaged",
                                       "carla_root": "D:/CARLA_0.9.15", "ue4_root": None}
    win.refresh_fingerprint()
    _pump(qapp, lambda: "Packaged" in rt.carla_text.text())
    assert reloads and "Packaged release" in win.header.toolTip()
    assert mt._mode() == "packaged" and mt.carla_root.text() == os.path.normpath("D:/CARLA_0.9.15")


def test_switching_carla_mode_keeps_each_folder_and_says_it_is_not_saved(win):
    mt = win.machine_tab
    src = next(b for b in mt.mode_group.buttons() if b.property("mode") == "source")
    pkg = next(b for b in mt.mode_group.buttons() if b.property("mode") == "packaged")
    pkg.setChecked(True)
    assert mt.carla_root.text() == "" and "Not saved" in mt.setup_state.text()
    assert mt.setup_btn.isEnabled()
    mt.known["packaged"] = {"carla_root": "D:/CARLA_pkg"}
    src.setChecked(True)
    assert mt.carla_root.text() == os.path.normpath("C:/carla")       # the saved source folder
    assert "In use" in mt.setup_state.text() and not mt.setup_btn.isEnabled()
    pkg.setChecked(True)
    assert mt.carla_root.text() == os.path.normpath("D:/CARLA_pkg")


def test_setups_list_is_optional_and_mirrors_the_combo(win):
    rt = win.run_tab
    assert not rt.list_panel.isVisibleTo(win)
    rt.list_btn.setChecked(True)
    assert rt.list_panel.isVisibleTo(win)
    rt.setup_box.setCurrentIndex(rt.setup_box.findData("uga_default"))
    assert rt.setup_list.currentItem().data(0x0100) == "uga_default"
    assert rt.request().setup == "uga_default"


def test_the_rows_and_map_divider_is_remembered(win, qapp):
    from gui import core
    rt = win.run_tab
    win.resize(1400, 900)
    win.show()
    _pump(qapp, lambda: rt.body_split.sizes()[2] > 0)
    sizes = rt.body_split.sizes()
    both = sizes[1] + sizes[2]
    rt.body_split.moveSplitter(sizes[0] + round(both * 0.7), 2)
    rt._col_timer.timeout.emit()
    assert abs(core.ui_pref("map_share") - 0.3) < 0.05
    again = gui_app.MainWindow(engine="run_cosim.py", backend=FakeBackend())
    again.resize(1400, 900)
    again.show()
    _pump(qapp, lambda: again.run_tab.body_split.sizes()[2] > 0)
    s2 = again.run_tab.body_split.sizes()
    again.close()
    assert abs(s2[2] / (s2[1] + s2[2]) - 0.3) < 0.05


def test_the_wheel_scrolls_past_a_drop_down_until_it_is_clicked(qapp):
    from PySide6.QtCore import QPoint, QPointF, Qt
    from PySide6.QtGui import QWheelEvent
    from PySide6.QtWidgets import QComboBox, QLineEdit, QScrollArea, QVBoxLayout, QWidget
    from gui import style
    style.apply(qapp)
    area = QScrollArea()
    area.setWidgetResizable(True)
    inner = QWidget()
    lay = QVBoxLayout(inner)
    other = QLineEdit()
    box = QComboBox()
    box.addItems(["SUMO", "VISSIM"])
    lay.addWidget(other)
    lay.addWidget(box)
    lay.addSpacing(2000)
    area.setWidget(inner)
    area.resize(300, 300)
    area.show()
    other.setFocus()
    qapp.processEvents()

    def wheel():
        pos = QPointF(box.width() / 2, box.height() / 2)
        QApplication.sendEvent(box, QWheelEvent(
            pos, QPointF(box.mapToGlobal(pos.toPoint())), QPoint(0, 0), QPoint(0, -120),
            Qt.MouseButton.NoButton, Qt.KeyboardModifier.NoModifier, Qt.ScrollPhase.NoScrollPhase, False))
        qapp.processEvents()

    assert box.focusPolicy() == Qt.FocusPolicy.StrongFocus
    wheel()
    assert box.currentText() == "SUMO"
    assert area.verticalScrollBar().value() > 0
    box.setFocus()
    wheel()
    assert box.currentText() == "VISSIM"
    area.close()


def test_the_window_opens_where_it_was_closed(qapp, monkeypatch):
    from gui import core
    first = gui_app.MainWindow(engine="run_cosim.py", backend=FakeBackend())
    first.place()
    avail = first.screen().availableGeometry()
    assert first.width() >= min(int(avail.width() * 0.85), first.minimumSizeHint().width())
    first.show()
    qapp.processEvents()
    first.close()
    saved = core.ui_pref("window")
    assert saved == bytes(first.saveGeometry().toHex()).decode()
    seen = []
    monkeypatch.setattr(gui_app.MainWindow, "restoreGeometry",
                        lambda self, data: seen.append(bytes(data.toHex()).decode()) or True)
    again = gui_app.MainWindow(engine="run_cosim.py", backend=FakeBackend())
    again.place()
    assert seen == [saved]
    again.close()


class TwoControllers(FakeBackend):
    """A second controller for the MLK maps that offers the same scenario yaml."""

    def list_apps(self, **_):
        doc = super().list_apps()
        doc["apps"].append({"id": "mlk_traci", "title": "MLK via TraCI", "maps": ["mlk", "mlk_uturn"],
                            "launch": "eco_traci.py", "configs": [
                                {"title": "L2", "source": "s/scen_a.yaml",
                                 "staged": "C:/fixs/apps/mlk_traci/scen_a.yaml", "engine": "py"}]})
        return doc


def test_a_map_change_picks_a_controller_that_lists_it(win):
    rt = win.run_tab
    rt.map_box.setEditText("roosevelt")
    assert rt.app_box.currentData() == "roosevelt" and rt.map_box.currentText() == "roosevelt"
    assert "Switched the controller" in rt.setup_note.text()


def test_a_controller_change_keeps_the_map_and_the_same_yaml(qapp):
    w = gui_app.MainWindow(engine="run_cosim.py", backend=TwoControllers())
    _pump(qapp, lambda: w.run_tab.setups and w.fp)
    rt = w.run_tab
    rt.map_box.setEditText("mlk_uturn")
    rt.app_box.setCurrentIndex(rt.app_box.findData("mlk_traci"))
    assert rt.map_box.currentText() == "mlk_uturn"
    assert rt.config_box.currentData() == "C:/fixs/apps/mlk_traci/scen_a.yaml"
    w.close()
