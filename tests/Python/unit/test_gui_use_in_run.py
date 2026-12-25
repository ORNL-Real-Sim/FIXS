"""Use in Run tab: a yaml saved in the Scenario tab becomes the Run tab's scenario."""
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(__file__))
tw = pytest.importorskip("test_gui_window", exc_type=ImportError)


def test_saved_yaml_is_selected_and_the_run_tab_shown(qapp, tmp_path):
    from gui import app as gui_app
    win = gui_app.MainWindow(engine="run_cosim.py", backend=tw.FakeBackend())
    tw._pump(qapp, lambda: win.run_tab.setups)
    path = tmp_path / "mine.yaml"
    path.write_text("SimulationSetup:\n  SelectedTrafficSimulator: SUMO\n", encoding="utf-8")
    win.tabs.setCurrentWidget(win.scenario_tab)
    win.scenario_tab.useInRun.emit(str(path))
    assert win.tabs.currentWidget() is win.run_tab
    assert os.path.normcase(win.run_tab._config()) == os.path.normcase(str(path))
    assert "--config" in win.run_tab.request().args()
    win.scenario_tab.useInRun.emit(str(path))           # again: no duplicate entry
    labels = [win.run_tab.config_box.itemText(i) for i in range(win.run_tab.config_box.count())]
    assert labels.count("mine.yaml") == 1
    win.close()


@pytest.fixture
def qapp():
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def test_a_save_in_the_scenario_tab_refreshes_the_run_tab(qapp, monkeypatch):
    from gui import app as gui_app
    win = gui_app.MainWindow(engine="run_cosim.py", backend=tw.FakeBackend())
    tw._pump(qapp, lambda: win.run_tab.setups)
    seen = []
    monkeypatch.setattr(win.run_tab, "_refresh_loadout", lambda: seen.append(1))
    win.scenario_tab.canvas.saved.emit("C:/fixs/apps/mlk/scen_a.yaml")
    assert seen
    win.close()
