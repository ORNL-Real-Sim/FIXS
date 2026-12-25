"""Scenario tab board (#142): one CARLA, the same on/off everywhere, removal that says
what it takes out, wire labels that never sit on a block. Runs headless."""
import os
import sys
import time

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "scripts", "cosim"))
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("gui.app", exc_type=ImportError)
from PySide6.QtWidgets import QApplication  # noqa: E402

from gui import scenario_canvas as sc  # noqa: E402
import test_scenario_model as tsm  # noqa: E402


@pytest.fixture(scope="module")
def qapp():
    return QApplication.instance() or QApplication([])


@pytest.fixture
def canvas(qapp, tmp_path, monkeypatch):
    monkeypatch.setenv("USERPROFILE", str(tmp_path))
    monkeypatch.setenv("HOME", str(tmp_path))
    cv = sc.ScenarioCanvas()
    cv.resize(1100, 720)
    cv.show()
    yield cv
    cv.close()


def _pump(qapp, t=0.05):
    end = time.time() + t
    while time.time() < end:
        qapp.processEvents()


def _l2(tmp_path):
    p = tmp_path / "l2.yaml"
    p.write_text(tsm.L2, encoding="utf-8", newline="")
    return str(p)


def test_one_carla_block_with_one_switch(canvas, qapp, tmp_path):
    canvas.load(_l2(tmp_path))
    assert "carla" in canvas.items and "carla_server" not in canvas.items
    canvas.select("carla")
    _pump(qapp)
    switches = canvas.inspector.widget().findChildren(sc.Switch)
    assert len(switches) == 1 and switches[0].isChecked()
    switches[0].click()
    _pump(qapp)
    assert canvas.model.get("CarlaSetup", "EnableCosimulation") is False
    assert not canvas.items["carla"].block.enabled
    assert canvas.dirty and len(canvas.model.changed_lines()) == 1


def test_fixed_blocks_have_no_switch_and_say_why(canvas, qapp, tmp_path):
    canvas.load(_l2(tmp_path))
    for bid in ("hub", "traffic"):
        canvas.select(bid)
        _pump(qapp)
        w = canvas.inspector.widget()
        assert not w.findChildren(sc.Switch)
        texts = " ".join(lab.text() for lab in w.findChildren(sc.QLabel))
        assert "Always part of a scenario" in texts
        canvas.delete_selected()
        assert not canvas.dirty and canvas.board.toast.isVisibleTo(canvas.board)
        assert "cannot be removed" in canvas.board.toast.text()


def test_delete_asks_with_what_it_removes(canvas, tmp_path):
    canvas.load(_l2(tmp_path))
    asked = []
    canvas._confirm = lambda title, text: (asked.append(text), False)[1]
    canvas.select("carla")
    canvas.delete_selected()
    assert "CarlaSetup" in canvas.model.doc and "the whole CarlaSetup section" in asked[0]
    assert "switch it off instead" in asked[0]
    canvas._confirm = lambda title, text: True
    canvas.delete_selected()
    assert "CarlaSetup" not in canvas.model.doc and "carla" not in canvas.items


def test_use_in_run_only_for_a_file_the_run_tab_is_not_on(canvas, tmp_path):
    path = _l2(tmp_path)
    canvas.load(path)
    assert canvas.use_btn.isHidden() and not canvas.run_note.isHidden()
    other = tmp_path / "other.yaml"
    other.write_text(tsm.L2, encoding="utf-8")
    canvas.load(str(other), as_run=False)
    assert not canvas.use_btn.isHidden() and canvas.run_note.isHidden()
    got = []
    canvas.useInRun.connect(got.append)
    canvas.use_in_run()
    assert got == [str(other)] and canvas.use_btn.isHidden()


def test_save_emits_saved_and_writes_in_place(canvas, tmp_path):
    path = _l2(tmp_path)
    canvas.load(path)
    assert not canvas.save_btn.isEnabled()
    got = []
    canvas.saved.connect(got.append)
    canvas.model.set("SumoSetup", "SpeedMode", 32)
    canvas.edited()
    assert canvas.save_btn.isEnabled()
    canvas.save()
    assert got == [path]
    with open(path, encoding="utf-8", newline="") as f:
        assert f.read() == tsm.L2.replace("SpeedMode: 31", "SpeedMode: 32")


def test_tidy_puts_blocks_back(canvas, tmp_path):
    canvas.load(_l2(tmp_path))
    home = canvas.items["traffic"].pos()
    canvas.items["traffic"].setPos(home.x() + 300, home.y() + 200)
    assert canvas.positions["traffic"] != (home.x(), home.y())
    canvas.tidy()
    assert canvas.items["traffic"].pos() == home


def test_empty_board_selection_shows_scenario_settings(canvas, qapp, tmp_path):
    canvas.load(_l2(tmp_path))
    _pump(qapp)
    w = canvas.inspector.widget()
    texts = " ".join(lab.text() for lab in w.findChildren(sc.QLabel))
    assert "SimulationEndTime" in texts and "Dynamics" in texts


@pytest.mark.parametrize("path", tsm.CONFIGS, ids=lambda p: os.path.basename(p))
def test_wire_labels_never_sit_on_a_block(canvas, path):
    if not canvas.load(path):
        pytest.skip("unreadable")
    rects = [it.rect() for it in canvas.items.values()]
    for wi in canvas.wire_items.values():
        if wi.label.text:
            lr = wi.label.sceneBoundingRect()
            assert not any(lr.intersects(r) for r in rects), wi.wire.id
    labels = [wi.label.sceneBoundingRect() for wi in canvas.wire_items.values() if wi.label.text]
    for i, a in enumerate(labels):
        assert not any(a.intersects(b) for b in labels[i + 1:])


def test_undo_redo_from_the_bar_and_keys(canvas, qapp, tmp_path):
    canvas.load(_l2(tmp_path))
    assert not canvas.undo_btn.isEnabled() and "Nothing to undo" in canvas.undo_btn.toolTip()
    canvas.set_enabled("carla", False)
    assert canvas.undo_btn.toolTip().startswith("Undo: switch CARLA off")
    canvas.undo()
    assert not canvas.dirty and canvas.items["carla"].block.enabled
    assert canvas.redo_btn.toolTip().startswith("Redo: switch CARLA off")
    canvas.redo()
    assert not canvas.items["carla"].block.enabled
    canvas.revert()
    assert not canvas.dirty and canvas.undo_btn.toolTip().startswith("Undo: revert to the file")
    canvas.undo()
    assert not canvas.items["carla"].block.enabled
    canvas.load(_l2(tmp_path))
    assert not canvas.undo_btn.isEnabled()          # a load starts a fresh history


def test_a_typed_field_is_one_undo_step(canvas, qapp, tmp_path):
    canvas.load(_l2(tmp_path))
    canvas._set("SimulationSetup", "SimulationEndTime", 3600)
    assert canvas.undo_btn.toolTip().startswith("Undo: set End time (s) to 3600")
    canvas.undo()
    assert canvas.model.get("SimulationSetup", "SimulationEndTime") is None


def test_new_from_a_template_asks_where_on_first_save(canvas, qapp, tmp_path, monkeypatch):
    canvas.new_scenario("sumo_carla")
    assert canvas.model.path is None and "carla" in canvas.items
    assert canvas.save_btn.isEnabled() and not canvas.modified.isHidden()
    target = tmp_path / "mine.yaml"
    asked = []
    monkeypatch.setattr(sc.QFileDialog, "getSaveFileName",
                        lambda _w, _t, start, _f: (asked.append(start), (str(target), ""))[1])
    got = []
    canvas.saved.connect(got.append)
    canvas.save()
    assert asked[0].endswith("scenario_sumo_carla.yaml")
    assert got == [str(target)] and canvas.model.path == str(target)
    assert target.read_text(encoding="utf-8") == next(t[4] for t in sc.sm.TEMPLATES
                                                      if t[0] == "sumo_carla")
    assert not canvas.save_btn.isEnabled()


def test_duplicate_as_new_keeps_the_edits_and_drops_the_file(canvas, tmp_path):
    path = _l2(tmp_path)
    canvas.load(path)
    canvas.set_enabled("carla", False)
    canvas.duplicate_as_new()
    assert canvas.model.path is None and canvas.model.name == "Copy of l2.yaml"
    assert canvas.model.get("CarlaSetup", "EnableCosimulation") is False
    assert canvas._suggest == "l2_copy.yaml"
    with open(path, encoding="utf-8", newline="") as f:
        assert f.read() == tsm.L2


def test_duplicate_block_and_escape(canvas, qapp, tmp_path):
    canvas.load(_l2(tmp_path))
    canvas.select("app:4430")
    canvas.duplicate_block("app:4430")
    assert canvas.selected == "app:4450" and "app:4450" in canvas.items
    canvas.deselect()
    assert canvas.selected is None
    texts = " ".join(lab.text() for lab in canvas.inspector.widget().findChildren(sc.QLabel))
    assert "SimulationEndTime" in texts
    menu = canvas.board_menu(sc.QPointF(0, 0))
    assert menu.actions()[0].text() == "Add component"
    assert len(menu.actions()[0].menu().actions()) == len(sc.sm.PALETTE)


def test_data_log_says_who_writes_it_and_warns_without_carla(canvas, qapp, tmp_path):
    p = tmp_path / "log.yaml"
    p.write_text(tsm.L2 + "DataLogSetup:\n  EnableDataLog: true\n", encoding="utf-8")
    canvas.load(str(p))
    assert canvas._bottom_folded
    canvas.select("datalog")
    _pump(qapp)
    texts = " ".join(lab.text() for lab in canvas.inspector.widget().findChildren(sc.QLabel))
    assert "Written by the CARLA bridge" in texts and "Nothing writes" not in texts
    canvas.set_enabled("carla", False)
    _pump(qapp)
    assert not canvas._bottom_folded and "1 warning" in canvas.bottom.tabText(0)
    texts = " ".join(lab.text() for lab in canvas.inspector.widget().findChildren(sc.QLabel))
    assert "Nothing writes this log" in texts
