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
