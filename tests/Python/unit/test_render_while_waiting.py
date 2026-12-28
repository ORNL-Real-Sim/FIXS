"""While the bridge waits long for an exchange, CARLA renders freely; synchronous mode is back before it returns.
Also: the config keys that turn this and the view prewarm off, and the end-of-run entry report.

    python -m pytest tests/Python/unit/test_render_while_waiting.py
"""
from __future__ import annotations

import time
from types import SimpleNamespace

import pytest
import yaml

from CommonLib import fixs
from CommonLib.ConfigHelper import ConfigHelper
from CommonLib.VirEnv import VirEnvCore

pytest.importorskip("carla", reason="needs the CARLA PythonAPI")
from Carla.VirEnv import mainVirCarla as mvc                     # noqa: E402


class _Settings:
    def __init__(self, sync):
        self.synchronous_mode = sync


class _World:
    def __init__(self):
        self.current = _Settings(True)
        self.applied = []

    def get_settings(self):
        return _Settings(self.current.synchronous_mode)

    def apply_settings(self, s):
        self.applied.append(s)
        self.current = s


def _core(monkeypatch, log, delay=0.0):
    core = VirEnvCore()
    core.ENABLE_REALSIM = True
    core.processStep = lambda *a: (0, None)

    def recv():
        log.append("recv")
        time.sleep(delay)
    monkeypatch.setattr(fixs, "recv", recv)
    monkeypatch.setattr(fixs, "sim", SimpleNamespace(state=0, time=0.1))
    return core


def test_the_exchange_is_received_inside_the_hosts_wait():
    log = []

    class _Wait:
        def __enter__(self):
            log.append("enter")

        def __exit__(self, *exc):
            log.append("exit")

    mp = pytest.MonkeyPatch()
    try:
        core = _core(mp, log)
        core.recvWait = _Wait
        core.runStep(0.1)
    finally:
        mp.undo()
    assert log == ["enter", "recv", "exit"]


def test_with_no_hook_the_exchange_is_received_bare(monkeypatch):
    log = []
    _core(monkeypatch, log).runStep(0.1)
    assert log == ["recv"]


def test_a_long_wait_renders_freely_and_restores_the_same_settings():
    world = _World()
    before = world.current
    with mvc.renderWhileWaiting(world, 0.02):
        time.sleep(0.2)
    assert [s.synchronous_mode for s in world.applied] == [False, True]
    assert world.applied[-1].synchronous_mode is True and world.current.synchronous_mode is True
    assert before.synchronous_mode is True


def test_a_short_wait_leaves_carla_alone():
    world = _World()
    with mvc.renderWhileWaiting(world, 0.5):
        pass
    time.sleep(0.6)                                    # past the threshold: the timer must be gone
    assert world.applied == []


def test_a_failed_wait_still_restores_sync():
    world = _World()
    with pytest.raises(RuntimeError):
        with mvc.renderWhileWaiting(world, 0.02):
            time.sleep(0.2)
            raise RuntimeError("traffic simulator ended the run")
    assert world.current.synchronous_mode is True


def _carlaSetup(tmp_path, carla):
    doc = {"SimulationSetup": {"EnableRealSim": True, "SimulationEndTime": 100, "SelectedTrafficSimulator": "SUMO",
                               "VehicleMessageField": ["id", "speed"]},
           "CarlaSetup": dict({"EnableCosimulation": True}, **carla)}
    p = tmp_path / "c.yaml"
    p.write_text(yaml.safe_dump(doc), encoding="utf-8")
    cfg = ConfigHelper()
    cfg.getConfig(str(p))
    return cfg.Carla_setup


def test_render_while_waiting_is_on_and_view_prewarm_off_unless_the_yaml_says(tmp_path):
    default = _carlaSetup(tmp_path, {})
    assert default["ViewPrewarm"] is False and default["RenderWhileWaiting"] is True
    flipped = _carlaSetup(tmp_path, {"ViewPrewarm": True, "RenderWhileWaiting": False})
    assert flipped["ViewPrewarm"] is True and flipped["RenderWhileWaiting"] is False


def _step(watch, phase, simTime, ego, recv=0.0, flush=0.0, pacing=0.0, sleep=0.0):
    watch.stepStart(phase)
    phase["fixs recv"] += recv
    phase["flush batch"] += flush
    phase["pacing sleep"] += pacing
    time.sleep(sleep)
    watch.stepEnd(phase, simTime, ego)


def test_the_entry_report_is_the_slowest_step_after_the_one_the_ego_enters_in():
    """The entering step (it holds the warm-up's wait) and steps past the window are not counted."""
    w = mvc.EntryWatch(3)
    ph = {"fixs recv": 0.0, "flush batch": 0.0, "pacing sleep": 0.0}
    _step(w, ph, 0.1, False, sleep=0.05)                       # before entry
    _step(w, ph, 0.2, True, recv=90.0, sleep=0.05)             # the entering step
    _step(w, ph, 0.3, True, flush=0.010, sleep=0.010)
    _step(w, ph, 0.4, True, flush=0.030, sleep=0.030)          # the slowest in the window
    _step(w, ph, 0.5, True, flush=0.005, pacing=0.1, sleep=0.105)   # realtime pacing's sleep is not the step's cost
    _step(w, ph, 0.6, True, flush=0.2, sleep=0.2)              # past the window
    ms, t, d = w.worst
    assert w.enteredAt == pytest.approx(0.2) and t == pytest.approx(0.4)
    assert 25 < ms < 150 and d["flush batch"] == pytest.approx(30.0)
    assert "flush batch 30" in w.report()


def test_no_entry_no_report():
    w = mvc.EntryWatch(3)
    ph = {"fixs recv": 0.0, "flush batch": 0.0, "pacing sleep": 0.0}
    _step(w, ph, 0.1, False)
    assert w.report() is None
