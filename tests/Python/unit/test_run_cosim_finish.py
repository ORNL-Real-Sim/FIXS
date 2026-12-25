"""A run ended by fixs.finish(), and what the rig leaves for --run-info (#494).

The bridge and the app are stand-in processes here: the bridge stops on the app's
finish, sends the rig its STOP and exits 0, as mainVirCarla does without CARLA.

Run:  pytest tests/Python/unit/test_run_cosim_finish.py -v
"""
import json
import os
import subprocess
import sys
import textwrap
import time
from types import SimpleNamespace

import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "scripts", "cosim"))
import run_cosim  # noqa: E402
from CommonLib import fixs  # noqa: E402
from CommonLib.xil import link  # noqa: E402
from tests.Python.unit.test_xil_rig import FakeRig, _bench, _code_of  # noqa: E402


@pytest.fixture
def run_dir(tmp_path, monkeypatch):
    d = tmp_path / "run"
    d.mkdir()
    monkeypatch.setattr(run_cosim, "_RUN", SimpleNamespace(dir=str(d), id="r1", lease={}))
    monkeypatch.setattr(run_cosim, "_RUN_INFO", str(tmp_path / "run_info.json"))
    monkeypatch.setenv("FIXS_RUN_DIR", str(d))
    yield d
    fixs._finishReason = None


def _py(code, **env):
    return subprocess.Popen([sys.executable, "-c", textwrap.dedent(code)], cwd=ROOT,
                            env=dict(os.environ, **env))


def test_the_marker_names_are_the_ones_fixs_and_the_rig_write():
    assert run_cosim.FINISH_FILE == fixs.FINISH_FILE
    assert run_cosim.RIG_FAULT_FILE == link.RIG_FAULT_FILE
    assert run_cosim.RIG_START_FILE == link.RIG_START_FILE


def test_finish_reason_is_read_from_the_run_dir(run_dir):
    assert run_cosim._finish_reason() is None
    assert fixs.finish("trip done")
    assert run_cosim._finish_reason() == "trip done"


def test_markers_are_read_where_the_run_writes_them_not_the_lease_dir(run_dir, tmp_path,
                                                                       monkeypatch):
    """FIXS_RUN_DIR may be elsewhere than the lease dir (a sheet batch's <run>/fixs/)."""
    files = tmp_path / "batch_run" / "fixs"
    files.mkdir(parents=True)
    monkeypatch.setenv("FIXS_RUN_DIR", str(files))
    _info(run_dir)
    rig = link.UdpRig("127.0.0.1", 1, 0, log=lambda m: None)
    try:
        with pytest.raises(link.RigError):
            raise rig._fault("rig 127.0.0.1:1 reported a fault (3)")
    finally:
        rig.close()
    assert fixs.finish("trip done")
    assert not os.listdir(run_dir)
    assert run_cosim._finish_reason() == "trip done"
    run_cosim._fold_run_markers()
    assert _read_info()["rig_fault"] is True


def test_after_a_finish_the_front_shuts_down_then_the_app_exits(run_dir):
    front = _py("import time; time.sleep(1.5)")
    app = _py("import time; time.sleep(2.5)")
    t0 = time.monotonic()
    run_cosim._await_finish("mainVirCarla", front, app)
    assert front.returncode == 0 and app.returncode == 0
    assert time.monotonic() - t0 >= 2.0


def test_a_front_that_never_exits_is_given_up_on(run_dir, monkeypatch):
    monkeypatch.setattr(run_cosim, "FINISH_GRACE_S", 0.5)
    front = _py("import time; time.sleep(30)")
    try:
        t0 = time.monotonic()
        run_cosim._await_finish("mainVirCarla", front, None)
        assert time.monotonic() - t0 < 10 and front.poll() is None
    finally:
        front.kill()
        front.wait()


def _info(run_dir):
    with open(run_cosim._RUN_INFO, "w", encoding="utf-8") as f:
        json.dump({"run": "r1"}, f)


def _read_info():
    with open(run_cosim._RUN_INFO, encoding="utf-8") as f:
        return json.load(f)


def test_a_run_without_rig_markers_leaves_run_info_alone(run_dir):
    _info(run_dir)
    run_cosim._fold_run_markers()
    assert _read_info() == {"run": "r1"}


def test_a_rig_fault_reaches_run_info(run_dir):
    _info(run_dir)
    rig = link.UdpRig("127.0.0.1", 1, 0, log=lambda m: None)
    try:
        rig._stamp(time.struct_time((2026, 12, 8, 14, 32, 5, 1, 342, 0)))
        with pytest.raises(link.RigError):
            raise rig._fault("rig 127.0.0.1:1 reported a fault (3)")
    finally:
        rig.close()
    run_cosim._fold_run_markers()
    info = _read_info()
    assert info["rig_fault"] is True and "fault" in info["rig_fault_error"]
    assert (info["start_stamp"], info["start_date"]) == (143205, "2026-12-08")


def test_record_run_folds_the_markers_at_exit_once(run_dir, tmp_path, monkeypatch):
    registered = []
    monkeypatch.setattr("atexit.register", registered.append)
    monkeypatch.setattr(run_cosim, "_FOLD_AT_EXIT", [])
    stack = tmp_path / "stack.yaml"
    stack.write_text("SimulationSetup: {}\n", encoding="utf-8")
    run_cosim._record_run(str(stack), str(stack))
    run_cosim._record_run(str(stack), str(stack))
    assert registered == [run_cosim._fold_run_markers]
    assert "rig_fault" not in _read_info()


def test_a_run_ended_by_finish_stops_the_rig_and_succeeds(run_dir):
    """App calls fixs.finish; the bridge stops at its next step, sends STOP, exits 0."""
    fake = FakeRig(_bench)
    fake.start()
    bridge = _py(f"""
        import sys, time
        from CommonLib import fixs
        from CommonLib.xil.link import UdpRig
        rig = UdpRig('127.0.0.1', {fake.port}, {fake.reply_port}, resend_s=0.2,
                     log=lambda m: None)
        rig.start(0.0)
        while fixs._finishRequested() is None:
            rig.exchange(5.0, 0.0, 0.05)
            time.sleep(0.05)
        rig.stop()
        sys.exit(0)
        """)
    try:
        time.sleep(1.0)
        app = _py("from CommonLib import fixs; fixs.finish('trip complete')")
        assert app.wait(30) == 0
        _info(run_dir)
        run_cosim._await_finish("mainVirCarla", bridge, app)
        assert bridge.returncode == 0
        assert run_cosim._finish_reason() == "trip complete"
        assert _code_of(fake.raw[-1]) == link.STOP and len(fake.raw[0]) == 12
        run_cosim._fold_run_markers()
        info = _read_info()
        assert "rig_fault" not in info and isinstance(info["start_stamp"], int)
        events = (run_dir / link.EVENTS_FILE).read_text(encoding="utf-8")
        assert "START stamp %06d" % info["start_stamp"] in events
        assert "STOP answered" in events
    finally:
        if bridge.poll() is None:
            bridge.kill()
        fake.stop()
