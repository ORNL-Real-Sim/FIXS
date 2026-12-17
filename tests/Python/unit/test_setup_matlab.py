"""--setup matlab: the FIXS Simulink block goes first on MATLABPATH, other FIXS copies go."""
import os
import subprocess
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "..", "scripts", "cosim"))
import env_setup as env  # noqa: E402

RUN_COSIM = os.path.join(os.path.dirname(__file__), "..", "..", "..", "scripts", "cosim", "run_cosim.py")


def fixs_lib(root, name):
    d = root / name / "CommonLib" / "matlab"
    d.mkdir(parents=True)
    (d / "FIXS.slx").write_bytes(b"")
    return str(d)


def test_empty_path_gets_just_this_fixs(tmp_path):
    mine = fixs_lib(tmp_path, "mine")
    assert env.matlab_path_with(mine, "") == mine


def test_other_entries_are_kept_in_order_and_another_fixs_is_dropped(tmp_path):
    mine = fixs_lib(tmp_path, "mine")
    other = fixs_lib(tmp_path, "other")
    tools = str(tmp_path / "tools")
    current = os.pathsep.join([tools, other, r"G:\Toolbox"])
    assert env.matlab_path_with(mine, current) == os.pathsep.join([mine, tools, r"G:\Toolbox"])


def test_running_it_twice_changes_nothing(tmp_path):
    mine = fixs_lib(tmp_path, "mine")
    once = env.matlab_path_with(mine, str(tmp_path / "tools"))
    assert env.matlab_path_with(mine, once) == once


def test_a_deleted_checkout_is_dropped(tmp_path):
    mine = fixs_lib(tmp_path, "mine")
    gone = str(tmp_path / "gone" / "CommonLib" / "matlab")
    assert env.matlab_path_with(mine, gone) == mine


def test_matlab_is_a_setup_target():
    r = subprocess.run([sys.executable, RUN_COSIM, "--help"], capture_output=True, text=True, timeout=120)
    assert r.returncode == 0, r.stderr
    assert "matlab" in r.stdout


def test_setup_writes_the_merged_path_to_the_user_environment(monkeypatch, tmp_path):
    """The Windows branch, against a stand-in registry: nothing on this PC changes."""
    import types
    written = {}

    class Key:
        def __enter__(self):
            return self

        def __exit__(self, *a):
            return False

    fake = types.SimpleNamespace(
        HKEY_CURRENT_USER=0, KEY_READ=1, KEY_WRITE=2, REG_EXPAND_SZ=2,
        OpenKey=lambda *a: Key(),
        QueryValueEx=lambda key, name: (str(tmp_path / "tools"), 2),
        SetValueEx=lambda key, name, res, kind, value: written.update({name: value}))
    monkeypatch.setitem(sys.modules, "winreg", fake)
    monkeypatch.setitem(sys.modules, "ctypes", types.SimpleNamespace(windll=types.SimpleNamespace(
        user32=types.SimpleNamespace(SendMessageTimeoutW=lambda *a: 1))))
    monkeypatch.setattr(env.platform, "system", lambda: "Windows")
    root = tmp_path / "fixs"
    folder = fixs_lib(tmp_path, "fixs")
    monkeypatch.setattr(env.fixs_paths, "fixs_root", lambda start=None: str(root))
    assert env.setup_matlab() == 0
    assert written["MATLABPATH"] == os.pathsep.join([folder, str(tmp_path / "tools")])
