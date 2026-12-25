"""ensure_engine_deps: an env built before a FIXS update gains the packages the update
declares, and only those - nothing installed is upgraded, downgraded or removed.

    python -m pytest tests/Python/unit/test_engine_deps.py
"""
from __future__ import annotations

import os
import sys

HERE = os.path.dirname(__file__)
REPO = os.path.normpath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, os.path.join(REPO, "scripts", "cosim"))
sys.path.insert(0, HERE)
import env_setup as env  # noqa: E402
import test_env_spec_covers_imports as spec  # noqa: E402


def _pyproject(tmp_path, deps):
    p = tmp_path / "pyproject.toml"
    body = "\n".join(f'    "{d}",  # why' for d in deps)
    p.write_text(f'[project]\nname = "x"\ndependencies = [\n{body}\n]\n\n[tool.uv]\ndev-dependencies = ["nope"]\n',
                 encoding="utf-8")
    return str(p)


def _fake_env(tmp_path):
    root = tmp_path / "envs" / "e"
    (root / "Scripts").mkdir(parents=True)
    py = root / "Scripts" / "python.exe"
    py.write_text("", encoding="utf-8")
    return str(py)


def test_declared_deps_reads_project_dependencies_only(tmp_path):
    assert env.declared_deps(_pyproject(tmp_path, ["numpy", "traci==1.22.0"])) == ["numpy", "traci==1.22.0"]
    assert "pyproj" in env.declared_deps()               # the shipped pyproject.toml


def test_dist_module_table_agrees_with_the_spec_test():
    for module, dist in spec.DIST.items():
        assert env.DIST_MODULE[dist] == module


def test_probe_counts_a_package_present_by_distribution_or_by_module(monkeypatch):
    monkeypatch.setitem(env.DIST_MODULE, "some-cv-dist", "json")   # provided under another name
    missing = env._missing_deps(sys.executable, ["pytest", "some-cv-dist", "no-such-dist-xyz>=1"])
    assert missing == ["no-such-dist-xyz>=1"]


def test_installs_only_the_missing_and_stamps(tmp_path, monkeypatch):
    py, pp = _fake_env(tmp_path), _pyproject(tmp_path, ["numpy", "pyproj"])
    installed = []
    monkeypatch.setattr(env, "_missing_deps", lambda p, s: ["pyproj"])
    monkeypatch.setattr(env, "_confirm_install", lambda p, what: True)
    monkeypatch.setattr(env, "_pip_install", lambda p, args: installed.extend(args) or True)
    assert env.ensure_engine_deps(py, pyproject=pp) is True
    assert installed == ["pyproj"]
    # stamped: the next launch neither probes nor installs
    monkeypatch.setattr(env, "_missing_deps", lambda p, s: (_ for _ in ()).throw(AssertionError("probed")))
    assert env.ensure_engine_deps(py, pyproject=pp) is True and installed == ["pyproj"]


def test_a_new_declaration_rechecks_once(tmp_path, monkeypatch):
    py = _fake_env(tmp_path)
    monkeypatch.setattr(env, "_missing_deps", lambda p, s: [])
    assert env.ensure_engine_deps(py, pyproject=_pyproject(tmp_path, ["numpy"]))
    probed = []
    monkeypatch.setattr(env, "_missing_deps", lambda p, s: probed.append(s) or [])
    assert env.ensure_engine_deps(py, pyproject=_pyproject(tmp_path, ["numpy", "pyproj"]))
    assert probed == [["numpy", "pyproj"]]


def test_declined_or_failed_install_leaves_no_stamp(tmp_path, monkeypatch, capsys):
    py, pp = _fake_env(tmp_path), _pyproject(tmp_path, ["pyproj"])
    monkeypatch.setattr(env, "_missing_deps", lambda p, s: ["pyproj"])
    monkeypatch.setattr(env, "_confirm_install", lambda p, what: False)
    assert env.ensure_engine_deps(py, pyproject=pp) is False
    assert "Install them yourself" in capsys.readouterr().out
    monkeypatch.setattr(env, "_confirm_install", lambda p, what: True)
    monkeypatch.setattr(env, "_pip_install", lambda p, args: False)
    assert env.ensure_engine_deps(py, pyproject=pp) is False
    stamp = os.path.join(env._env_root(py), env.APP_DEPS_STAMP_DIR, env.ENGINE_DEPS_STAMP)
    assert not os.path.exists(stamp)


def test_shared_interpreter_without_a_console_is_not_written(tmp_path, monkeypatch, capsys):
    # the real _confirm_install: a shared env asks, and with no console it declines
    py, pp = _fake_env(tmp_path), _pyproject(tmp_path, ["pyproj"])
    monkeypatch.setattr(env, "_missing_deps", lambda p, s: ["pyproj"])
    monkeypatch.setattr(env, "_interpreter_kind", lambda p: ("SYSTEM python", True))
    monkeypatch.setattr("builtins.input", lambda *a: (_ for _ in ()).throw(EOFError()))
    monkeypatch.setattr(env, "_pip_install", lambda p, args: (_ for _ in ()).throw(AssertionError("installed")))
    assert env.ensure_engine_deps(py, pyproject=pp) is False
    assert "not installing" in capsys.readouterr().out
