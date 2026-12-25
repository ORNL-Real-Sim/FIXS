"""What FIXS.bat / FIXS.sh say to a person, owned by scripts/cosim/frontdoor.py.

The prompts are driven with scripted answers and a fake process launcher, so
nothing here starts a co-sim, a front door or a simulator.
"""
import argparse
import os
import subprocess
import sys

import pytest

COSIM = os.path.normpath(os.path.join(os.path.dirname(__file__), "..", "..", "..",
                                      "scripts", "cosim"))
FRONTDOOR = os.path.normpath(os.path.join(COSIM, "..", "frontdoor"))
sys.path.insert(0, COSIM)
import frontdoor  # noqa: E402
import run_cosim  # noqa: E402

SCRIPT = os.path.join(COSIM, "run_cosim.py")


def parser():
    return run_cosim.build_parser()


def answers(*lines):
    """input() replacement: each line in turn, then EOF."""
    it = iter(lines)

    def read(_prompt):
        try:
            return next(it)
        except StopIteration:
            raise EOFError
    return read


class Calls(list):
    """Records each launch instead of starting it."""

    def __init__(self, rc=0):
        super().__init__()
        self.rc = rc

    def __call__(self, cmd, env=None, **_kw):
        self.append((cmd, env))
        return self.rc


def run(*argv, env=None):
    e = dict(os.environ, **(env or {}))
    for k in ("FIXS_ASK_OPTIONS", "FIXS_FROM_PROMPT", "FIXS_FRONTDOOR"):
        if not env or k not in env:
            e.pop(k, None)
    return subprocess.run([sys.executable, SCRIPT, *argv], capture_output=True,
                          text=True, timeout=120, env=e, stdin=subprocess.DEVNULL)


# --------------------------------------------------------------------------- #
# help
# --------------------------------------------------------------------------- #
def test_help_is_the_short_list():
    r = run("--help")
    assert r.returncode == 0, r.stderr
    assert "--sumo-only" in r.stdout and "--help advanced" in r.stdout
    assert "--tl-table" not in r.stdout            # an engine-only option


def test_help_advanced_and_all():
    adv = run("--help", "advanced")
    assert adv.returncode == 0 and "--purge-map [NAME]" in adv.stdout
    assert "--sumo-only" not in adv.stdout
    full = run("--help", "all")
    assert full.returncode == 0 and "--tl-table" in full.stdout


def test_help_names_the_front_door_that_started_it():
    r = run("--help", env={"FIXS_FRONTDOOR": os.path.join(FRONTDOOR, "FIXS.bat")})
    assert "FIXS.bat --help advanced" in r.stdout
    assert "--update-fixs [VERSION]" in r.stdout
    r = run("--help", env={"FIXS_FRONTDOOR": os.path.join(FRONTDOOR, "FIXS.sh")})
    assert "./FIXS.sh --help advanced" in r.stdout


def test_update_fixs_is_listed_only_behind_a_front_door():
    assert "--update-fixs" not in frontdoor.options_text(parser(), env={})
    assert "--update-fixs" in frontdoor.options_text(parser(), env={"FIXS_FRONTDOOR": "x"})


def test_a_line_shows_only_while_the_engine_has_its_flag():
    p = argparse.ArgumentParser()
    p.add_argument("--sumo-only", action="store_true")
    text = frontdoor.options_text(p, env={})
    assert "--sumo-only" in text and "--record" not in text and "--peer" not in text


def test_every_advertised_flag_is_an_engine_flag():
    known = set(parser()._option_string_actions) | {"--update-fixs"}
    for group in frontdoor.OPTIONS + frontdoor.ADVANCED:
        for flag, _usage, _desc in group:
            assert flag in known or flag in ("--gui", "--batch", "--record"), flag


# --------------------------------------------------------------------------- #
# values that start with '-'
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize("flag,value", [("--app-args", "--record"),
                                        ("--carla-args", "-quality-level=Low"),
                                        ("--sumo-args", "--time-to-teleport -1")])
def test_a_dash_value_reaches_its_option(flag, value):
    args = parser().parse_args([flag, value, "--sumo-only"])
    assert getattr(args, flag[2:].replace("-", "_")) == value and args.sumo_only


def test_join_leaves_other_options_alone():
    argv = ["--map", "x", "--app-args=--a", "--sumo-only"]
    assert frontdoor.join_values(parser(), argv) == argv


# --------------------------------------------------------------------------- #
# --record
# --------------------------------------------------------------------------- #
def test_record_without_batch_goes_to_the_app():
    env = {"COSIM_APP_ARGS": "--egoDepart 29400"}
    args = argparse.Namespace(record=True, batch=None)
    frontdoor.route_record(args, env)
    assert env["COSIM_APP_ARGS"] == "--egoDepart 29400 --record" and not args.record


def test_record_with_batch_stays_the_engines():
    env = {}
    args = argparse.Namespace(record=True, batch="")
    frontdoor.route_record(args, env)
    assert args.record and "COSIM_APP_ARGS" not in env


def test_record_is_a_no_op_on_an_engine_without_it():
    env = {}
    frontdoor.route_record(argparse.Namespace(), env)
    assert env == {}


# --------------------------------------------------------------------------- #
# one-shots and what the co-sim keeps
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize("argv,keep", [
    (["--sumo-only", "--version"], ["--sumo-only"]),
    (["--doctor", "--peer", "h"], ["--peer", "h"]),
    (["--purge-map", "a,b", "--purge-cache", "--map", "m"], ["--map", "m"]),
    (["--purge-map", "--map", "m"], ["--map", "m"]),
    (["--setup", "carla", "--fresh"], ["--fresh"]),
    (["--import-map", "mlk", "--sumo-only"], ["--sumo-only"]),
    (["--cleanup", "--all"], []),
    (["--stop", "run1", "--app-args", "--x"], ["--app-args=--x"]),
])
def test_run_args_drop_the_one_shot_and_its_values(argv, keep):
    assert frontdoor.run_args(parser(), argv) == keep


def test_split_keeps_quotes_and_windows_paths():
    line = r'--sumocfg C:\maps\a b\x.sumocfg --app-args "--egoDepart 29400"'
    assert frontdoor.split(line, windows=True) == [
        "--sumocfg", "C:\\maps\\a", "b\\x.sumocfg", "--app-args", "--egoDepart 29400"]
    assert frontdoor.split("'a b' c", windows=False) == ["a b", "c"]


# --------------------------------------------------------------------------- #
# the double-click prompt
# --------------------------------------------------------------------------- #
def test_prompt_only_when_asked_with_nothing_given():
    out = []
    for argv, env in ((["x", "--map", "m"], {"FIXS_ASK_OPTIONS": "1"}),
                      (["x"], {}),
                      (["x"], {"FIXS_ASK_OPTIONS": "1", "FIXS_FROM_PROMPT": "1"})):
        assert frontdoor.ask_options(parser, SCRIPT, argv, env=env,
                                     read=answers("--sumo-only"), out=out.append) == argv
    assert out == []


def test_prompt_answer_becomes_the_command_line():
    env = {"FIXS_ASK_OPTIONS": "1"}
    out = []
    argv = frontdoor.ask_options(parser, SCRIPT, ["x"], env=env,
                                 read=answers("advanced", "--help", '--sumo-only --app-args "--a 1"'),
                                 out=out.append)
    assert argv == ["x", "--sumo-only", "--app-args", "--a 1"]
    assert env["FIXS_FROM_PROMPT"] == "1"
    text = "\n".join(out)
    assert "--purge-map [NAME]" in text and text.count("--sumo-only") == 2


def test_an_unclosed_quote_is_asked_again():
    out = []
    argv = frontdoor.ask_options(parser, SCRIPT, ["x"], env={"FIXS_ASK_OPTIONS": "1"},
                                 read=answers('--app-args "--a', "--sumo-only"), out=out.append)
    assert argv == ["x", "--sumo-only"] and any("type it again" in o for o in out)


@pytest.mark.parametrize("answer", ["", None])
def test_enter_or_eof_at_the_prompt_is_a_plain_run(answer):
    env = {"FIXS_ASK_OPTIONS": "1"}
    read = answers() if answer is None else answers(answer)
    assert frontdoor.ask_options(parser, SCRIPT, ["x"], env=env, read=read,
                                 out=lambda *_: None) == ["x"]
    assert env["FIXS_FROM_PROMPT"] == "1"


def test_update_fixs_at_the_prompt_goes_to_the_front_door(tmp_path):
    door = tmp_path / "FIXS.bat"
    door.write_text("")
    env = {"FIXS_ASK_OPTIONS": "1", "FIXS_FRONTDOOR": str(door)}
    calls = Calls()
    with pytest.raises(SystemExit) as ex:
        frontdoor.ask_options(parser, SCRIPT, ["x"], env=env, call=calls,
                              read=answers("--sumo-only --update-fixs v0.10.0", "q"),
                              out=lambda *_: None)
    assert ex.value.code == 0
    cmd, child = calls[0]
    assert cmd == [str(door), "--update-fixs", "v0.10.0"]
    assert "FIXS_ASK_OPTIONS" not in child and "FIXS_FROM_PROMPT" not in child


# --------------------------------------------------------------------------- #
# after a one-shot
# --------------------------------------------------------------------------- #
def _after(argv, *lines, rc=0, env=None, calls=None):
    env = {"FIXS_FROM_PROMPT": "1"} if env is None else env
    calls = Calls() if calls is None else calls
    out = []
    got = frontdoor.after_oneshot(parser, SCRIPT, argv, rc, env=env, call=calls,
                                  read=answers(*lines), out=out.append)
    return got, calls, "\n".join(out)


def test_not_from_a_prompt_returns_at_once():
    got, calls, out = _after(["--version"], "", env={})
    assert (got, calls, out) == (0, [], "")


def test_a_failure_or_a_run_is_not_asked_about():
    assert _after(["--version"], "", rc=3)[:2] == (3, [])
    assert _after(["--sumo-only"], "")[:2] == (0, [])


def test_enter_runs_the_cosim_with_the_run_options():
    got, calls, out = _after(["--sumo-only", "--version"], "")
    assert "Press Enter to run the co-sim" in out
    cmd, child = calls[0]
    assert cmd[1:] == [SCRIPT, "--sumo-only"] and child["FIXS_FROM_PROMPT"] == "1"


@pytest.mark.parametrize("answer", ["q", "Q", None])
def test_q_or_eof_quits(answer):
    lines = () if answer is None else (answer,)
    got, calls, _ = _after(["--doctor"], *lines)
    assert (got, calls) == (0, [])


def test_more_options_go_on_top_of_the_run_options():
    got, calls, out = _after(["--peer", "h", "--cleanup"], "advanced", "--purge-map m1")
    assert "--carla-res WxH" in out
    assert calls[0][0][1:] == [SCRIPT, "--peer", "h", "--purge-map", "m1"]


def test_frontdoor_markers_are_set_by_both_front_doors():
    bat = open(os.path.join(FRONTDOOR, "FIXS.bat"), encoding="utf-8").read()
    sh = open(os.path.join(FRONTDOOR, "FIXS.sh"), encoding="utf-8").read()
    for marker in ("FIXS_FRONTDOOR", "FIXS_ASK_OPTIONS"):
        assert marker in bat and marker in sh
    assert not [ln for ln in bat.splitlines() if ln.strip().lower() == "pause"]
