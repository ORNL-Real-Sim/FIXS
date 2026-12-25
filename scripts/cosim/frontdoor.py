"""What FIXS.bat / FIXS.sh say to the person who started them.

The front doors forward their command line untouched (#313), so the conversation a
double-click needs lives here, once, for both: the option lists behind --help and
--help advanced, the "type options" prompt, the prompt after a one-shot action,
and the few options whose value starts with '-'.

A front door tells run_cosim three things through the environment:
  FIXS_FRONTDOOR    its own path (so --update-fixs can be handed back to it)
  FIXS_ASK_OPTIONS  started with nowhere to type options (a double-click)
  FIXS_FROM_PROMPT  set here once a person has answered, for the runs that follow
"""
import argparse
import os
import shlex
import subprocess
import sys

# (flag, usage, description lines). A line is shown only while the parser has its
# flag, so an option the engine does not have yet is never advertised.
OPTIONS = [
    [("--gui", "--gui", ["the FIXS window: pick, run, stop, watch the log"]),
     ("--setup", "--setup [carla|matlab]", ["configure a simulator here (default: carla)"]),
     ("--update-python", "--update-python", ["rebind the python env, keeping the CARLA setup"]),
     ("--import-map", "--import-map [MAP]", ["install a map (no MAP: list the published ones)"]),
     ("--update-fixs", "--update-fixs [VERSION]", ["fetch or refresh the FIXS build",
                                                   "(no VERSION: pick from a menu)"]),
     ("--version", "--version", ["what is installed here"]),
     ("--doctor", "--doctor", ["check this machine can run a co-sim"])],
    [("--peer", "--peer HOST[:PORT]", ["CARLA runs there; this machine runs the traffic half"]),
     ("--serve", "--serve", ["CARLA runs here; wait for the traffic machine to call"]),
     ("--sumo-only", "--sumo-only", ["traffic only, no CARLA, nothing rendered"])],
    [("--batch", "--batch [SHEET]", ["run every row of a run sheet in batches/ (no SHEET: pick one)"])],
    [("--map", "--map NAME", ["the CARLA map, instead of the menu asking"]),
     ("--sumocfg", "--sumocfg PATH", ["the SUMO scenario, instead of the menu asking"]),
     ("--app-args", '--app-args "ARGS"', ["extra arguments for the app's own controller",
                                          "(added to what apps.json declares; last wins)"]),
     ("--carla-args", '--carla-args "ARGS"', ['options for the CARLA server, e.g. "-quality-level=Low"']),
     ("--sumo-args", '--sumo-args "ARGS"', ['options for SUMO, e.g. "--time-to-teleport -1"',
                                            "(both laid over apps.json carla_args / sumo_args)"]),
     ("--record", "--record", ["record with OBS (apps that have a recorder);",
                               "with --batch, one video of the whole batch"])],
]

ADVANCED = [
    [("--fresh", "--fresh", ["ignore the saved setup; ask every question again"]),
     ("--carla-res", "--carla-res WxH", ["CARLA window size (default 1280x720), kept for later runs"]),
     ("--carla-headless", "--carla-headless", ["CARLA with no window (still renders on the GPU)"]),
     ("--sumo-headless", "--sumo-headless", ["SUMO without its GUI"]),
     ("--log", "--log", ["also save this run's output to",
                         "RealSim_tmp/run_cosim_<host>_<time>.log"]),
     ("--cleanup", "--cleanup", ["stop anything a previous co-sim left running"]),
     ("--purge-map", "--purge-map [NAME]", ["delete imported maps from this machine",
                                            "(no NAME: list them and ask)"])],
]

# Parsed values whose run answers one question and stops. Their qualifiers go too
# when the co-sim follows, since they mean nothing to it.
ONESHOT_DESTS = ("update_python", "cleanup", "list", "stop", "setup", "add_app",
                 "import_map", "doctor", "version", "purge_map")
QUALIFIER_DESTS = ("cleanup_all", "purge_cache", "json")

HELP_WORDS = {"--help": "basic", "-h": "basic", "/?": "basic",
              "advanced": "advanced", "--help advanced": "advanced",
              "-h advanced": "advanced"}


def _env(env):
    return os.environ if env is None else env


def prog(env=None):
    """The name a person typed: the front door's, else run_cosim.py's."""
    door = _env(env).get("FIXS_FRONTDOOR")
    if not door:
        return "run_cosim.py"
    name = os.path.basename(door)
    return name if name.lower().endswith(".bat") else "./" + name


def _known(parser, env):
    flags = set(parser._option_string_actions)
    if _env(env).get("FIXS_FRONTDOOR"):
        flags.add("--update-fixs")              # the front door answers it, not the parser
    return flags


def _render(groups, parser, env):
    known = _known(parser, env)
    blocks = []
    for group in groups:
        lines = []
        for flag, usage, desc in group:
            if flag not in known:
                continue
            lines.append(f"  {usage:<30}{desc[0]}")
            lines.extend(f"  {'':<30}{more}" for more in desc[1:])
        if lines:
            blocks.append("\n".join(lines))
    return "\n\n".join(blocks)


def options_text(parser, env=None):
    return _render(OPTIONS, parser, env)


def advanced_text(parser, env=None):
    return "FIXS - advanced options\n\n" + _render(ADVANCED, parser, env)


def usage_text(parser, env=None):
    p = prog(env)
    return (f"FIXS - co-simulation\n\nUSAGE\n"
            f"  {p:<30}run it. Asks what to run, remembers, replays.\n"
            f"  {'':<30}Everything is changed from that menu.\n\n"
            f"{options_text(parser, env)}\n\n"
            f"More options:  {p} --help advanced\n"
            f"Every option, for scripts and developers:  {p} --help all\n")


class HelpAction(argparse.Action):
    """--help: the common options; --help advanced; --help all is argparse's own."""

    def __init__(self, option_strings, dest=argparse.SUPPRESS, default=argparse.SUPPRESS,
                 help=None):
        super().__init__(option_strings, dest=dest, default=default, nargs="?",
                         choices=["advanced", "all"], metavar="advanced|all", help=help)

    def __call__(self, parser, namespace, values, option_string=None):
        if values == "all":
            parser.print_help()
        elif values == "advanced":
            print(advanced_text(parser))
        else:
            print(usage_text(parser))
        parser.exit()


def join_values(parser, argv):
    """`--app-args X` as `--app-args=X`, for every option whose metavar is ARGS:
    argparse takes a value starting with '-' (e.g. "-quality-level=Low") for a flag."""
    takes = {s for a in parser._actions if a.metavar == "ARGS" for s in a.option_strings}
    out, i = [], 0
    while i < len(argv):
        tok = argv[i]
        if tok in takes and i + 1 < len(argv):
            out.append(f"{tok}={argv[i + 1]}")
            i += 2
            continue
        out.append(tok)
        i += 1
    return out


def split(line, windows=None):
    """A typed option line as argv. Quotes group; on Windows a backslash is a path."""
    lex = shlex.shlex(line, posix=True)
    lex.whitespace_split = True
    lex.commenters = ""
    if (os.name == "nt") if windows is None else windows:
        lex.escape = ""
    return list(lex)


def is_oneshot(args):
    return any(getattr(args, d, None) not in (None, False) for d in ONESHOT_DESTS)


def run_args(parser, argv):
    """argv minus the one-shot actions and their values: what the co-sim gets next."""
    drop = ONESHOT_DESTS + QUALIFIER_DESTS
    acts = parser._option_string_actions
    argv = join_values(parser, argv)
    out, i = [], 0
    while i < len(argv):
        tok = argv[i]
        i += 1
        name, eq, _ = tok.partition("=")
        act = acts.get(name) if tok.startswith("-") else None
        if act is None or act.dest not in drop:
            out.append(tok)
            continue
        if eq or i >= len(argv):
            continue
        if act.nargs is None or (act.nargs == "?" and not argv[i].startswith("-")):
            i += 1
    return out


def route_record(args, env=None):
    """--record without --batch is the app's to do: it joins the app's own arguments."""
    if getattr(args, "record", False) and getattr(args, "batch", None) is None:
        e = _env(env)
        e["COSIM_APP_ARGS"] = ((e.get("COSIM_APP_ARGS") or "") + " --record").strip()
        args.record = False


def _ask(prompt, read):
    try:
        return read(prompt)
    except EOFError:
        return None


def _help_word(answer, parser, env, out):
    """Prints the list a help word asks for; True if it was one."""
    kind = HELP_WORDS.get(" ".join(answer.split()).lower() if answer else "")
    if kind is None:
        return False
    out("")
    out(advanced_text(parser, env) if kind == "advanced" else options_text(parser, env))
    return True


def _words(answer, parser, out):
    """The answer as argv, or None (after saying why) when it cannot be split."""
    if answer.strip().lower() == "gui" and "--gui" in parser._option_string_actions:
        return ["--gui"]
    try:
        return split(answer)
    except ValueError as exc:                     # an unclosed quote
        out(f"[FIXS] {exc}; type it again.")
        return None


def update_fixs(tokens, env=None, call=subprocess.call):
    """Hands --update-fixs [VERSION] to the front door. (rc, tokens left over)."""
    e = _env(env)
    i = tokens.index("--update-fixs")
    rest = tokens[:i] + tokens[i + 1:]
    want = []
    if i < len(rest) and not rest[i].startswith("-"):
        want = [rest.pop(i)]
    door = e.get("FIXS_FRONTDOOR")
    if not door or not os.path.isfile(door):
        print("[FIXS] --update-fixs belongs to FIXS.bat / FIXS.sh; run it from there.")
        return 1, rest
    cmd = ([door] if door.lower().endswith(".bat") else ["bash", door]) + ["--update-fixs"] + want
    # Without these the front door would take its child for a double-click.
    child = {k: v for k, v in e.items() if k not in ("FIXS_ASK_OPTIONS", "FIXS_FROM_PROMPT")}
    return call(cmd, env=child), rest


def relaunch(parser_factory, script, argv, env=None, call=subprocess.call,
             read=input, out=print):
    """run_cosim again, as a new process: an action may have changed the env or FIXS."""
    if "--update-fixs" in argv:
        rc, argv = update_fixs(argv, env, call)
        return after_oneshot(parser_factory, script, argv, rc, env=env, call=call,
                             read=read, out=out, oneshot=True)
    child = dict(_env(env), FIXS_FROM_PROMPT="1")
    return call([sys.executable, os.path.abspath(script)] + argv, env=child)


def after_oneshot(parser_factory, script, argv, rc, env=None, call=subprocess.call,
                  read=input, out=print, oneshot=None):
    """After a successful one-shot that a person asked for at a prompt, ask what next:
    Enter runs the co-sim, Q quits, anything else is more options on top of the run
    options already given. Everything else returns rc unchanged."""
    e = _env(env)
    if rc not in (0, None) or not e.get("FIXS_FROM_PROMPT"):
        return rc
    parser = parser_factory()
    if oneshot is None:
        try:
            args, _ = argparse.ArgumentParser.parse_known_args(parser, join_values(parser, argv))
        except SystemExit:
            return rc
        oneshot = is_oneshot(args)
    if not oneshot:
        return rc
    keep = run_args(parser, argv)
    while True:
        out("")
        out("Done. Press Enter to run the co-sim, type more options, or Q to quit.")
        out("Type  advanced  for more options.")
        answer = _ask("  options: ", read)
        if answer is None or answer.strip().lower() == "q":
            return 0
        if _help_word(answer, parser, e, out):
            continue
        words = _words(answer, parser, out)
        if words is not None:
            return relaunch(parser_factory, script, keep + words, env=e,
                            call=call, read=read, out=out)


def ask_options(parser_factory, script, argv=None, env=None, call=subprocess.call,
                read=input, out=print):
    """The double-click prompt. Returns the argv to run with; exits if the answer was
    handed to the front door (--update-fixs)."""
    e = _env(env)
    argv = sys.argv if argv is None else argv
    if len(argv) > 1 or not e.get("FIXS_ASK_OPTIONS") or e.get("FIXS_FROM_PROMPT"):
        return argv
    parser = parser_factory()
    out("")
    out("FIXS - co-simulation")
    out("")
    out(options_text(parser, e))
    while True:
        out("")
        out("Press Enter to run it, or type any of the options above.")
        out("Type  advanced  for more options.")
        answer = _ask("  options: ", read) or ""
        if _help_word(answer, parser, e, out):
            continue
        words = _words(answer, parser, out)
        if words is not None:
            break
    # The re-execs that follow carry this, so nobody is asked twice.
    e["FIXS_FROM_PROMPT"] = "1"
    if "--update-fixs" in words:
        sys.exit(relaunch(parser_factory, script, words, env=e, call=call, read=read, out=out))
    return argv[:1] + words
