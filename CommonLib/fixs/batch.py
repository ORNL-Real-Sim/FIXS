"""fixs.batch -- co-sim runs one after another, unattended (#473, #494).

    from fixs import batch

    base = batch.Run(app='mlk_eco_driving', map='mlk_uturn',
                     config='MLK_Sumo_Scenario/config_Sumo_Carla_ecoDriving_L2_dynosim_udp.yaml')
    runs = [base.replace(app_args='--egoDepart 29400 --runTag e29400'),
            base.replace(app_args='--egoDepart 28800 --runTag e28800')]
    results = batch.run(runs)

A Run's keywords are run_cosim's own options, dashes as underscores: True is a bare
flag, False or None leaves it out, anything else is its value. They are checked
against run_cosim's parser when the Run is made, so a typo fails before the first
run. Only ``name`` and ``timeout_s`` are the batch's own.

``batch.grid(base, app_args=[...], config=[...])`` makes a Run for every combination.

From a shell, with the same keywords in yaml::

    python FIXS/CommonLib/fixs/batch.py runs.yaml

    base: {app: mlk_eco_driving, map: mlk_uturn, config: MLK_Sumo_Scenario/....yaml}
    runs:
      - {name: e29400, app_args: --egoDepart 29400}
      - {name: e28800, app_args: --egoDepart 28800}

Run sheets (``run_cosim --batch [sheet]``)
------------------------------------------
A .xlsx or .csv with one heading row. FIXS reads ``enabled``, ``name``, ``app``,
``map``, ``config``, ``repeat`` and ``notes`` itself. Any other column is mapped to
an app flag by the app's apps.json entry, ``"batch": {"columns": {"egoDepart":
"--egoDepart"}}``, and handed to the app in ``--app-args``; a column with no mapping
is a label, carried into results.xlsx. A heading written as a flag (``--egoDepart``)
must be one the app maps.

A cell ``29114, 29158`` is one run per value, and several such cells in a row give
every combination. ``enabled = n`` skips a row and ``repeat = N`` runs it N times.
A blank ``name`` is made from the columns that vary. A mapped cell of y/yes/true
passes the bare flag; n/no/false leaves it out.

Each batch writes ``RealSim_tmp/batches/<YYYYMMDD_HHMMSS>_<sheet>/``: runs.xlsx (the
input), results.xlsx, batch.log, batch_status.json, and one folder per run holding
console.log, run_record.json, fixs/ (the FIXS run dir), app/ and dyno/.

``run_cosim --batch --record`` films the whole batch as one video, with the recorder
the app declares in apps.json, ``"batch": {"recorder": {"script":
"recording/rec.py", "run_args": "--recordViews"}}``. Its ``run_args`` go into every
run's app args. Once batch_status.json exists, FIXS starts ``<script> --batch-dir
<batch> --pid <this process> --console-title <its console's title>`` beside the batch
and waits for it to write ``recorder_started`` (or ``recorder_done``) in the batch
folder before the first run. After the last run, or a failure or Ctrl+C, it writes
``batch_done`` there and waits for ``recorder_done``.
"""
import argparse
import contextlib
import csv
import datetime
import itertools
import json
import os
import platform
import re
import shutil
import subprocess
import sys
import threading
import time

FIXS_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
RUN_COSIM = os.path.join(FIXS_ROOT, 'Carla', 'run_cosim.py')
#: Each run gets only what its Run says; these would otherwise leak in from the caller.
_RUN_ENV = ('COSIM_APP_ARGS', 'COSIM_CARLA_ARGS', 'COSIM_SUMO_ARGS')

__all__ = ['Run', 'grid', 'run', 'BatchError', 'SheetError', 'read_sheet', 'expand',
           'plan', 'run_sheet', 'sheet_main']


class BatchError(ValueError):
    """A Run that run_cosim would refuse."""


_PARSER = None


def use_parser(p):
    """Check Runs against `p` (run_cosim's build_parser()) instead of importing run_cosim."""
    global _PARSER

    def error(message):
        raise BatchError(message)
    p.error = error
    _PARSER = p


def _carla_module(name):
    carla = os.path.dirname(RUN_COSIM)
    if carla not in sys.path:
        sys.path.insert(0, carla)
    return __import__(name)


def _parser():
    """run_cosim's own parser, raising BatchError instead of exiting."""
    if _PARSER is None:
        use_parser(_carla_module('run_cosim').build_parser())
    return _PARSER


def _flag(key):
    return '--' + key.replace('_', '-')


def _check_argv(argv):
    """Raise BatchError if run_cosim would refuse `argv`."""
    # argparse.ArgumentParser.parse_args, not run_cosim's: that one asks at a terminal.
    argparse.ArgumentParser.parse_args(_parser(), argv)


class Run(object):
    """One run_cosim call. Keywords are its options; see the module doc."""

    def __init__(self, name=None, timeout_s=None, **options):
        self.name = name
        self.timeout_s = timeout_s
        self.options = dict(options)
        self._argv = self._build()

    def _build(self):
        p = _parser()
        known = {s for a in p._actions for s in a.option_strings}
        argv = []
        for key, value in self.options.items():
            flag = _flag(key)
            if flag not in known:
                raise BatchError('run_cosim has no %s (from %s=)' % (flag, key))
            if value is None or value is False:
                continue
            if value is True:
                argv.append(flag)
            elif isinstance(value, (list, tuple)):
                argv += [flag] + [str(v) for v in value]
            else:
                argv.append('%s=%s' % (flag, value))     # a value may itself start with '-'
        _check_argv(argv)
        return argv

    def argv(self):
        """The run_cosim options this Run stands for."""
        return list(self._argv)

    def replace(self, **changes):
        """A copy with these keywords changed (a value of None removes an option)."""
        kw = dict(self.options, name=self.name, timeout_s=self.timeout_s)
        kw.update(changes)
        return Run(**kw)

    def __repr__(self):
        own = [('name', self.name)] if self.name else []
        return 'Run(%s)' % ', '.join('%s=%r' % kv for kv in own + list(self.options.items()))


def grid(base, **values):
    """A Run for every combination of the listed values, each a base.replace()."""
    keys = list(values)
    return [base.replace(**dict(zip(keys, combo)))
            for combo in itertools.product(*(values[k] for k in keys))]


def _app_root():
    """The application repo a bundle sits in (<repo>/FIXS), else the current folder."""
    parent = os.path.dirname(FIXS_ROOT)
    if os.path.isfile(os.path.join(parent, 'apps', 'apps.json')):
        return parent
    return os.getcwd()


def _kill_tree(pid):
    if platform.system() == 'Windows':
        subprocess.call(['taskkill', '/F', '/T', '/PID', str(pid)],
                        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    else:
        try:
            os.killpg(os.getpgid(pid), 9)
        except OSError:
            pass


def _pump(stream, sinks):
    for line in iter(stream.readline, ''):
        for s in sinks:
            s.write(line)
            s.flush()


def _readJson(path):
    try:
        with open(path, encoding='utf-8') as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def _writeJson(path, data):
    """Write `data` to `path` atomically, so a reader never sees half a file."""
    tmp = '%s.%d.tmp' % (path, os.getpid())
    with open(tmp, 'w', encoding='utf-8') as f:
        json.dump(data, f, indent=2)
    for _ in range(20):
        try:
            os.replace(tmp, path)
            return
        except PermissionError:
            time.sleep(0.05)                    # a reader has it open (Windows)
    os.replace(tmp, path)


def _launch(cmd, cwd, env, logPath, info, limit, python, stopEnv, log, label,
            on_stage=None):
    """Run one run_cosim to its end: (status or None, exit code, started, ended)."""
    started = time.time()
    kw = {}
    if platform.system() != 'Windows':
        kw['start_new_session'] = True
    with open(logPath, 'w', encoding='utf-8', errors='replace') as logFile:
        # A closed pipe for stdin: not a terminal, so nothing can stop at a prompt.
        proc = subprocess.Popen(cmd, cwd=cwd, env=env, stdin=subprocess.PIPE,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                text=True, encoding='utf-8', errors='replace', **kw)
        proc.stdin.close()
        if on_stage:
            on_stage('running')
        pump = threading.Thread(target=_pump, args=(proc.stdout, (sys.stdout, logFile)),
                                daemon=True)
        pump.start()
        status = None
        try:
            rc = proc.wait(timeout=limit)
        except subprocess.TimeoutExpired:
            status = 'timeout'
            if on_stage:
                on_stage('stopping')
            log('[batch] %s ran past %s s; stopping it' % (label, limit))
            record = _readJson(info) or {}
            if record.get('run'):
                subprocess.call([python, RUN_COSIM, '--stop', record['run']], cwd=cwd,
                                env=stopEnv, stdin=subprocess.DEVNULL,
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            _kill_tree(proc.pid)
            rc = proc.wait()
        except KeyboardInterrupt:
            _kill_tree(proc.pid)
            proc.wait()
            raise
        pump.join(timeout=10)
    return status, rc, started, time.time()


def _baseEnv(env):
    base = dict(os.environ, **(env or {}))
    for k in _RUN_ENV:
        base.pop(k, None)
    base['PYTHONUNBUFFERED'] = '1'
    return base


def _iso(t):
    return datetime.datetime.fromtimestamp(t).isoformat(timespec='seconds')


def run(runs, *, timeout_s=None, out_dir=None, stop_on_fail=False, cwd=None, env=None,
        python=None, log=print):
    """Run each Run in turn; return one result dict per run started.

    Each run's console is echoed here and kept as run_NN.log in `out_dir`, beside
    manifest.json (rewritten after every run). `timeout_s` applies to a Run without
    its own; a run past it is stopped with run_cosim --stop and then killed. Each run
    sees FIXS_BATCH_RUN ('2/3') and FIXS_BATCH_NAME in its environment.
    """
    runs = list(runs)
    cwd = cwd or _app_root()
    out_dir = out_dir or os.path.join(cwd, 'RealSim_tmp', 'batch',
                                      datetime.datetime.now().strftime('%Y%m%d-%H%M%S'))
    os.makedirs(out_dir, exist_ok=True)
    base_env = _baseEnv(env)
    python = python or sys.executable
    manifest = os.path.join(out_dir, 'manifest.json')
    results = []
    log('[batch] %d runs, output in %s' % (len(runs), out_dir))
    for i, r in enumerate(runs, 1):
        tag = 'run_%02d' % i
        info = os.path.join(out_dir, tag + '.run.json')
        logPath = os.path.join(out_dir, tag + '.log')
        cmd = [python, RUN_COSIM] + r.argv() + ['--run-info', info]
        limit = r.timeout_s if r.timeout_s is not None else timeout_s
        log('[batch] %d/%d %s: %s' % (i, len(runs), r.name or tag,
                                     subprocess.list2cmdline(r.argv())))
        # Which batch run this is, for an app or recorder to label it.
        runEnv = dict(base_env, FIXS_BATCH_RUN='%d/%d' % (i, len(runs)),
                      FIXS_BATCH_NAME=r.name or tag)
        status, rc, started, ended = _launch(cmd, cwd, runEnv, logPath, info, limit,
                                             python, base_env, log, r.name or tag)
        result = {'index': i, 'name': r.name, 'options': r.options, 'argv': r.argv(),
                  'status': status or ('ok' if rc == 0 else 'failed'), 'returncode': rc,
                  'started': _iso(started), 'duration_s': round(ended - started, 1),
                  'log': logPath, 'run': _readJson(info)}
        results.append(result)
        with open(manifest, 'w', encoding='utf-8') as f:
            json.dump(results, f, indent=2)
        log('[batch] %d/%d %s: %s (exit %s, %.0f s)' % (i, len(runs), r.name or tag,
                                                      result['status'], rc, ended - started))
        if result['status'] != 'ok' and stop_on_fail:
            log('[batch] stopping: --stop-on-fail')
            break
    ok = sum(1 for x in results if x['status'] == 'ok')
    log('[batch] %d of %d ok; manifest %s' % (ok, len(runs), manifest))
    return results


def load(path):
    """The Runs a yaml file describes: `base` (optional) and a `runs` list overriding it."""
    import yaml
    with open(path, encoding='utf-8') as f:
        doc = yaml.safe_load(f) or {}
    base = dict(doc.get('base') or {})
    entries = doc.get('runs') or [{}]
    return [Run(**dict(base, **(e or {}))) for e in entries]


# --------------------------------------------------------------------------- #
# run sheets
# --------------------------------------------------------------------------- #
#: Columns FIXS reads itself; any other column maps to an app flag or is a label.
STANDARD = ('enabled', 'name', 'app', 'map', 'config', 'repeat', 'notes')
#: Standard columns whose commas are text, never a list of runs.
_WHOLE = ('enabled', 'name', 'repeat', 'notes')
ON_FAIL = ('next', 'retry', 'stop')
#: Wall-clock limit on one sheet run; a run past it is stopped and marked timeout.
RUN_WALL_TIMEOUT_S = 7200
STATUS_FILE = 'batch_status.json'
RESULTS_FILE = 'results.xlsx'
RECORD_FILE = 'run_record.json'
#: run_cosim options a sheet run sets itself; the rest of the command line goes to every run.
SHEET_OWNED = ('batch', 'on_fail', 'yes', 'record', 'app', 'no_app', 'map', 'config',
               'app_args', 'run_info', 'profile', 'fresh', 'log', 'log_file', 'no_quickedit',
               'no_update_check')
#: Files in the batch folder between FIXS and the batch recorder (see the module doc).
BATCH_DONE, RECORDER_STARTED, RECORDER_DONE = 'batch_done', 'recorder_started', 'recorder_done'
#: Seconds to wait for the recorder to start recording, and to finish after batch_done.
RECORDER_START_S, RECORDER_STOP_S = 90, 120
_YES = ('y', 'yes', 'true', '1', 'x')
_NO = ('n', 'no', 'false', '0')
_FLAG_ON = ('y', 'yes', 'true')
_FLAG_OFF = ('n', 'no', 'false')


class SheetError(BatchError):
    """A run sheet that cannot be read or expanded; one problem per line."""


def _cell(v):
    if v is None:
        return ''
    if isinstance(v, bool):
        return 'y' if v else 'n'
    if isinstance(v, float) and v.is_integer():
        return str(int(v))
    return str(v).strip()


def read_sheet(path):
    """(header, rows) of a .xlsx (its first worksheet) or .csv run sheet.

    Each row is {heading: text} plus '_row', its row number in the sheet."""
    ext = os.path.splitext(path)[1].lower()
    if ext in ('.xlsx', '.xlsm'):
        import openpyxl
        wb = openpyxl.load_workbook(path, read_only=True, data_only=True)
        try:
            raw = [[_cell(v) for v in r] for r in wb.worksheets[0].iter_rows(values_only=True)]
        finally:
            wb.close()
    elif ext == '.csv':
        with open(path, newline='', encoding='utf-8-sig') as f:
            raw = [[_cell(v) for v in r] for r in csv.reader(f)]
    else:
        raise SheetError('%s: a run sheet is a .xlsx or a .csv' % path)
    lines = [(n, r) for n, r in enumerate(raw, 1) if any(r)]
    if not lines:
        raise SheetError('%s has no heading row' % path)
    headRow, header = lines[0][0], list(lines[0][1])
    while header and not header[-1]:
        header.pop()
    problems = []
    if '' in header:
        problems.append('row %d: column %d has no heading' % (headRow, header.index('') + 1))
    seen = set()
    for h in header:
        if h.lower() in seen:
            problems.append('row %d: two columns are headed %r' % (headRow, h))
        seen.add(h.lower())
    rows = []
    for n, r in lines[1:]:
        if any(r[len(header):]):
            problems.append('row %d has a value past the last heading' % n)
        row = {h: (r[i] if i < len(r) else '') for i, h in enumerate(header)}
        row['_row'] = n
        rows.append(row)
    if problems:
        raise SheetError('\n'.join(problems))
    return header, rows


def _standard(header):
    """{standard column: its heading as written} for the standard columns present."""
    return {h.lower(): h for h in header if h.lower() in STANDARD}


def _values(cell):
    parts = [p.strip() for p in cell.split(',')]
    return [p for p in parts if p] or ['']


def _safe(text):
    return re.sub(r'[^A-Za-z0-9_.+-]+', '_', text).strip('._')[:80]


def _label(heading, value, std):
    if not value:
        return ''
    if heading in (std.get('config'), std.get('map')):
        value = os.path.splitext(os.path.basename(value.replace('\\', '/')))[0]
    return '%s-%s' % (heading, value)


def expand(header, rows):
    """One dict per run the sheet asks for: row, values ({heading: text}), name."""
    std = _standard(header)
    whole = {std[c] for c in _WHOLE if c in std}
    split = [h for h in header if h not in whole]
    runs, problems = [], []
    for row in rows:
        n = row['_row']
        enabled = row.get(std.get('enabled'), '').lower()
        if enabled in _NO:
            continue
        if enabled and enabled not in _YES:
            problems.append('row %d: enabled is %r; use y or n' % (n, row[std['enabled']]))
            continue
        text = row.get(std.get('repeat'), '')
        try:
            repeat = int(text) if text else 1
        except ValueError:
            repeat = -1
        if repeat < 0:
            problems.append('row %d: repeat is %r; use a whole number' % (n, text))
            continue
        choices = [_values(row[h]) for h in split]
        within = [h for h, c in zip(split, choices) if len(c) > 1]
        for combo in itertools.product(*choices):
            values = {h: row[h] for h in header}
            values.update(zip(split, combo))
            for k in range(1, repeat + 1):
                runs.append({'row': n, 'values': values, 'within': within,
                             'repeat': repeat, 'rep': k})
    if problems:
        raise SheetError('\n'.join(problems))
    varying = [h for h in split if len({r['values'][h] for r in runs}) > 1]
    taken = {}
    for r in runs:
        given = r['values'].get(std.get('name'), '')
        parts = [given] + [_label(h, r['values'][h], std) for h in r['within']] if given \
            else [_label(h, r['values'][h], std) for h in varying]
        base = _safe('_'.join(p for p in parts if p)) or 'row%d' % r['row']
        if r['repeat'] > 1:
            base += '_r%d' % r['rep']
        taken[base] = taken.get(base, 0) + 1
        r['name'] = base if taken[base] == 1 else '%s_%d' % (base, taken[base])
    return runs


def _quote(arg):
    return '"%s"' % arg if not arg or re.search(r'\s', arg) else arg


def _option_value(argv, flag):
    """The value given to `flag` in argv (last one wins), or None."""
    value = None
    for i, tok in enumerate(argv):
        if tok == flag and i + 1 < len(argv):
            value = argv[i + 1]
        elif tok.startswith(flag + '='):
            value = tok.split('=', 1)[1]
    return value


def strip_options(argv, parser, drop):
    """argv without the options whose dest is in `drop` (and their values)."""
    actions = {s: a for a in parser._actions for s in a.option_strings}
    out, i = [], 0
    while i < len(argv):
        tok = argv[i]
        i += 1
        flag, eq, _value = tok.partition('=')
        action = actions.get(flag)
        if action is None:
            out.append(tok)
            continue
        taken = []
        if not eq:
            nargs = action.nargs
            if nargs is None or nargs == 1:
                taken = argv[i:i + 1]
            elif nargs == '?':
                if i < len(argv) and not argv[i].startswith('-'):
                    taken = argv[i:i + 1]
            elif nargs != 0:
                while i + len(taken) < len(argv) and not argv[i + len(taken)].startswith('-'):
                    taken = argv[i:i + len(taken) + 1]
        i += len(taken)
        if action.dest not in drop:
            out += [tok] + taken
    return out


def _resolve_config(cell, app, root):
    """(the yaml run_cosim is given, the yaml it will read) for a config cell, or (None, None)."""
    if not cell:
        return None, None
    catalog = _carla_module('app_catalog')
    rel = cell.replace('\\', '/')
    cands = [cell] if os.path.isabs(cell) else []
    declared = {}
    if app:
        here = catalog.app_dir(app, root)
        for c in app.get('configs') or []:
            src = os.path.join(here, *c['path'].split('/'))
            declared[os.path.normcase(os.path.abspath(src))] = src
            if os.path.basename(c['path']).lower() == os.path.basename(rel).lower():
                cands.append(src)
        if not os.path.isabs(cell):
            cands.insert(0, os.path.join(here, *rel.split('/')))
    if not os.path.isabs(cell):
        cands.append(os.path.join(root, *rel.split('/')))
    src = next((os.path.abspath(c) for c in cands if os.path.isfile(c)), None)
    if src is None:
        return None, None
    read = src
    if app and os.path.normcase(src) in declared:
        staged = os.path.join(catalog.apps_home(app['id']), os.path.basename(src))
        if os.path.isfile(staged):
            read = staged
    return src, read


def _dyno_ip(yaml_path):
    """XilSetup's dyno IP in a scenario yaml, or None if it has no XIL."""
    import yaml
    with open(yaml_path, encoding='utf-8-sig') as f:
        doc = yaml.safe_load(f) or {}
    xil = doc.get('XilSetup') or {}
    if not xil.get('EnableXil'):
        return None
    for vals in xil.values():
        for sub in vals if isinstance(vals, list) else []:
            if isinstance(sub, dict) and sub.get('ip'):
                ip = sub['ip']
                return str(ip[0] if isinstance(ip, list) else ip)
    return None


def plan(runs, header, *, apps, root, app=None, map=None, config=None, app_args=None,
         forwarded=(), record=False):
    """Each run resolved to its run_cosim argv: (planned, problems).

    `app`, `map` and `config` stand in for a blank cell; `app_args` comes before every
    run's mapped flags and `forwarded` (run_cosim options) after its own. With `record`,
    each run gets its app's batch recorder (p['recorder']) and that recorder's run_args."""
    catalog = _carla_module('app_catalog')
    find = catalog.find_app
    std = _standard(header)
    own = set(std.values())
    planned, problems = [], []
    for r in runs:
        v = r['values']
        where = 'row %d (%s)' % (r['row'], r['name'])
        appId = v.get(std.get('app'), '') or app or ''
        entry = find(apps, appId) if appId else None
        if not appId:
            problems.append('%s: no app; add an app column' % where)
        elif entry is None:
            problems.append('%s: app %r is not in apps.json' % (where, appId))
        mapping = ((entry or {}).get('batch') or {}).get('columns') or {}
        byColumn = {c.lower(): f for c, f in mapping.items()}
        flags, labels = [], []
        for h in header:
            if h in own:
                continue
            flag = byColumn.get(h.lower())
            if flag is None and h.startswith('-'):
                if h not in mapping.values():
                    problems.append('%s: column %r is not a flag %s maps in apps.json '
                                    '"batch": {"columns": ...}' % (where, h, appId or 'the app'))
                    continue
                flag = h
            if flag is None:
                labels.append(h)
                continue
            value = v.get(h, '')
            if not value or value.lower() in _FLAG_OFF:
                continue
            flags += [flag] if value.lower() in _FLAG_ON else [flag, _quote(value)]
        recorder = None
        if record and entry is not None:
            declared = ((entry.get('batch') or {}).get('recorder')) or {}
            if not declared:
                problems.append('%s: app %s declares no batch recorder, so --record cannot film '
                                'the batch (apps.json "batch": {"recorder": {"script": ...}})'
                                % (where, appId))
            else:
                recorder = os.path.join(catalog.app_dir(entry, root),
                                        *declared['script'].split('/'))
                if not os.path.isfile(recorder):
                    problems.append('%s: batch recorder %s not found' % (where, recorder))
                if declared.get('run_args'):
                    flags.append(declared['run_args'])
        mapName = v.get(std.get('map'), '') or map or ((entry or {}).get('maps') or [''])[0]
        cell = v.get(std.get('config'), '') or config or ''
        if not cell and entry and entry.get('configs'):
            cell = entry['configs'][0]['path']
        cfgArg, yamlRead = _resolve_config(cell, entry, root)
        dynoIp = None
        if cell and cfgArg is None:
            problems.append('%s: config %r not found' % (where, cell))
        elif yamlRead:
            try:
                dynoIp = _dyno_ip(yamlRead)
            except Exception as exc:                     # noqa: BLE001
                problems.append('%s: cannot read %s (%s)' % (where, yamlRead, exc))
        allArgs = ' '.join(a for a in ((app_args or '').strip(), ' '.join(flags)) if a)
        argv = ['--app=' + appId] if appId else []
        argv += ['--map=' + mapName] if mapName else []
        argv += ['--config=' + cfgArg] if cfgArg else []
        argv += ['--app-args=' + allArgs] if allArgs else []
        # --fresh: a sheet run never reads the saved run profile.
        argv += ['--fresh', '--no-update-check'] + list(forwarded)
        try:
            _check_argv(argv)
        except BatchError as exc:
            problems.append('%s: run_cosim would refuse it: %s' % (where, exc))
        planned.append(dict(r, app=appId, map=mapName, config=cfgArg, yaml=yamlRead,
                            dyno_ip=dynoIp, app_args=allArgs, labels=labels, argv=argv,
                            recorder=recorder))
    return planned, problems


def show_plan(planned, sheet, forwarded, out=print):
    """The plan screen: every run, its yaml, dyno IP and app args, and the total."""
    rows = [('#', 'name', 'yaml', 'dyno IP', 'app args')]
    for i, p in enumerate(planned, 1):
        rows.append((str(i), p['name'], os.path.basename(p['yaml'] or '') or '-',
                     p['dyno_ip'] or '-', p['app_args'] or '-'))
    widths = [max(len(r[c]) for r in rows) for c in range(4)]
    out('[batch] sheet %s' % sheet)
    for r in rows:
        out('  ' + '  '.join(r[c].ljust(widths[c]) for c in range(4)) + '  ' + r[4])
    out('[batch] %d run%s' % (len(planned), '' if len(planned) == 1 else 's'))
    if forwarded:
        out('[batch] every run also gets: %s' % subprocess.list2cmdline(list(forwarded)))
    recorders = sorted({p['recorder'] for p in planned if p.get('recorder')})
    if recorders:
        out('[batch] recording: one OBS video of the whole batch, by %s' % ', '.join(recorders))


def batches_root(root):
    return os.path.join(root, 'RealSim_tmp', 'batches')


def _stem(sheet):
    return _safe(os.path.splitext(os.path.basename(sheet))[0]) or 'sheet'


def find_unfinished(root, sheet, names):
    """The latest batch of this sheet, if some of `names` are not done in it, else None."""
    pattern = re.compile(r'^(\d{8}_\d{6})_%s$' % re.escape(_stem(sheet)))
    try:
        found = sorted(d for d in os.listdir(batches_root(root)) if pattern.match(d))
    except OSError:
        return None
    if not found:
        return None
    path = os.path.join(batches_root(root), found[-1])
    status = _readJson(os.path.join(path, STATUS_FILE))
    if not isinstance(status, dict):
        return None
    done = {r.get('name') for r in status.get('results') or [] if r.get('status') == 'ok'}
    k = sum(1 for n in names if n in done)
    if k >= len(names):
        return None
    when = datetime.datetime.strptime(pattern.match(found[-1]).group(1), '%Y%m%d_%H%M%S')
    return {'dir': path, 'done': done & set(names), 'k': k, 'n': len(names), 'when': when}


def new_batch_dir(root, sheet, now=None):
    """RealSim_tmp/batches/<YYYYMMDD_HHMMSS>_<sheet>/ with runs.xlsx, the input copy."""
    now = now or datetime.datetime.now()
    os.makedirs(batches_root(root), exist_ok=True)
    while True:
        path = os.path.join(batches_root(root),
                            '%s_%s' % (now.strftime('%Y%m%d_%H%M%S'), _stem(sheet)))
        try:
            os.mkdir(path)
            break
        except FileExistsError:
            now += datetime.timedelta(seconds=1)
    copy = os.path.join(path, 'runs.xlsx')
    if os.path.splitext(sheet)[1].lower() == '.csv':
        import openpyxl
        wb = openpyxl.Workbook()
        with open(sheet, newline='', encoding='utf-8-sig') as f:
            for r in csv.reader(f):
                wb.active.append(r)
        wb.save(copy)
    else:
        shutil.copy2(sheet, copy)
    return path


class _Log(object):
    """Print a line and keep it in batch.log."""

    def __init__(self, path, out=print):
        self.path, self.out = path, out

    def __call__(self, msg):
        self.out(msg)
        try:
            with open(self.path, 'a', encoding='utf-8') as f:
                f.write('%s  %s\n' % (datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S'), msg))
        except OSError:
            pass


def _fixs_commit():
    try:
        with open(os.path.join(FIXS_ROOT, 'BUILD_INFO.txt'), encoding='utf-8-sig',
                  errors='ignore') as f:
            m = re.search(r'Git Commit:\s*([0-9a-fA-F]{7,40})', f.read())
        if m:
            return m.group(1).lower()
    except OSError:
        pass
    try:
        return subprocess.check_output(['git', '-C', FIXS_ROOT, 'rev-parse', 'HEAD'],
                                       stderr=subprocess.DEVNULL, text=True).strip() or None
    except (OSError, subprocess.CalledProcessError):
        return None


def _set_aside(runDir):
    """Move an earlier attempt's files into attempt_<n>/, so this attempt starts clean."""
    names = [n for n in ('console.log', RECORD_FILE, 'fixs', 'app')
             if os.path.exists(os.path.join(runDir, n))]
    if not names:
        return
    n = 1
    while os.path.exists(os.path.join(runDir, 'attempt_%d' % n)):
        n += 1
    dest = os.path.join(runDir, 'attempt_%d' % n)
    os.makedirs(dest)
    for name in names:
        shutil.move(os.path.join(runDir, name), os.path.join(dest, name))


#: The dyno_events.txt line run_cosim writes for the first START.
_START_EVENT = re.compile(r'START stamp (\d{6}) \((\d{4}-\d{2}-\d{2}) ')


def _start_stamp(record, eventsPath):
    """{'start_date', 'start_hhmmss'} of the run's first rig START, if it was recorded."""
    stamp = record.get('start_stamp')
    if stamp not in (None, ''):
        return {'start_date': str(record.get('start_date') or ''),
                'start_hhmmss': '%06d' % int(stamp)}
    try:
        with open(eventsPath, encoding='utf-8', errors='replace') as f:
            m = _START_EVENT.search(f.read())
    except OSError:
        return {}
    return {'start_date': m.group(2), 'start_hhmmss': m.group(1)} if m else {}


def _xl(value):
    """A value as results.xlsx should hold it: numbers as numbers, objects as json."""
    if isinstance(value, (dict, list)):
        return json.dumps(value)
    if isinstance(value, str):
        try:
            return int(value)
        except ValueError:
            pass
        try:
            return float(value) if re.match(r'^-?\d*\.\d+(e-?\d+)?$', value, re.I) else value
        except ValueError:
            return value
    return value


#: Kept as text in results.xlsx: a number there would drop a leading zero.
_TEXT_COLUMNS = ('name', 'start_date', 'start_hhmmss')


def write_results(batchDir, header, planned, statuses, log=print):
    """results.xlsx: every input column, the status, START and the app's result.json."""
    import openpyxl
    std = _standard(header)
    nameCol = std.get('name') or 'name'
    cols = list(header) if 'name' in std else ['name'] + list(header)
    fixed = ['status', 'started', 'duration_s']
    rows, stampCols, extra = [], [], []
    for p, status in zip(planned, statuses):
        runDir = os.path.join(batchDir, p['name'])
        record = _readJson(os.path.join(runDir, RECORD_FILE)) or {}
        result = _readJson(os.path.join(runDir, 'app', 'result.json'))
        row = dict(p['values'])
        row[nameCol] = p['name']
        row['status'] = status
        if status != 'pending':
            row['started'] = record.get('started', '')
            row['duration_s'] = record.get('duration_s', '')
        stamp = _start_stamp(record, os.path.join(runDir, 'fixs', 'dyno_events.txt'))
        if stamp:
            stampCols = ['start_date', 'start_hhmmss']
            row.update(stamp)
        for key, value in (result.items() if isinstance(result, dict) else ()):
            col = key if key not in cols + fixed + stampCols else 'result_' + key
            row[col] = value
            if col not in extra:
                extra.append(col)
        rows.append(row)
    header = cols + fixed + stampCols + extra
    wb = openpyxl.Workbook()
    ws = wb.active
    ws.title = 'results'
    ws.append(header)
    for row in rows:
        ws.append([row.get(c, '') if c in _TEXT_COLUMNS else _xl(row.get(c, ''))
                   for c in header])
    path = os.path.join(batchDir, RESULTS_FILE)
    tmp = os.path.join(batchDir, '~results.%d.xlsx' % os.getpid())
    try:
        wb.save(tmp)
        os.replace(tmp, path)
    except OSError as exc:
        log('[batch] could not write %s (%s; open in Excel?); next run rewrites it'
            % (path, exc))
        try:
            os.remove(tmp)
        except OSError:
            pass


def _detached(cmd, cwd, env, out):
    """Popen `cmd` outside this console and, where allowed, this process's job, so neither
    a Ctrl+C here nor a killed batch takes it down before it has stopped."""
    kw = dict(cwd=cwd, env=env, stdin=subprocess.DEVNULL, stdout=out, stderr=subprocess.STDOUT)
    if platform.system() != 'Windows':
        return subprocess.Popen(cmd, start_new_session=True, **kw)
    flags = 0x00000200 | 0x08000000                 # CREATE_NEW_PROCESS_GROUP | CREATE_NO_WINDOW
    try:
        return subprocess.Popen(cmd, creationflags=flags | 0x01000000, **kw)  # BREAKAWAY_FROM_JOB
    except OSError:
        return subprocess.Popen(cmd, creationflags=flags, **kw)


def _wait_for(batchDir, names, proc, timeout_s):
    """The first of `names` to appear in batchDir, or None once `proc` exits or time is up."""
    end = time.time() + timeout_s
    while True:
        for n in names:
            if os.path.exists(os.path.join(batchDir, n)):
                return n
        if proc.poll() is not None or time.time() >= end:
            return None
        time.sleep(0.5)


def start_recorder(script, batchDir, *, python=None, env=None, log=print,
                   wait_s=RECORDER_START_S):
    """Start the app's batch recorder beside this batch; return its Popen once it records,
    gives up, or `wait_s` passes."""
    for n in (BATCH_DONE, RECORDER_STARTED, RECORDER_DONE):
        try:
            os.remove(os.path.join(batchDir, n))        # an earlier attempt's, on a resume
        except OSError:
            pass
    title = 'FIXS batch [%s]' % os.path.basename(batchDir)
    if platform.system() == 'Windows':
        try:
            import ctypes
            ctypes.windll.kernel32.SetConsoleTitleW(title)
        except (AttributeError, OSError):
            pass
    cmd = [python or sys.executable, script, '--batch-dir', batchDir, '--pid', str(os.getpid()),
           '--console-title', title]
    log('[batch] recording: %s' % subprocess.list2cmdline(cmd))
    with open(os.path.join(batchDir, 'recorder.log'), 'a', encoding='utf-8') as out:
        proc = _detached(cmd, os.path.dirname(script), env, out)
    if _wait_for(batchDir, (RECORDER_STARTED, RECORDER_DONE), proc, wait_s) == RECORDER_STARTED:
        log('[batch] recording started')
    else:
        log('[batch] the recorder is not recording (see recorder.log); the batch goes on '
            'without a video')
    return proc


@contextlib.contextmanager
def recording(script, batchDir, *, python=None, env=None, log=print):
    """With a recorder `script`, the batch recorder around the body: started before it,
    told the batch is done after it, however it ends."""
    if not script:
        yield
        return
    proc = start_recorder(script, batchDir, python=python, env=env, log=log)
    try:
        yield
    finally:
        stop_recorder(proc, batchDir, log=log)


def stop_recorder(proc, batchDir, *, log=print, wait_s=RECORDER_STOP_S):
    """Write batch_done and wait for the recorder to write recorder_done."""
    open(os.path.join(batchDir, BATCH_DONE), 'a').close()
    if _wait_for(batchDir, (RECORDER_DONE,), proc, wait_s):
        log('[batch] recording finished; the video is in %s' % batchDir)
    else:
        log('[batch] the recorder did not finish within %d s; see %s'
            % (wait_s, os.path.join(batchDir, 'recorder.log')))


def run_sheet(planned, batchDir, header, *, on_fail='next', done=(), python=None, cwd=None,
              env=None, timeout_s=RUN_WALL_TIMEOUT_S, slot=None, recorder=None, log=print):
    """Run every planned run not in `done`, keeping batch_status.json and results.xlsx
    current. A rig fault stops the batch whatever `on_fail` says. With `recorder` (a
    script), one recording of the whole batch (module doc). Returns the results."""
    if on_fail not in ON_FAIL:
        raise BatchError('on_fail is one of %s, not %r' % ('/'.join(ON_FAIL), on_fail))
    cwd = cwd or _app_root()
    python = python or sys.executable
    baseEnv = _baseEnv(env)
    total = len(planned)
    statusPath = os.path.join(batchDir, STATUS_FILE)
    status = {'batch': batchDir, 'run': 0, 'of': total, 'name': None, 'stage': 'starting',
              'results': [{'name': p['name'], 'status': 'ok' if p['name'] in done else 'pending'}
                          for p in planned]}
    commit = _fixs_commit()

    def save(**changes):
        status.update(changes)
        _writeJson(statusPath, status)

    def results():
        write_results(batchDir, header, planned, [r['status'] for r in status['results']], log)

    save()
    with recording(recorder, batchDir, python=python, env=baseEnv, log=log):
        i = 0
        try:
            for i, p in enumerate(planned, 1):
                if status['results'][i - 1]['status'] == 'ok':
                    continue
                tries = 2 if on_fail == 'retry' else 1
                for attempt in range(1, tries + 1):
                    status['results'][i - 1]['status'] = 'running'
                    outcome = _sheet_run(p, i, total, batchDir, attempt, commit, slot, python,
                                         cwd, baseEnv, timeout_s, log,
                                         lambda stage, i=i, p=p: save(run=i, name=p['name'],
                                                                      stage=stage))
                    status['results'][i - 1]['status'] = outcome
                    save(stage='done' if outcome == 'ok' else 'failed')
                    if outcome in ('ok', 'rig_fault') or attempt == tries:
                        break
                    log('[batch] %s: %s; retrying it once' % (p['name'], outcome))
                results()
                if outcome == 'rig_fault':
                    log('[batch] %s ended on a rig fault: stopping the batch' % p['name'])
                    break
                if outcome != 'ok' and on_fail == 'stop':
                    log('[batch] %s: %s; stopping the batch (on-fail stop)'
                        % (p['name'], outcome))
                    break
        except KeyboardInterrupt:
            if i:
                status['results'][i - 1]['status'] = 'interrupted'
            save(stage='failed')
            results()
            raise
        states = [r['status'] for r in status['results']]
        save(stage='done' if all(s == 'ok' for s in states) else 'failed')
        results()
        log('[batch] %d of %d ok; results in %s'
            % (states.count('ok'), total, os.path.join(batchDir, RESULTS_FILE)))
        return status['results']


def _sheet_run(p, i, total, batchDir, attempt, commit, slot, python, cwd, baseEnv,
               timeout_s, log, stage):
    """One attempt at one sheet run; its status."""
    runDir = os.path.join(batchDir, p['name'])
    os.makedirs(runDir, exist_ok=True)
    _set_aside(runDir)
    for sub in ('fixs', 'app', 'dyno'):
        os.makedirs(os.path.join(runDir, sub), exist_ok=True)
    recordPath = os.path.join(runDir, RECORD_FILE)
    mine = {'name': p['name'], 'row': p['row'], 'attempt': attempt, 'fixs_commit': commit,
            'yaml': p['yaml'], 'config': p['config'], 'dyno_ip': p['dyno_ip'],
            'app': p['app'], 'map': p['map'], 'app_args': p['app_args'], 'argv': p['argv']}
    _writeJson(recordPath, dict(mine, slot=slot))
    stage('starting')
    log('[batch] %d/%d %s%s: %s' % (i, total, p['name'],
                                   ' (retry)' if attempt > 1 else '',
                                   subprocess.list2cmdline(p['argv'])))
    cmd = [python, RUN_COSIM] + p['argv'] + ['--run-info', recordPath]
    runEnv = dict(baseEnv, FIXS_BATCH_RUN='%d/%d' % (i, total), FIXS_BATCH_NAME=p['name'],
                  FIXS_BATCH_RUN_DIR=runDir)
    end, rc, started, ended = _launch(cmd, cwd, runEnv, os.path.join(runDir, 'console.log'),
                                      recordPath, timeout_s, python, baseEnv, log, p['name'],
                                      on_stage=stage)
    record = _readJson(recordPath) or {}
    if end == 'timeout':
        outcome = 'timeout'
    elif record.get('rig_fault') is True:
        outcome = 'rig_fault'
    else:
        outcome = 'ok' if rc == 0 else 'failed'
    record.update({k: v for k, v in mine.items() if k not in record or k == 'attempt'})
    record.setdefault('slot', slot)
    record.update(status=outcome, returncode=rc, started=_iso(started),
                  duration_s=round(ended - started, 1))
    _writeJson(recordPath, record)
    log('[batch] %d/%d %s: %s (exit %s, %.0f s)' % (i, total, p['name'], outcome, rc,
                                                  ended - started))
    return outcome


def list_sheets(root):
    d = os.path.join(root, 'batches')
    try:
        names = sorted(os.listdir(d))
    except OSError:
        return []
    return [os.path.join(d, n) for n in names
            if os.path.splitext(n)[1].lower() in ('.xlsx', '.csv') and not n.startswith('~$')]


def _find_sheet(sheet, root):
    for cand in (sheet, os.path.join(root, 'batches', sheet)):
        if os.path.isfile(cand):
            return os.path.abspath(cand)
    return None


def _pick_sheet(root, ask, out):
    sheets = list_sheets(root)
    out('[batch] run sheets in %s:' % os.path.join(root, 'batches'))
    for i, s in enumerate(sheets, 1):
        out('   %d) %s' % (i, os.path.basename(s)))
    if not sheets:
        out('   (none)')
    while True:
        ans = ask('[batch] Which? %sor type a path, Q to quit: '
                  % ('[1-%d] ' % len(sheets) if sheets else '')).strip().strip('"')
        if ans.lower() == 'q':
            return None
        if ans.isdigit() and 1 <= int(ans) <= len(sheets):
            return sheets[int(ans) - 1]
        if ans and _find_sheet(ans, root):
            return ans
        out('[batch] not a number from the list or a sheet: %r' % ans)


def _input(prompt):
    try:
        return input(prompt)
    except EOFError:
        return ''


def sheet_main(sheet=None, *, on_fail=None, yes=False, record=False, app=None, map=None,
               config=None, app_args=None, forwarded=(), root=None, apps=None,
               interactive=None, ask=None, python=None, timeout_s=RUN_WALL_TIMEOUT_S,
               out=print):
    """run_cosim --batch: pick a sheet, show the plan, ask, then run it. An exit code.
    With `record`, one video of the whole batch (module doc)."""
    root = root or _app_root()
    ask = ask or _input
    interactive = sys.stdin.isatty() if interactive is None else interactive
    if not interactive and not yes:
        out('[batch] no one is at the keyboard to answer; pass --yes (and --on-fail) '
            'to run a batch from a script.')
        return 2
    try:
        import openpyxl  # noqa: F401
    except ImportError:
        out('[batch] run sheets need openpyxl, which this env lacks: %s -m pip install openpyxl'
            % sys.executable)
        return 2
    if not sheet:
        if not interactive:
            out('[batch] name the sheet: run_cosim --batch <sheet> --yes')
            return 2
        sheet = _pick_sheet(root, ask, out)
        if sheet is None:
            return 1
    path = _find_sheet(sheet, root)
    if path is None:
        out('[batch] no run sheet %s (looked here and in %s)'
            % (sheet, os.path.join(root, 'batches')))
        return 2
    try:
        header, rows = read_sheet(path)
        runs = expand(header, rows)
    except SheetError as exc:
        for line in str(exc).splitlines():
            out('[batch] %s: %s' % (os.path.basename(path), line))
        out('[batch] nothing was started; fix the sheet and run it again.')
        return 2
    if apps is None:
        apps = _carla_module('app_catalog').load_catalog(root)
    planned, problems = plan(runs, header, apps=apps, root=root, app=app, map=map,
                             config=config, app_args=app_args, forwarded=forwarded,
                             record=record)
    recorders = {p['recorder'] for p in planned if p.get('recorder')}
    if len(recorders) > 1:
        problems.append("the rows' apps have different batch recorders, and one video needs "
                        "one: record one app's rows at a time")
    show_plan(planned, path, forwarded, out)
    if problems:
        for line in problems:
            out('[batch] %s' % line)
        out('[batch] %d problem%s: nothing was started; fix the sheet and run it again.'
            % (len(problems), '' if len(problems) == 1 else 's'))
        return 2
    if not planned:
        out('[batch] every row is disabled; nothing to run.')
        return 0

    resume = find_unfinished(root, path, [p['name'] for p in planned])
    if resume:
        q = '[batch] Found batch from %s, %d of %d done. Resume? [Y/n] ' % (
            resume['when'].strftime('%Y-%m-%d %H:%M:%S'), resume['k'], resume['n'])
        if yes:
            out(q + 'Y (--yes)')
        elif ask(q).strip().lower() not in ('', 'y', 'yes'):
            resume = None
    if on_fail is None:
        if yes:
            on_fail = 'next'
        else:
            out('[batch] If a run fails:\n   1) go on to the next row\n'
                '   2) retry it once, then go on\n   3) stop the batch\n'
                '   A rig fault always stops the batch.')
            while on_fail is None:
                ans = ask('[batch] Which? [1-3], Enter = 1: ').strip()
                on_fail = {'': 'next', '1': 'next', '2': 'retry', '3': 'stop'}.get(ans)
    if not yes and ask('[batch] Start? [Y/n] ').strip().lower() not in ('', 'y', 'yes'):
        out('[batch] cancelled.')
        return 1

    batchDir = resume['dir'] if resume else new_batch_dir(root, path)
    log = _Log(os.path.join(batchDir, 'batch.log'), out)
    log('[batch] %s %s: %d runs%s, on fail: %s' % (
        'resuming' if resume else 'batch', batchDir, len(planned),
        ' (%d already done)' % resume['k'] if resume else '', on_fail))
    try:
        res = run_sheet(planned, batchDir, header, on_fail=on_fail,
                        done=resume['done'] if resume else (), python=python, cwd=root,
                        timeout_s=timeout_s, slot=_option_value(list(forwarded), '--slot'),
                        recorder=recorders.pop() if recorders else None, log=log)
    except KeyboardInterrupt:
        log('[batch] interrupted; run it again to resume.')
        return 130
    return 0 if all(r['status'] == 'ok' for r in res) else 1


def main(argv=None):
    ap = argparse.ArgumentParser(description='Run co-sims one after another (fixs.batch).')
    ap.add_argument('runs', help='yaml with base: and runs: (see fixs/batch.py)')
    ap.add_argument('--out-dir', default=None, help='where the logs and manifest go')
    ap.add_argument('--timeout', type=float, default=None,
                    help='seconds per run, for runs without their own timeout_s')
    ap.add_argument('--stop-on-fail', action='store_true', help='stop at the first failed run')
    a = ap.parse_args(argv)
    try:
        runs = load(a.runs)
    except BatchError as exc:
        sys.exit('[batch] %s: %s' % (a.runs, exc))
    results = run(runs, timeout_s=a.timeout, out_dir=a.out_dir, stop_on_fail=a.stop_on_fail)
    return 0 if results and all(r['status'] == 'ok' for r in results) else 1


if __name__ == '__main__':
    sys.exit(main())
