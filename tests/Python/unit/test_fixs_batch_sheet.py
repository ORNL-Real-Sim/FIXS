"""run_cosim --batch run sheets (CommonLib/fixs/batch.py, #494).

The runs go to a stub run_cosim, so nothing here launches a co-sim.

Run:  pytest tests/Python/unit/test_fixs_batch_sheet.py -v
"""
import json
import os
import sys
import textwrap

import pytest

openpyxl = pytest.importorskip('openpyxl')

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, 'scripts', 'cosim'))

import app_catalog  # noqa: E402
import run_cosim  # noqa: E402
from CommonLib.fixs import batch  # noqa: E402
from CommonLib.fixs.batch import SheetError  # noqa: E402

UDP_YAML = textwrap.dedent("""\
    SimulationSetup:
      TrafficSimulatorPort: 1337
    XilSetup:
      EnableXil: true
      Transport: udp
      VehicleSubscription:
      - type: ego
        ip: ["192.168.140.24"]
        port: [5010]
    """)
PLAIN_YAML = "SimulationSetup:\n  TrafficSimulatorPort: 1337\n"


def _xlsx(path, rows):
    wb = openpyxl.Workbook()
    for r in rows:
        wb.active.append(r)
    wb.save(str(path))
    return str(path)


def _csv(path, text):
    path.write_text(textwrap.dedent(text), encoding='utf-8')
    return str(path)


#: A batch recorder: keeps its argv, says it records, and stops at batch_done.
_RECORDER = textwrap.dedent('''
    import json, os, sys, time
    d = sys.argv[sys.argv.index('--batch-dir') + 1]
    json.dump(sys.argv[1:], open(os.path.join(d, 'recorder_args.json'), 'w'))
    open(os.path.join(d, 'recorder_started'), 'w').close()
    end = time.time() + 30
    while time.time() < end and not os.path.exists(os.path.join(d, 'batch_done')):
        time.sleep(0.1)
    open(os.path.join(d, 'recorder_done'), 'w').close()
''')


@pytest.fixture
def repo(tmp_path, monkeypatch):
    """An app repo with one app, 'demo', mapping egoDepart and record to its flags."""
    scen = tmp_path / 'apps' / 'demo' / 'Scen'
    scen.mkdir(parents=True)
    (scen / 'config_udp.yaml').write_text(UDP_YAML, encoding='utf-8')
    (scen / 'config_plain.yaml').write_text(PLAIN_YAML, encoding='utf-8')
    monkeypatch.setattr(app_catalog, 'apps_home',
                        lambda app_id=None: str(tmp_path / 'home' / (app_id or '')))
    app = app_catalog._normalize_app({
        'id': 'demo', 'maps': ['demo_map'],
        'configs': ['Scen/config_udp.yaml', 'Scen/config_plain.yaml'],
        'batch': {'columns': {'egoDepart': '--egoDepart', 'record': '--record',
                              'mode': '--mode', 'tag': '--runTag'}}})
    rec = tmp_path / 'apps' / 'filmed' / 'recording'
    rec.mkdir(parents=True)
    (rec / 'rec.py').write_text(_RECORDER)
    filmed = app_catalog._normalize_app({
        'id': 'filmed',
        'batch': {'columns': {'mode': '--mode'},
                  'recorder': {'script': 'recording/rec.py', 'run_args': '--views --layout b'}}})
    return tmp_path, [app, filmed]


# --------------------------------------------------------------------------- #
# reading and expanding
# --------------------------------------------------------------------------- #
def test_an_xlsx_is_read_with_numbers_as_written(tmp_path):
    p = _xlsx(tmp_path / 's.xlsx', [['App', 'egoDepart', 'notes'], [],
                                     ['demo', 29114, 'a, b'], ['demo', 29158.0, None]])
    header, rows = batch.read_sheet(p)
    assert header == ['App', 'egoDepart', 'notes']
    assert [r['egoDepart'] for r in rows] == ['29114', '29158']
    assert [r['_row'] for r in rows] == [3, 4]


def test_a_list_cell_is_one_run_per_value_and_two_are_every_combination(tmp_path):
    p = _csv(tmp_path / 's.csv', '''\
        app,egoDepart,controller,notes
        demo,"29114, 29158","ornl,anl","one, two"
        ''')
    runs = batch.expand(*batch.read_sheet(p))
    assert [(r['values']['egoDepart'], r['values']['controller']) for r in runs] == [
        ('29114', 'ornl'), ('29114', 'anl'), ('29158', 'ornl'), ('29158', 'anl')]
    assert all(r['values']['notes'] == 'one, two' for r in runs)
    assert runs[0]['name'] == 'egoDepart-29114_controller-ornl'


def test_enabled_n_skips_and_repeat_runs_a_row_n_times(tmp_path):
    p = _csv(tmp_path / 's.csv', '''\
        app,enabled,repeat,egoDepart
        demo,y,2,1
        demo,n,5,2
        demo,,,3
        ''')
    runs = batch.expand(*batch.read_sheet(p))
    assert [r['values']['egoDepart'] for r in runs] == ['1', '1', '3']
    assert [r['name'] for r in runs] == ['egoDepart-1_r1', 'egoDepart-1_r2', 'egoDepart-3']


def test_a_given_name_is_kept_and_its_own_list_cells_tell_its_runs_apart(tmp_path):
    p = _csv(tmp_path / 's.csv', '''\
        name,app,egoDepart
        east,demo,"1,2"
        east,demo,3
        ,demo,3
        ''')
    names = [r['name'] for r in batch.expand(*batch.read_sheet(p))]
    assert names == ['east_egoDepart-1', 'east_egoDepart-2', 'east', 'egoDepart-3']


def test_nothing_varying_and_no_name_is_named_by_its_row(tmp_path):
    p = _csv(tmp_path / 's.csv', 'app\ndemo\n')
    assert [r['name'] for r in batch.expand(*batch.read_sheet(p))] == ['row2']


def test_bad_enabled_and_repeat_values_are_reported_together(tmp_path):
    p = _csv(tmp_path / 's.csv', 'app,enabled,repeat\ndemo,maybe,1\ndemo,y,two\n')
    with pytest.raises(SheetError) as exc:
        batch.expand(*batch.read_sheet(p))
    assert 'row 2: enabled' in str(exc.value) and 'row 3: repeat' in str(exc.value)


# --------------------------------------------------------------------------- #
# the plan
# --------------------------------------------------------------------------- #
def _plan(repo, text, **kw):
    root, apps = repo
    p = _csv(root / 'plan.csv', text)
    header, rows = batch.read_sheet(p)
    return batch.plan(batch.expand(header, rows), header, apps=apps, root=str(root), **kw)


def test_mapped_columns_become_app_args_and_others_are_labels(repo):
    planned, problems = _plan(repo, '''\
        app,config,egoDepart,record,operator,tag
        demo,Scen/config_udp.yaml,29114,y,ann,east side
        demo,config_plain.yaml,29158,n,bob,
        ''', app_args='--penetrationRate 0.0', forwarded=['--slot', '2'])
    assert problems == []
    first, second = planned
    assert first['app_args'] == '--penetrationRate 0.0 --egoDepart 29114 --record --runTag "east side"'
    assert second['app_args'] == '--penetrationRate 0.0 --egoDepart 29158'
    assert first['labels'] == ['operator']
    assert first['dyno_ip'] == '192.168.140.24' and second['dyno_ip'] is None
    assert first['map'] == 'demo_map'
    assert first['config'].endswith(os.path.join('Scen', 'config_udp.yaml'))
    assert second['config'].endswith(os.path.join('Scen', 'config_plain.yaml'))
    assert first['argv'][-4:] == ['--fresh', '--no-update-check', '--slot', '2']


def test_a_blank_config_is_the_apps_first(repo):
    planned, problems = _plan(repo, 'app,egoDepart\ndemo,1\n')
    assert problems == [] and planned[0]['config'].endswith('config_udp.yaml')


def test_the_staged_copy_is_the_yaml_read(repo):
    root, _apps = repo
    staged = root / 'home' / 'demo'
    staged.mkdir(parents=True)
    (staged / 'config_udp.yaml').write_text(UDP_YAML.replace('192.168.140.24', '10.0.0.9'))
    planned, _ = _plan(repo, 'app,config\ndemo,Scen/config_udp.yaml\n')
    assert planned[0]['dyno_ip'] == '10.0.0.9'
    assert planned[0]['config'].endswith(os.path.join('Scen', 'config_udp.yaml'))


def test_a_missing_yaml_an_unknown_app_and_an_unmapped_flag_are_problems(repo):
    _planned, problems = _plan(repo, '''\
        app,config,--speed
        demo,Scen/nope.yaml,3
        other,,
        ''')
    text = '\n'.join(problems)
    assert "config 'Scen/nope.yaml' not found" in text
    assert "app 'other' is not in apps.json" in text
    assert "column '--speed' is not a flag demo maps" in text


def test_a_heading_written_as_a_mapped_flag_is_that_flag(repo):
    planned, problems = _plan(repo, 'app,--egoDepart\ndemo,7\n')
    assert problems == [] and planned[0]['app_args'] == '--egoDepart 7'


def test_a_bad_row_stops_at_the_plan_screen_before_any_run(repo, monkeypatch):
    root, apps = repo
    p = _csv(root / 'bad.csv', 'app,config\ndemo,Scen/config_udp.yaml\ndemo,Scen/gone.yaml\n')
    monkeypatch.setattr(batch, 'RUN_COSIM', str(root / 'never_run.py'))
    lines = []
    rc = batch.sheet_main(p, yes=True, root=str(root), apps=apps, interactive=False,
                          out=lines.append)
    assert rc == 2
    text = '\n'.join(lines)
    assert 'gone.yaml' in text and 'nothing was started' in text
    assert '192.168.140.24' in text                 # the good row is still on the plan
    assert not os.path.exists(batch.batches_root(str(root)))


def test_a_script_must_say_yes():
    lines = []
    assert batch.sheet_main('x.csv', interactive=False, out=lines.append) == 2
    assert '--yes' in lines[0]


# --------------------------------------------------------------------------- #
# running a sheet
# --------------------------------------------------------------------------- #
_STUB = textwrap.dedent('''
    import json, os, sys, time
    args = sys.argv[1:]
    info = args[args.index('--run-info') + 1]
    runDir = os.environ['FIXS_BATCH_RUN_DIR']
    appArgs = next((a.split('=', 1)[1] for a in args if a.startswith('--app-args=')), '')
    mode = appArgs.split('--mode ')[1].split()[0] if '--mode ' in appArgs else 'ok'
    with open(os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(runDir))), 'calls.txt'), 'a') as f:
        f.write(os.environ['FIXS_BATCH_NAME'] + '\\n')
    print('stub', os.environ['FIXS_BATCH_RUN'], appArgs, os.environ.get('COSIM_APP_ARGS'))
    record = {'run': 'stub-%d' % os.getpid(), 'slot': 3, 'fixs': 'test',
              'start_stamp': 93015, 'start_date': '2026-12-08'}
    if mode == 'rigfault':
        record.update(rig_fault=True, rig_fault_error='rig reported FAULT')
    json.dump(record, open(info, 'w'))
    json.dump({'complete': mode == 'ok', 'travel_time_s': 412.5, 'end_reason': mode,
               'egoDepart': 1}, open(os.path.join(runDir, 'app', 'result.json'), 'w'))
    if mode == 'sleep':
        time.sleep(30)
    if mode == 'flaky' and os.path.isdir(os.path.join(runDir, 'attempt_1')):
        sys.exit(0)
    if mode == 'failonce':
        marker = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(runDir))),
                              'failed_once')
        if not os.path.exists(marker):
            open(marker, 'w').close()
            sys.exit(3)
        sys.exit(0)
    sys.exit(0 if mode == 'ok' else 3)
''')


@pytest.fixture
def stub(repo, monkeypatch):
    root, apps = repo
    p = root / 'run_cosim_stub.py'
    p.write_text(_STUB)
    monkeypatch.setattr(batch, 'RUN_COSIM', str(p))
    monkeypatch.setenv('COSIM_APP_ARGS', '--leaked')
    return root, apps


def _go(stub, text, name='day1.csv', **kw):
    root, apps = stub
    p = _csv(root / name, text)
    kw.setdefault('yes', True)
    rc = batch.sheet_main(p, root=str(root), apps=apps, interactive=kw.pop('interactive', False),
                          out=lambda m: None, **kw)
    found = sorted(os.listdir(batch.batches_root(str(root))))
    return rc, os.path.join(batch.batches_root(str(root)), found[-1])


def _calls(root):
    path = os.path.join(str(root), 'RealSim_tmp', 'calls.txt')
    return open(path).read().split() if os.path.exists(path) else []


def _results(batchDir):
    ws = openpyxl.load_workbook(os.path.join(batchDir, 'results.xlsx')).active
    rows = list(ws.iter_rows(values_only=True))
    return [dict(zip(rows[0], r)) for r in rows[1:]]


def test_a_sheet_run_writes_the_batch_folder_per_the_interface(stub):
    root, _ = stub
    rc, bd = _go(stub, '''\
        app,config,egoDepart,operator
        demo,Scen/config_udp.yaml,"1,2",ann
        ''', forwarded=['--slot', '3'])
    assert rc == 0
    assert os.path.basename(bd).endswith('_day1')
    for f in ('runs.xlsx', 'results.xlsx', 'batch.log', 'batch_status.json'):
        assert os.path.isfile(os.path.join(bd, f)), f
    run = os.path.join(bd, 'egoDepart-1')
    for sub in ('console.log', 'run_record.json', 'fixs', 'app', 'dyno'):
        assert os.path.exists(os.path.join(run, sub)), sub
    console = open(os.path.join(run, 'console.log')).read()
    assert 'stub 1/2 --egoDepart 1 None' in console        # COSIM_APP_ARGS does not leak
    record = json.load(open(os.path.join(run, 'run_record.json')))
    assert record['dyno_ip'] == '192.168.140.24' and record['slot'] == 3
    assert record['yaml'].endswith('config_udp.yaml') and 'fixs_commit' in record
    assert record['status'] == 'ok' and record['run'].startswith('stub-')
    status = json.load(open(os.path.join(bd, 'batch_status.json')))
    assert status['batch'] == bd and status['of'] == 2 and status['run'] == 2
    assert status['stage'] == 'done' and status['name'] == 'egoDepart-2'
    assert status['results'] == [{'name': 'egoDepart-1', 'status': 'ok'},
                                 {'name': 'egoDepart-2', 'status': 'ok'}]
    rows = _results(bd)
    assert [r['name'] for r in rows] == ['egoDepart-1', 'egoDepart-2']
    first = rows[0]
    assert first['egoDepart'] == 1 and first['operator'] == 'ann' and first['status'] == 'ok'
    assert first['complete'] is True and first['travel_time_s'] == 412.5
    assert first['result_egoDepart'] == 1                   # a result key never hides an input
    assert first['start_date'] == '2026-12-08' and first['start_hhmmss'] == '093015'


def test_the_start_stamp_falls_back_to_dyno_events(tmp_path):
    events = tmp_path / 'dyno_events.txt'
    assert batch._start_stamp({}, str(events)) == {}
    events.write_text('14:32:05  rig hello\n14:32:05  START stamp 143205 (2026-12-08 14:32:05)\n')
    assert batch._start_stamp({}, str(events)) == {'start_date': '2026-12-08',
                                                    'start_hhmmss': '143205'}


def test_on_fail_next_goes_on(stub):
    rc, bd = _go(stub, 'app,mode\ndemo,"fail,ok"\n', on_fail='next')
    assert rc == 1
    assert [r['status'] for r in _results(bd)] == ['failed', 'ok']


def test_on_fail_stop_stops_and_leaves_the_rest_pending(stub):
    rc, bd = _go(stub, 'app,mode\ndemo,"fail,ok"\n', on_fail='stop')
    status = json.load(open(os.path.join(bd, 'batch_status.json')))
    assert [r['status'] for r in status['results']] == ['failed', 'pending']
    assert status['stage'] == 'failed' and rc == 1


def test_on_fail_retry_runs_a_failed_row_once_more(stub):
    root, _ = stub
    rc, bd = _go(stub, 'app,mode\ndemo,"flaky,fail,ok"\n', on_fail='retry')
    assert [r['status'] for r in _results(bd)] == ['ok', 'failed', 'ok']
    assert _calls(root) == ['mode-flaky', 'mode-flaky', 'mode-fail', 'mode-fail', 'mode-ok']
    assert os.path.isfile(os.path.join(bd, 'mode-flaky', 'attempt_1', 'console.log'))


@pytest.mark.parametrize('on_fail', ['next', 'retry'])
def test_a_rig_fault_stops_the_batch_whatever_on_fail_says(stub, on_fail):
    root, _ = stub
    rc, bd = _go(stub, 'app,mode\ndemo,"ok,rigfault,ok"\n', on_fail=on_fail)
    status = json.load(open(os.path.join(bd, 'batch_status.json')))
    assert [r['status'] for r in status['results']] == ['ok', 'rig_fault', 'pending']
    assert _calls(root) == ['mode-ok', 'mode-rigfault']           # never retried
    assert rc == 1


# run_cosim's own marker reading, its lease dir kept apart from the batch run's fixs/.
_MARKER_STUB = textwrap.dedent('''
    import json, os, sys, tempfile
    from types import SimpleNamespace
    sys.path[:0] = [%r, %r]
    import run_cosim
    from CommonLib import fixs
    from CommonLib.xil import link
    args = sys.argv[1:]
    appArgs = next(a.split('=', 1)[1] for a in args if a.startswith('--app-args='))
    run_cosim._RUN = SimpleNamespace(dir=tempfile.mkdtemp(), id='r1', lease={})
    run_cosim._RUN_INFO = args[args.index('--run-info') + 1]
    os.environ['FIXS_RUN_DIR'] = run_cosim._run_files_dir()
    json.dump({'run': 'r1'}, open(run_cosim._RUN_INFO, 'w'))
    if '--mode rigfault' in appArgs:
        rig = link.UdpRig('127.0.0.1', 1, 0, log=lambda m: None)
        rig._fault('rig reported FAULT (3)')
        rig.close()
    fixs.finish('trip done')
    run_cosim._fold_run_markers()
    sys.exit(0 if run_cosim._finish_reason() == 'trip done' else 4)
''' % (ROOT, os.path.join(ROOT, 'scripts', 'cosim')))


@pytest.mark.skipif(not hasattr(run_cosim, '_fold_run_markers'),
                    reason='this run_cosim does not fold rig markers into --run-info')
def test_run_cosim_finds_the_markers_a_batch_run_leaves_in_its_fixs_folder(repo, monkeypatch):
    root, apps = repo
    p = root / 'run_cosim_markers.py'
    p.write_text(_MARKER_STUB)
    monkeypatch.setattr(batch, 'RUN_COSIM', str(p))
    rc, bd = _go((root, apps), 'app,mode\ndemo,"finish,rigfault,finish"\n', on_fail='next')
    status = json.load(open(os.path.join(bd, 'batch_status.json')))
    assert [r['status'] for r in status['results']] == ['ok', 'rig_fault', 'pending']
    assert os.path.isfile(os.path.join(bd, 'mode-rigfault', 'fixs', 'rig_fault.json'))
    assert rc == 1


def test_a_run_past_the_wall_limit_is_a_timeout(stub):
    rc, bd = _go(stub, 'app,mode\ndemo,sleep\n', timeout_s=3)
    assert [r['status'] for r in _results(bd)] == ['timeout']


def test_an_unfinished_batch_resumes_with_only_the_rows_not_done(stub):
    root, _ = stub
    sheet = 'name,app,mode\na,demo,ok\nb,demo,failonce\nc,demo,ok\n'
    rc, first = _go(stub, sheet, on_fail='stop')
    assert rc == 1 and _calls(root) == ['a', 'b']
    os.remove(os.path.join(str(root), 'RealSim_tmp', 'calls.txt'))
    questions, answers = [], iter(['y'])

    def ask(q):
        questions.append(q)
        return next(answers, '')
    rc, again = _go(stub, sheet, yes=False, on_fail='next', interactive=True, ask=ask)
    assert again == first and rc == 0
    assert 'Found batch from' in questions[0] and '1 of 3 done. Resume? [Y/n]' in questions[0]
    assert _calls(root) == ['b', 'c']
    assert [r['status'] for r in _results(again)] == ['ok', 'ok', 'ok']
    assert os.path.isdir(os.path.join(again, 'b', 'attempt_1'))


def test_declining_resume_starts_a_new_batch(stub, monkeypatch):
    root, _ = stub
    _go(stub, 'app,mode\ndemo,"fail,ok"\n', on_fail='stop')
    import datetime as dt
    later = dt.datetime.now() + dt.timedelta(seconds=5)
    real = batch.new_batch_dir
    monkeypatch.setattr(batch, 'new_batch_dir', lambda r, s, now=None: real(r, s, later))
    answers = iter(['n', '', ''])
    rc, second = _go(stub, 'app,mode\ndemo,"fail,ok"\n', yes=False, interactive=True,
                     ask=lambda q: next(answers))
    assert len(os.listdir(batch.batches_root(str(root)))) == 2
    assert [r['status'] for r in _results(second)] == ['failed', 'ok']   # Enter = next


def test_a_finished_batch_is_not_offered(stub):
    root, _ = stub
    _go(stub, 'app\ndemo\n')
    assert batch.find_unfinished(str(root), 'day1.csv', ['row2']) is None


def test_answering_no_to_start_runs_nothing(stub):
    root, apps = stub
    p = _csv(root / 'day1.csv', 'app\ndemo\n')
    rc = batch.sheet_main(p, root=str(root), apps=apps, interactive=True, on_fail='next',
                          ask=lambda q: 'n', out=lambda m: None)
    assert rc == 1 and _calls(root) == []


def test_picking_a_sheet_from_batches(stub):
    root, apps = stub
    (root / 'batches').mkdir()
    _csv(root / 'batches' / 'a.csv', 'app\ndemo\n')
    _csv(root / 'batches' / '~$lock.xlsx', '')
    assert [os.path.basename(s) for s in batch.list_sheets(str(root))] == ['a.csv']
    answers = iter(['1', '', ''])
    rc = batch.sheet_main(None, root=str(root), apps=apps, interactive=True,
                          ask=lambda q: next(answers), out=lambda m: None)
    assert rc == 0 and _calls(root) == ['row2']


# --------------------------------------------------------------------------- #
# --record: one video of the whole batch
# --------------------------------------------------------------------------- #
def _recorder_args(bd):
    return json.load(open(os.path.join(bd, 'recorder_args.json')))


def test_record_starts_the_apps_recorder_beside_the_batch_and_gives_runs_its_args(stub):
    rc, bd = _go(stub, 'app,mode\nfilmed,"ok,ok"\n', record=True)
    assert rc == 0
    args = _recorder_args(bd)
    assert args[args.index('--batch-dir') + 1] == bd
    assert args[args.index('--pid') + 1] == str(os.getpid())
    assert args[args.index('--console-title') + 1] == 'FIXS batch [%s]' % os.path.basename(bd)
    console = open(os.path.join(bd, 'row2', 'console.log')).read()
    assert '--mode ok --views --layout b' in console
    for f in ('recorder_started', 'batch_done', 'recorder_done'):
        assert os.path.isfile(os.path.join(bd, f)), f
    log = open(os.path.join(bd, 'batch.log')).read()
    assert 'recording started' in log and 'recording finished' in log


def test_without_record_no_recorder_starts_and_runs_get_no_recorder_args(stub):
    rc, bd = _go(stub, 'app,mode\nfilmed,ok\n')
    assert rc == 0 and not os.path.exists(os.path.join(bd, 'recorder_args.json'))
    assert not os.path.exists(os.path.join(bd, 'batch_done'))
    assert '--views' not in open(os.path.join(bd, 'row2', 'console.log')).read()


def test_record_for_an_app_without_a_recorder_stops_at_the_plan(stub):
    root, apps = stub
    p = _csv(root / 'day1.csv', 'app\ndemo\n')
    lines = []
    rc = batch.sheet_main(p, root=str(root), apps=apps, interactive=False, yes=True,
                          record=True, out=lines.append)
    assert rc == 2 and _calls(root) == []
    assert any('demo declares no batch recorder' in ln for ln in lines)
    assert not os.path.isdir(batch.batches_root(str(root)))


def test_a_failed_batch_still_tells_the_recorder_it_is_done(stub):
    rc, bd = _go(stub, 'app,mode\nfilmed,"fail,ok"\n', record=True, on_fail='stop')
    assert rc == 1
    assert os.path.isfile(os.path.join(bd, 'batch_done'))
    assert os.path.isfile(os.path.join(bd, 'recorder_done'))


def test_an_interrupted_batch_still_tells_the_recorder_it_is_done(stub, monkeypatch):
    def interrupted(*a, **kw):
        raise KeyboardInterrupt
    monkeypatch.setattr(batch, '_sheet_run', interrupted)
    rc, bd = _go(stub, 'app,mode\nfilmed,ok\n', record=True)
    assert rc == 130
    assert os.path.isfile(os.path.join(bd, 'batch_done'))
    assert os.path.isfile(os.path.join(bd, 'recorder_done'))


def test_a_recorder_that_dies_does_not_hold_up_the_batch(stub, tmp_path):
    bd = str(tmp_path / 'b')
    os.makedirs(bd)
    dead = tmp_path / 'dead.py'
    dead.write_text('raise SystemExit(1)\n')
    lines = []
    proc = batch.start_recorder(str(dead), bd, log=lines.append, wait_s=30)
    assert proc.poll() is not None and 'not recording' in lines[-1]
    batch.stop_recorder(proc, bd, log=lines.append, wait_s=30)
    assert os.path.isfile(os.path.join(bd, 'batch_done')) and 'did not finish' in lines[-1]


# --------------------------------------------------------------------------- #
# run_cosim's side
# --------------------------------------------------------------------------- #
def test_run_cosim_takes_the_batch_options():
    p = run_cosim.build_parser()
    a = p.parse_args(['--sumo-gui', '--batch'])
    assert a.batch == '' and a.on_fail is None and not a.yes
    a = p.parse_args(['--batch', 'day1.xlsx', '--on-fail', 'retry', '--yes'])
    assert (a.batch, a.on_fail, a.yes, a.record) == ('day1.xlsx', 'retry', True, False)
    a = p.parse_args(['--sumo-gui', '--batch', '--record'])
    assert a.batch == '' and a.record


def test_the_rest_of_the_command_line_goes_to_every_run():
    p = run_cosim.build_parser()
    argv = ['--sumo-gui', '--batch', 'day1.xlsx', '--on-fail', 'stop', '--yes', '--slot', '2',
            '--app', 'demo', '--map=m', '--carla-headless', '--app-args', '--x 1', '--log']
    assert batch.strip_options(argv, p, batch.SHEET_OWNED) == [
        '--sumo-gui', '--slot', '2', '--carla-headless']
    assert batch.strip_options(['--batch', '--slot', '1'], p, batch.SHEET_OWNED) == ['--slot', '1']
    assert batch.strip_options(['--batch', '--record', '--slot', '1'], p,
                               batch.SHEET_OWNED) == ['--slot', '1']


def test_apps_json_batch_columns_are_read():
    app = app_catalog._normalize_app({'id': 'a', 'batch': {'columns': {
        'egoDepart': '--egoDepart', 'bad': 'noDash', 'n': 3}}})
    assert app['batch'] == {'columns': {'egoDepart': '--egoDepart'}}
    assert app_catalog._normalize_app({'id': 'b'})['batch'] == {'columns': {}}
    app = app_catalog._normalize_app({'id': 'c', 'batch': {'columns': {}, 'recorder': {
        'script': 'recording\\rec.py', 'run_args': ' --recordViews '}}})
    assert app['batch']['recorder'] == {'script': 'recording/rec.py', 'run_args': '--recordViews'}
    assert 'recorder' not in app_catalog._normalize_app(
        {'id': 'd', 'batch': {'columns': {}, 'recorder': 'rec.py'}})['batch']
