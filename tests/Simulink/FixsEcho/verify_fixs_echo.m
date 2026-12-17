function ok = verify_fixs_echo(scenario, stopTime, generatedCode)
%VERIFY_FIXS_ECHO Headless closed loop: SUMO + TrafficLayer + fixs_echo.slx, then check the logs.
%   verify_fixs_echo('multi')    three egos (the model's own config), one element per ego on every port
%   verify_fixs_echo('ego')      one ego, Max vehicles auto (= 1)
%   verify_fixs_echo('traffic')  background traffic, 150 m radius, Max vehicles 40
%   verify_fixs_echo('pose')     the model sends the ego pose; TrafficLayer places the SUMO ego there
%   TrafficLayer: %FIXS_TRAFFICLAYER%, else <repo>\TrafficLayer\x64\Release\TrafficLayer.exe.
%   Its SUMO runtime: %FIXS_LIBSUMO_BIN%, else <repo>\CommonLib\libsumo\bin.
if nargin < 1, scenario = 'multi'; end
if nargin < 2, stopTime = 40; end
if nargin < 3, generatedCode = false; end   % true: System objects run as generated C, as on dSPACE
here = fileparts(mfilename('fullpath'));
repo = fullfile(here, '..', '..', '..');
echoDir = fullfile(repo, 'tests', 'Python', 'SimpleEchoClient');
addpath(fullfile(repo, 'CommonLib', 'matlab'));

holdSpeed = [];   % empty: the Test Vehicle answers; else this speed, held
sumoDir = echoDir;
switch scenario
    case 'multi'
        cfg = 'config_multi.yaml'; sumocfg = 'multi_ego.sumocfg'; maxVeh = 'auto';
        sumoDir = here;
    case 'ego'
        cfg = 'config.yaml'; sumocfg = 'simple_loop.sumocfg'; maxVeh = 'auto';
    case 'hold'   % the model's own speed (5 m/s) must override what SUMO wants
        cfg = 'config.yaml'; sumocfg = 'simple_loop.sumocfg'; maxVeh = 'auto';
        holdSpeed = 5;
    case 'traffic'
        cfg = 'config_traffic.yaml'; sumocfg = 'simple_loop_traffic.sumocfg'; maxVeh = '40';
    case 'overflow'   % fewer rows than vehicles: the extra ones are dropped and counted, nothing stalls
        cfg = 'config_traffic.yaml'; sumocfg = 'simple_loop_traffic.sumocfg'; maxVeh = '5';
    case 'pose'   % 8 m/s along the bottom edge (y = 0, heading 90 = east), from x = 20
        cfg = 'config_pose.yaml'; sumocfg = 'simple_loop.sumocfg'; maxVeh = 'auto';
        holdSpeed = 8;
    otherwise
        error('scenario must be multi, ego, hold, traffic, overflow or pose');
end
tl = envOr('FIXS_TRAFFICLAYER', fullfile(repo, 'TrafficLayer', 'x64', 'Release', 'TrafficLayer.exe'));
libsumo = envOr('FIXS_LIBSUMO_BIN', fullfile(repo, 'CommonLib', 'libsumo', 'bin'));
sumo = fullfile(getenv('SUMO_HOME'), 'bin', 'sumo.exe');

logDir = fullfile(tempdir, 'fixs_echo');
if ~isfolder(logDir), mkdir(logDir); end
fprintf('SUMO and TrafficLayer output: %s\n', logDir);
procs = {};
try
    procs{end + 1} = launch(sumo, sprintf('-c "%s" --remote-port 1337 --step-length 0.1 --num-clients 1', ...
        fullfile(sumoDir, sumocfg)), sumoDir, '', fullfile(logDir, 'sumo.log'));
    pause(2);
    procs{end + 1} = launch(tl, sprintf('-f "%s"', fullfile(here, cfg)), here, libsumo, ...
        fullfile(logDir, 'trafficlayer.log'));
    pause(3);
    mdl = 'fixs_echo';
    load_system(fullfile(here, [mdl '.slx']));
    set_param([mdl '/FIXS'], 'ConfigFile', cfg, 'MaxVehicles', maxVeh);
    if ~strcmp(scenario, 'multi')
        oneVehicle(mdl);
    end
    if ~isempty(holdSpeed)
        holdVehicle(mdl, holdSpeed);
    end
    if strcmp(scenario, 'pose')
        addPoseSource(mdl);
    end
    if generatedCode
        set_param([mdl '/FIXS'], 'LinkStatus', 'inactive');
        set_param(mdl, 'DataDictionary', 'FIXS.sldd');
        for b = {'Depack', 'SpeedCommand', 'StepTrigger', 'Pack'}
            set_param([mdl '/FIXS/Core/' b{1}], 'SimulateUsing', 'Code generation');
        end
    end
    out = sim(mdl, 'StopTime', num2str(stopTime));
    close_system(mdl, 0);
catch e
    stopAll(procs);
    rethrow(e);
end
stopAll(procs);

% Logged on the model's lines: speedCmd, and the ego (one bus per ego) and status buses.
cmd = out.logsout.getElement('speedCmd').Values;
ego = out.logsout.getElement('ego').Values;
st = out.logsout.getElement('status').Values;
nEgo = numel(ego);
frames = sum(st.trafficTime.Data(2:end) ~= st.trafficTime.Data(1:end - 1));
inNet = st.nEgoInNetwork.Data == nEgo;
egoSpeed = ego(1).speed.Data;
finalSpeeds = arrayfun(@(e) e.speed.Data(end), ego)';
nVeh = st.nVeh.Data;
fprintf('\n[%s] %g s simulated: %d traffic steps received, all %d ego(s) in network %.0f%% of the time\n', ...
    scenario, stopTime, frames, nEgo, 100 * mean(inNet));
fprintf('    ego speeds in SUMO, final: %s m/s; speed commands, final: %s m/s\n', ...
    mat2str(finalSpeeds, 3), mat2str(double(lastSample(cmd)), 3));
fprintf('    vehicles per step: max %d; dropped %d; last traffic time %.1f s\n', ...
    max(nVeh), st.nDropped.Data(end), st.trafficTime.Data(end));

checks = {
    'traffic steps keep arriving (>= 90% of stopTime / 0.1)', frames >= 0.9 * stopTime / 0.1
    'every ego is in the network at the end', inNet(end)};
if strcmp(scenario, 'overflow')
    checks(end + 1, :) = {'vehicles beyond Max vehicles are counted as dropped', st.nDropped.Data(end) > 0};
    checks(end + 1, :) = {'the traffic output never exceeds its 5 rows', max(nVeh) == 5};
else
    checks(end + 1, :) = {'no vehicles dropped', st.nDropped.Data(end) == 0};
end
switch scenario
    case 'multi'
        names = arrayfun(@(e) char(lastSample(e.id, e.idLength.Data(end))), ego, 'UniformOutput', false)';
        fprintf('    ego order on the ports: %s\n', strjoin(names, ', '));
        checks(end + 1, :) = {'the ports carry ego, ego2, ego3 in the config''s order', isequal(names, {'ego', 'ego2', 'ego3'})};
        checks(end + 1, :) = {'every SUMO ego reaches cruise (all end above 10 m/s)', all(finalSpeeds > 10)};
        % Speed gained from 1 s to 3 s: each ego should accelerate as its own vType allows.
        slope = arrayfun(@(e) (speedAt(e, 3) - speedAt(e, 1)) / 2, ego)';
        fprintf('    ego accelerations in SUMO, 1-3 s: %s m/s^2 (vTypes 2.6, 2.0, 1.5)\n', mat2str(slope, 3));
        checks(end + 1, :) = {'each ego accelerates as its vType plans, within 10% (vehicle lags 0.3, 0.6, 1.0 s)', ...
            all(abs(slope ./ [2.6 2.0 1.5] - 1) < 0.1)};
        checks(end + 1, :) = {'exactly three vehicles per step', max(nVeh) == 3};
    case 'ego'
        checks(end + 1, :) = {'SUMO ego reaches cruise with the Test Vehicle (ends above 10 m/s)', egoSpeed(end) > 10};
        checks(end + 1, :) = {'exactly one vehicle per step', max(nVeh) == 1};
    case 'hold'
        % TrafficLayer applies the speed with setPreviousSpeed, so SUMO adds one step of its own
        % acceleration on top (accel 2.6 m/s^2 x 0.1 s for this vType).
        checks(end + 1, :) = {'SUMO ego held at the model''s 5 m/s (+ one SUMO step of acceleration)', ...
            egoSpeed(end) >= 5 - 1e-3 && egoSpeed(end) <= 5.27};
    case 'traffic'
        checks(end + 1, :) = {'SUMO ego speed follows the Test Vehicle''s lagged speed (ends above 2 m/s)', egoSpeed(end) > 2};
        checks(end + 1, :) = {'several vehicles within 150 m', max(nVeh) > 1};
    case 'pose'
        x = double(ego.positionX.Data(:));
        y = double(ego.positionY.Data(:));
        k = find(inNet(:) == 1 & x > 30 & x < 170);
        sent = 20 + 8 * ego.positionX.Time(k);
        err = abs(x(k) - sent);
        fprintf('    SUMO ego x: %.1f -> %.1f m; |x - sent| max %.2f m; |y| max %.2f m\n', ...
            x(k(1)), x(k(end)), max(err), max(abs(y(k))));
        checks(end + 1, :) = {'SUMO ego reached x = 150 along the bottom edge', max(x) > 150};
        checks(end + 1, :) = {'SUMO ego x follows the sent pose (within 3 exchanges at 8 m/s)', ~isempty(k) && max(err) <= 8 * 0.3};
        checks(end + 1, :) = {'SUMO ego stays on the lane (|y| < 0.5 m)', ~isempty(k) && max(abs(y(k))) < 0.5};
end
ok = true;
for k = 1:size(checks, 1)
    fprintf('    %s  %s\n', ternary(checks{k, 2}, 'PASS', 'FAIL'), checks{k, 1});
    ok = ok && checks{k, 2};
end
end

function oneVehicle(mdl)
% One ego: a single Test Vehicle (lag 0.5 s) in place of the three per-ego models.
blocks = strcat(mdl, '/', {'split speedCmd', 'split accelCmd', 'join speed', 'join accel', ...
    'vehicle ego', 'vehicle ego2', 'vehicle ego3'});
for b = blocks
    h = get_param(b{1}, 'LineHandles');
    h = [h.Inport h.Outport];
    delete_line(h(h ~= -1 & ishandle(h)));
end
pos = get_param(blocks{5}, 'Position');
cellfun(@delete_block, blocks);
add_block('FIXS/FIXS Test Vehicle', [mdl '/Test Vehicle'], 'Position', pos, 'TimeConstant', '0.5', 'SampleTime', '0.01');
for k = 1:2
    add_line(mdl, sprintf('FIXS/%d', k), sprintf('Test Vehicle/%d', k), 'autorouting', 'on');
    add_line(mdl, sprintf('Test Vehicle/%d', k), sprintf('FIXS/%d', k), 'autorouting', 'on');
end
end

function holdVehicle(mdl, speed)
% Send a constant speed and zero acceleration instead of the Test Vehicle's answer.
for k = 1:2
    delete_line(mdl, sprintf('Test Vehicle/%d', k), sprintf('FIXS/%d', k));
end
add_block('simulink/Sources/Constant', [mdl '/holdSpeed'], 'Value', num2str(speed), 'Position', [100 110 140 130]);
add_block('simulink/Sources/Constant', [mdl '/holdAccel'], 'Value', '0', 'Position', [100 200 140 220]);
add_line(mdl, 'holdSpeed/1', 'FIXS/1');
add_line(mdl, 'holdAccel/1', 'FIXS/2');
end

function addPoseSource(mdl)
% pose = [20 + 8 t; 0; 0; 90] into the FIXS block's third input.
set_param([mdl '/FIXS'], 'PoseInput', 'on');
add_block('simulink/Sources/Clock', [mdl '/poseClock'], 'Position', [20 330 40 350]);
add_block('simulink/User-Defined Functions/Fcn', [mdl '/poseX'], 'Expr', '20 + 8*u', 'Position', [70 325 130 355]);
add_block('simulink/Discontinuities/Saturation', [mdl '/poseEnd'], 'UpperLimit', '180', 'LowerLimit', '0', ...
    'Position', [100 330 120 350]);
add_block('simulink/Sources/Constant', [mdl '/poseRest'], 'Value', '[0; 0; 90]', 'Position', [70 375 130 395]);
add_block('simulink/Signal Routing/Mux', [mdl '/poseMux'], 'Inputs', '[1 3]', 'Position', [160 320 165 400]);
add_line(mdl, 'poseClock/1', 'poseX/1');
add_line(mdl, 'poseX/1', 'poseEnd/1');
add_line(mdl, 'poseEnd/1', 'poseMux/1');
add_line(mdl, 'poseRest/1', 'poseMux/2');
add_line(mdl, 'poseMux/1', 'FIXS/3');
end

function v = envOr(name, default)
v = getenv(name);
if isempty(v), v = default; end
end

function pid = launch(exe, args, cwd, extraPath, logFile)
% Through cmd so the output goes to a log file, not to MATLAB's console.
psi = System.Diagnostics.ProcessStartInfo('cmd.exe', sprintf('/c ""%s" %s > "%s" 2>&1"', exe, args, logFile));
psi.WorkingDirectory = cwd;
psi.UseShellExecute = false;
psi.CreateNoWindow = true;
if ~isempty(extraPath)
    old = char(psi.EnvironmentVariables.Item('PATH'));
    psi.EnvironmentVariables.Remove('PATH');
    psi.EnvironmentVariables.Add('PATH', [extraPath ';' old]);
end
p = System.Diagnostics.Process.Start(psi);
pid = double(p.Id);
end

function stopAll(pids)
for k = numel(pids):-1:1
    system(sprintf('taskkill /F /T /PID %d >NUL 2>&1', pids{k}));
end
end

function s = ternary(c, a, b)
if c, s = a; else, s = b; end
end

function v = speedAt(e, t)
% An ego's SUMO speed at the first logged sample at or after t.
v = double(e.speed.Data(find(e.speed.Time >= t, 1)));
end

function x = lastSample(ts, n)
% The last logged value as a row, whatever way the timeseries stacks it; first n elements if given.
x = getdatasamples(ts, ts.Length);
x = x(:)';
if nargin > 1, x = x(1:n); end
end
