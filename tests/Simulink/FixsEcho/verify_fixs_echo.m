function ok = verify_fixs_echo(scenario, stopTime, generatedCode)
%VERIFY_FIXS_ECHO Headless closed loop: SUMO + TrafficLayer + fixs_echo.slx, then check the logs.
%   verify_fixs_echo('ego')      one ego, Max vehicles auto (= 1)
%   verify_fixs_echo('traffic')  background traffic, 150 m radius, Max vehicles 40
%   verify_fixs_echo('pose')     the model sends the ego pose; TrafficLayer places the SUMO ego there
%   TrafficLayer: %FIXS_TRAFFICLAYER%, else <repo>\TrafficLayer\x64\Release\TrafficLayer.exe.
%   Its SUMO runtime: %FIXS_LIBSUMO_BIN%, else <repo>\CommonLib\libsumo\bin.
if nargin < 1, scenario = 'ego'; end
if nargin < 2, stopTime = 40; end
if nargin < 3, generatedCode = false; end   % true: System objects run as generated C, as on dSPACE
here = fileparts(mfilename('fullpath'));
repo = fullfile(here, '..', '..', '..');
echoDir = fullfile(repo, 'tests', 'Python', 'SimpleEchoClient');
addpath(fullfile(repo, 'CommonLib', 'matlab'));

source = 'First-order lag of the command';
holdSpeed = 0;
switch scenario
    case 'ego'
        cfg = 'config.yaml'; sumocfg = 'simple_loop.sumocfg'; maxVeh = 'auto';
    case 'hold'   % the model's own speed (5 m/s) must override what SUMO wants
        cfg = 'config.yaml'; sumocfg = 'simple_loop.sumocfg'; maxVeh = 'auto';
        source = 'Input ports (vehicle model)'; holdSpeed = 5;
    case 'traffic'
        cfg = 'config_traffic.yaml'; sumocfg = 'simple_loop_traffic.sumocfg'; maxVeh = '40';
    case 'overflow'   % fewer rows than vehicles: the extra ones are dropped and counted, nothing stalls
        cfg = 'config_traffic.yaml'; sumocfg = 'simple_loop_traffic.sumocfg'; maxVeh = '5';
    case 'pose'   % 8 m/s along the bottom edge (y = 0, heading 90 = east), from x = 20
        cfg = 'config_pose.yaml'; sumocfg = 'simple_loop.sumocfg'; maxVeh = 'auto';
        source = 'Input ports (vehicle model)'; holdSpeed = 8;
    otherwise
        error('scenario must be ego, hold, traffic, overflow or pose');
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
        fullfile(echoDir, sumocfg)), echoDir, '', fullfile(logDir, 'sumo.log'));
    pause(2);
    procs{end + 1} = launch(tl, sprintf('-f "%s"', fullfile(here, cfg)), here, libsumo, ...
        fullfile(logDir, 'trafficlayer.log'));
    pause(3);
    mdl = 'fixs_echo';
    load_system(fullfile(here, [mdl '.slx']));
    set_param([mdl '/FIXS'], 'ConfigFile', cfg, 'MaxVehicles', maxVeh, 'EgoSpeedSource', source);
    set_param([mdl '/noVehicleSpeed'], 'Value', num2str(holdSpeed));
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

frames = sum(out.trafficTime.Data(2:end) ~= out.trafficTime.Data(1:end - 1));
inNet = out.egoInNetwork.Data;
egoSpeed = out.egoSpeed.Data;
nVeh = out.nVeh.Data;
fprintf('\n[%s] %g s simulated: %d traffic steps received, ego in network %.0f%% of the time\n', ...
    scenario, stopTime, frames, 100 * mean(inNet));
fprintf('    ego speed in SUMO: max %.2f m/s, final %.2f m/s; speed command final %.2f m/s\n', ...
    max(egoSpeed), egoSpeed(end), out.speedCmd.Data(end));
fprintf('    vehicles per step: max %d; dropped %d; last traffic time %.1f s\n', ...
    max(nVeh), out.nDropped.Data(end), out.trafficTime.Data(end));

checks = {
    'traffic steps keep arriving (>= 90% of stopTime / 0.1)', frames >= 0.9 * stopTime / 0.1
    'ego is in the network at the end', inNet(end) == 1};
if strcmp(scenario, 'overflow')
    checks(end + 1, :) = {'vehicles beyond Max vehicles are counted as dropped', out.nDropped.Data(end) > 0};
    checks(end + 1, :) = {'the traffic output never exceeds its 5 rows', max(nVeh) == 5};
else
    checks(end + 1, :) = {'no vehicles dropped', out.nDropped.Data(end) == 0};
end
switch scenario
    case 'ego'
        checks(end + 1, :) = {'SUMO ego speed follows the lagged command (ends above 5 m/s)', egoSpeed(end) > 5};
        checks(end + 1, :) = {'exactly one vehicle per step', max(nVeh) == 1};
    case 'hold'
        % TrafficLayer applies the speed with setPreviousSpeed, so SUMO adds one step of its own
        % acceleration on top (accel 2.6 m/s^2 x 0.1 s for this vType).
        checks(end + 1, :) = {'SUMO ego held at the model''s 5 m/s (+ one SUMO step of acceleration)', ...
            egoSpeed(end) >= 5 - 1e-3 && egoSpeed(end) <= 5.27};
    case 'traffic'
        checks(end + 1, :) = {'SUMO ego speed follows the lagged command (ends above 2 m/s)', egoSpeed(end) > 2};
        checks(end + 1, :) = {'several vehicles within 150 m', max(nVeh) > 1};
    case 'pose'
        k = find(out.egoInNetwork.Data == 1 & out.posX.Data > 30 & out.posX.Data < 170);
        sent = 20 + 8 * out.posX.Time(k);
        err = abs(out.posX.Data(k) - sent);
        fprintf('    SUMO ego x: %.1f -> %.1f m; |x - sent| max %.2f m; |y| max %.2f m\n', ...
            out.posX.Data(k(1)), out.posX.Data(k(end)), max(err), max(abs(out.posY.Data(k))));
        checks(end + 1, :) = {'SUMO ego reached x = 150 along the bottom edge', max(out.posX.Data) > 150};
        checks(end + 1, :) = {'SUMO ego x follows the sent pose (within 3 exchanges at 8 m/s)', ~isempty(k) && max(err) <= 8 * 0.3};
        checks(end + 1, :) = {'SUMO ego stays on the lane (|y| < 0.5 m)', ~isempty(k) && max(abs(out.posY.Data(k))) < 0.5};
end
ok = true;
for k = 1:size(checks, 1)
    fprintf('    %s  %s\n', ternary(checks{k, 2}, 'PASS', 'FAIL'), checks{k, 1});
    ok = ok && checks{k, 2};
end
end

function addPoseSource(mdl)
% pose = [20 + 8 t; 0; 0; 90], and log the ego position SUMO reports back.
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
add_block('simulink/Signal Routing/Bus Selector', [mdl '/posSel'], 'OutputSignals', 'positionX,positionY', ...
    'Position', [560 420 565 460]);
add_line(mdl, 'FIXS/3', 'posSel/1');
add_block('simulink/Sinks/To Workspace', [mdl '/log_posX'], 'VariableName', 'posX', 'SaveFormat', 'Timeseries', ...
    'Position', [640 420 700 440]);
add_block('simulink/Sinks/To Workspace', [mdl '/log_posY'], 'VariableName', 'posY', 'SaveFormat', 'Timeseries', ...
    'Position', [640 460 700 480]);
add_line(mdl, 'posSel/1', 'log_posX/1');
add_line(mdl, 'posSel/2', 'log_posY/1');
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
