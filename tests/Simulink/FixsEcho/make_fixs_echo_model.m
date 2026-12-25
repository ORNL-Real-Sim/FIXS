function make_fixs_echo_model()
%MAKE_FIXS_ECHO_MODEL Regenerate fixs_echo.slx: the FIXS block with a vehicle model per ego closing the loop.
%   Three egos (config_multi.yaml): every vehicle port has one element per ego. Above FIXS, the
%   commands are split, each ego gets its own Test Vehicle (lag 0.3, 0.6, 1.0 s), and the answers joined.
%   speedCmd, ego and status are logged on their lines (out.logsout) for verify_fixs_echo.
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..', '..', '..', 'CommonLib', 'matlab'));
mdl = 'fixs_echo';
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', 'FixedStep', '0.01', 'StopTime', 'inf', ...
    'SignalLogging', 'on', 'SignalLoggingName', 'logsout', 'ReturnWorkspaceOutputs', 'on');

save_system(mdl, fullfile(here, [mdl '.slx']));   % so the config path resolves from here
load_system('FIXS');
add_block('FIXS/FIXS', [mdl '/FIXS'], 'Position', [240 120 500 300]);
set_param([mdl '/FIXS'], 'ConfigFile', 'config_multi.yaml', 'SampleTime', '0.01', 'InitialSpeed', '0');
fx = [mdl '/FIXS'];

% A different vehicle model per ego, above FIXS; the answers loop back over the top.
vehicleModels(mdl, {'ego', 'ego2', 'ego3'}, [0.3 0.6 1.0]);
routeAt(mdl, 'FIXS/1', 'split speedCmd/1', 560);
routeAt(mdl, 'FIXS/2', 'split accelCmd/1', 600);
loopBack(mdl, 'join speed/1', 'FIXS/1', 1160, -660, 200);
loopBack(mdl, 'join accel/1', 'FIXS/2', 1180, -680, 180);

% What we watch: each ego's speed in SUMO, and how many egos are in the network.
% ego is an array of buses, so one field of every ego comes out of a For Each subsystem.
fe = [mdl '/speed of each ego'];
add_block('simulink/Ports & Subsystems/For Each Subsystem', fe, 'Position', [600 0 720 30]);
set_param(fe, 'ContentPreviewEnabled', 'off');
delete_line(fe, 'In1/1', 'Out1/1');
delete_block([fe '/In1']);
delete_block([fe '/Out1']);
add_block('built-in/Inport', [fe '/ego'], 'Position', [40 50 70 64]);
add_block('simulink/Signal Routing/Bus Selector', [fe '/sel'], 'OutputSignals', 'speed', 'Position', [140 0 145 40], ...
    'ShowName', 'off');
alignTo([fe '/sel'], 'in', 1, outY([fe '/ego'], 1));
add_block('built-in/Outport', [fe '/speed'], 'Position', [220 0 250 14]);
alignTo([fe '/speed'], 'in', 1, outY([fe '/sel'], 1));
route(fe, 'ego/1', 'sel/1');
route(fe, 'sel/1', 'speed/1');
set_param([fe '/For Each'], 'InputPartition', {'on'}, 'InputPartitionDimension', {'1'}, 'InputPartitionWidth', {'1'}, ...
    'Position', [130 110 180 140]);
alignTo(fe, 'in', 1, outY(fx, 3));
route(mdl, 'FIXS/3', 'speed of each ego/1');
hs = get_param(fx, 'PortHandles');
add_block('simulink/Sinks/Scope', [mdl '/Speed'], 'Position', [960 0 990 30]);
alignTo([mdl '/Speed'], 'in', 1, outY(fe, 1));
route(mdl, 'speed of each ego/1', 'Speed/1');

add_block('built-in/Terminator', [mdl '/traffic'], 'Position', [600 0 620 20], 'ShowName', 'off');
alignTo([mdl '/traffic'], 'in', 1, outY(fx, 4));
route(mdl, 'FIXS/4', 'traffic/1');
add_block('simulink/Signal Routing/Bus Selector', [mdl '/statusSel'], 'OutputSignals', 'nEgoInNetwork', ...
    'Position', [600 0 605 30], 'ShowName', 'off');
alignTo([mdl '/statusSel'], 'in', 1, outY(fx, 5));
route(mdl, 'FIXS/5', 'statusSel/1');
add_block('simulink/Sinks/Scope', [mdl '/Egos in SUMO'], 'Position', [960 0 990 30]);
alignTo([mdl '/Egos in SUMO'], 'in', 1, outY([mdl '/statusSel'], 1));
route(mdl, 'statusSel/1', 'Egos in SUMO/1');

names = {'speedCmd', '', 'ego', '', 'status'};
for k = [1 3 5]
    set_param(hs.Outport(k), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', names{k});
end

add_block('built-in/Note', [mdl '/note'], 'Position', [240 340], ...
    'Text', sprintf(['Start SUMO + TrafficLayer with run_fixs_echo.bat, then press Run.\n' ...
    'Three egos: element k of every FIXS vehicle port is the k-th ego on the FIXS icon.\n' ...
    'Above FIXS: a Test Vehicle per ego, each with its own lag. Speed scope: each ego''s speed in SUMO.\n' ...
    'Double-click FIXS for its settings.']));
save_system(mdl, fullfile(here, [mdl '.slx']));
close_system(mdl, 0);
end

function vehicleModels(sys, ids, tau)
% Demux the commands, one Test Vehicle per ego (each its own lag), Mux the answers back.
n = numel(ids);
ds = [sys '/split speedCmd'];
add_block('simulink/Signal Routing/Demux', ds, 'Outputs', num2str(n), 'Position', [640 -200 - 120 * n 645 -200], ...
    'ShowName', 'off');
names = strcat('vehicle', {' '}, ids);
for k = 1:n
    add_block('FIXS/FIXS Test Vehicle', [sys '/' names{k}], 'Position', [800 0 940 70], ...
        'TimeConstant', num2str(tau(k)), 'SampleTime', '0.01');
    alignTo([sys '/' names{k}], 'in', 1, outY(ds, k));
end
da = [sys '/split accelCmd'];
add_block('simulink/Signal Routing/Demux', da, 'Outputs', num2str(n), 'Position', [640 -150 645 30], 'ShowName', 'off');
ms = [sys '/join speed'];
add_block('simulink/Signal Routing/Mux', ms, 'Inputs', num2str(n), 'Position', [1080 0 1085 120 * n], 'ShowName', 'off');
alignTo(ms, 'in', 1, outY([sys '/' names{1}], 1));
ma = [sys '/join accel'];
add_block('simulink/Signal Routing/Mux', ma, 'Inputs', num2str(n), 'Position', [1080 -150 1085 30], 'ShowName', 'off');
for k = 1:n
    route(sys, sprintf('split speedCmd/%d', k), [names{k} '/1']);
    routeAt(sys, sprintf('split accelCmd/%d', k), [names{k} '/2'], 680 + 20 * k);   % no two accel lines cross
    route(sys, [names{k} '/1'], sprintf('join speed/%d', k));
    routeAt(sys, [names{k} '/2'], sprintf('join accel/%d', k), 1060 - 20 * k);
end
end

function y = inY(b, k)
h = get_param(b, 'PortHandles');
p = get_param(h.Inport(k), 'Position');
y = p(2);
end

function routeAt(sys, src, dst, x)
% One vertical run at x.
[ps, pd] = ends(sys, src, dst);
add_line(sys, [ps; x ps(2); x pd(2); pd]);
end

function y = outY(b, k)
h = get_param(b, 'PortHandles');
p = get_param(h.Outport(k), 'Position');
y = p(2);
end

function alignTo(b, side, k, y)
for attempt = 1:4
    h = get_param(b, 'PortHandles');
    if strcmp(side, 'in'), p = get_param(h.Inport(k), 'Position'); else, p = get_param(h.Outport(k), 'Position'); end
    if p(2) == y, return; end
    set_param(b, 'Position', get_param(b, 'Position') + [0 1 0 1] * (y - p(2)));
end
end

function route(mdl, src, dst)
% Straight when level, else one vertical run halfway.
[ps, pd] = ends(mdl, src, dst);
if ps(2) == pd(2)
    add_line(mdl, [ps; pd]);
else
    x = round((ps(1) + pd(1)) / 2);
    add_line(mdl, [ps; x ps(2); x pd(2); pd]);
end
end

function loopBack(mdl, src, dst, xRight, yTop, xLeft)
% From an output on the right, over the top, down into an input on the left.
[ps, pd] = ends(mdl, src, dst);
add_line(mdl, [ps; xRight ps(2); xRight yTop; xLeft yTop; xLeft pd(2); pd]);
end

function [ps, pd] = ends(mdl, src, dst)
i = find(src == '/', 1, 'last'); j = find(dst == '/', 1, 'last');
hs = get_param([mdl '/' src(1:i - 1)], 'PortHandles');
hd = get_param([mdl '/' dst(1:j - 1)], 'PortHandles');
ps = get_param(hs.Outport(str2double(src(i + 1:end))), 'Position');
pd = get_param(hd.Inport(str2double(dst(j + 1:end))), 'Position');
end
