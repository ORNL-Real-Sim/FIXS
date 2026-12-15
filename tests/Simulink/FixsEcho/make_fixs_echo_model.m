function make_fixs_echo_model()
%MAKE_FIXS_ECHO_MODEL Regenerate fixs_echo.slx: the FIXS block alone, closing the loop with its lag.
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..', '..', '..', 'CommonLib', 'matlab'));
mdl = 'fixs_echo';
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);
set_param(mdl, 'Solver', 'ode3', 'FixedStep', '0.01', 'StopTime', 'inf', ...
    'SignalLogging', 'off', 'ReturnWorkspaceOutputs', 'on', ...
    'PreLoadFcn', ['% Test fixture only: put the FIXS block on the path from this checkout.' newline ...
    'addpath(fullfile(fileparts(get_param(bdroot, ''FileName'')), ''..'', ''..'', ''..'', ''CommonLib'', ''matlab''));']);

load_system('FIXS');
add_block('FIXS/FIXS', [mdl '/FIXS'], 'Position', [220 80 480 260]);
set_param([mdl '/FIXS'], 'ConfigFile', 'config.yaml', 'SampleTime', '0.01', ...
    'EgoSpeedSource', 'First-order lag of the command', 'LagTimeConstant', '0.5', 'InitialSpeed', '0');

add_block('simulink/Sources/Constant', [mdl '/noVehicleSpeed'], 'Value', '0', 'Position', [100 115 130 135]);
add_block('simulink/Sources/Constant', [mdl '/noVehicleAccel'], 'Value', '0', 'Position', [100 195 130 215]);
add_line(mdl, 'noVehicleSpeed/1', 'FIXS/1');
add_line(mdl, 'noVehicleAccel/1', 'FIXS/2');

add_block('simulink/Signal Routing/Bus Selector', [mdl '/egoSel'], 'OutputSignals', 'speed,speedDesired', ...
    'Position', [560 150 565 190]);
add_block('simulink/Signal Routing/Bus Selector', [mdl '/statusSel'], ...
    'OutputSignals', 'nVeh,egoInNetwork,trafficTime,nDropped', 'Position', [560 290 565 370]);
add_block('simulink/Signal Routing/Mux', [mdl '/speeds'], 'Inputs', '3', 'Position', [660 70 665 150]);
add_block('simulink/Sinks/Scope', [mdl '/Speed'], 'Position', [740 95 770 125], 'NumInputPorts', '1');
add_block('simulink/Sinks/Scope', [mdl '/Vehicles'], 'Position', [740 300 770 330]);
add_block('built-in/Terminator', [mdl '/accelCmd'], 'Position', [540 115 560 135]);
add_block('built-in/Terminator', [mdl '/traffic'], 'Position', [540 225 560 245]);

log = {'speedCmd', 'egoSpeed', 'egoSpeedDesired', 'nVeh', 'egoInNetwork', 'trafficTime', 'nDropped'};
for k = 1:numel(log)
    add_block('simulink/Sinks/To Workspace', [mdl '/log_' log{k}], 'VariableName', log{k}, ...
        'SaveFormat', 'Timeseries', 'Position', [860 20+50*k 920 40+50*k]);
end

add_line(mdl, 'FIXS/1', 'speeds/1', 'autorouting', 'on');
add_line(mdl, 'FIXS/1', 'log_speedCmd/1', 'autorouting', 'on');
add_line(mdl, 'FIXS/2', 'accelCmd/1', 'autorouting', 'on');
add_line(mdl, 'FIXS/3', 'egoSel/1', 'autorouting', 'on');
add_line(mdl, 'FIXS/4', 'traffic/1', 'autorouting', 'on');
add_line(mdl, 'FIXS/5', 'statusSel/1', 'autorouting', 'on');
add_line(mdl, 'egoSel/1', 'speeds/2', 'autorouting', 'on');
add_line(mdl, 'egoSel/2', 'speeds/3', 'autorouting', 'on');
add_line(mdl, 'egoSel/1', 'log_egoSpeed/1', 'autorouting', 'on');
add_line(mdl, 'egoSel/2', 'log_egoSpeedDesired/1', 'autorouting', 'on');
add_line(mdl, 'speeds/1', 'Speed/1', 'autorouting', 'on');
add_line(mdl, 'statusSel/1', 'Vehicles/1', 'autorouting', 'on');
add_line(mdl, 'statusSel/1', 'log_nVeh/1', 'autorouting', 'on');
add_line(mdl, 'statusSel/2', 'log_egoInNetwork/1', 'autorouting', 'on');
add_line(mdl, 'statusSel/3', 'log_trafficTime/1', 'autorouting', 'on');
add_line(mdl, 'statusSel/4', 'log_nDropped/1', 'autorouting', 'on');

add_block('built-in/Note', [mdl '/note'], 'Position', [100 300], ...
    'Text', sprintf(['Start SUMO + TrafficLayer with run_fixs_echo.bat, then press Run.\n' ...
    'Speed scope: command from SUMO, ego speed in SUMO, SUMO''s desired speed.\n' ...
    'Double-click FIXS for its settings.']));
save_system(mdl, fullfile(here, [mdl '.slx']));
close_system(mdl, 0);
end
