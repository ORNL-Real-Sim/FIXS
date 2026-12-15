function buildFixsLibrary()
%BUILDFIXSLIBRARY Regenerate FIXS.slx (the FIXS block) and FIXS.sldd (its bus types).
%   Run from any folder. The dSPACE transport is copied from CommonLib/RealSimTemplate_dSPACE.slx,
%   so building needs the dSPACE RTI installed; using the library does not.
here = fileparts(mfilename('fullpath'));
root = fileparts(here);                       % CommonLib/matlab
addpath(root);
lib = 'FIXS';
libFile = fullfile(root, [lib '.slx']);
ddFile = fullfile(root, [lib '.sldd']);

if bdIsLoaded(lib), close_system(lib, 0); end
Simulink.data.dictionary.closeAll('-discard');
if isfile(libFile), delete(libFile); end
if isfile(ddFile), delete(ddFile); end

writeDictionary(ddFile);

new_system(lib, 'Library');
set_param(lib, 'DataDictionary', [lib '.sldd'], 'EnableLBRepository', 'on');
blk = [lib '/FIXS'];
add_block('built-in/SubSystem', blk, 'Position', [100 100 360 260], ...
    'BackgroundColor', '[0.82 0.90 1.0]', 'ForegroundColor', 'black');

buildContents(blk, root);
addMask(blk);

set_param(lib, 'LockLinksToLibrary', 'on');
save_system(lib, libFile);
close_system(lib, 0);
Simulink.data.dictionary.closeAll('-discard');
fprintf('Built %s and %s\n', libFile, ddFile);
end

%% ---- bus types -----------------------------------------------------------
function writeDictionary(ddFile)
dd = Simulink.data.dictionary.create(ddFile);
sec = getSection(dd, 'Design Data');

v = fixs.internal.emptyVehicle();
names = fieldnames(v);
els = Simulink.BusElement.empty;
for k = 1:numel(names)
    e = Simulink.BusElement;
    e.Name = names{k};
    x = v.(names{k});
    e.DataType = class(x);
    e.Dimensions = numel(x);
    els(end + 1) = e; %#ok<AGROW>
end
veh = Simulink.Bus;
veh.Elements = els;
veh.Description = 'One FIXS vehicle record (fields of SimulationSetup.VehicleMessageField; others stay 0).';
addEntry(sec, 'FixsVehBus', veh);

st = Simulink.Bus;
statusNames = {'connected', 'connectionState', 'simState', 'trafficTime', 'nVeh', ...
    'egoInNetwork', 'newData', 'nDropped'};
els = Simulink.BusElement.empty;
for k = 1:numel(statusNames)
    e = Simulink.BusElement;
    e.Name = statusNames{k};
    els(end + 1) = e; %#ok<AGROW>
end
st.Elements = els;
st.Description = 'FIXS connection status: traffic time, vehicles this step, ego presence, dropped vehicles.';
addEntry(sec, 'FixsStatusBus', st);
saveChanges(dd);
close(dd);
end

%% ---- block contents --------------------------------------------------------
function buildContents(blk, root)
% Ports of the block the user sees.
add_block('built-in/Inport', [blk '/speed'], 'Position', [30 103 60 117]);
add_block('built-in/Inport', [blk '/accel'], 'Position', [30 153 60 167]);
% An Inport when "Pose input port" is on; maskInit swaps it.
add_block('simulink/Sources/Constant', [blk '/pose'], 'Value', 'zeros(4,1)', 'Position', [30 300 60 316]);
outs = {'speedCmd', 'accelCmd', 'ego', 'traffic', 'status'};
for k = 1:numel(outs)
    add_block('built-in/Outport', [blk '/' outs{k}], 'Position', [700 40+60*k 730 54+60*k]);
end

% Where the speed and acceleration sent to TrafficLayer come from.
src = [blk '/EgoSpeedSource'];
addVariant(src, [150 80 300 200], {'speedIn', 'accelIn', 'speedCmd', 'accelCmd'}, {'speedActual', 'accelActual'});
choice = addChoice(src, 'Input', 'FixsEgoSource==1');
add_line(choice, 'speedIn/1', 'speedActual/1');
add_line(choice, 'accelIn/1', 'accelActual/1');
terminate(choice, {'speedCmd', 'accelCmd'});
choice = addChoice(src, 'Ideal', 'FixsEgoSource==2');
add_line(choice, 'speedCmd/1', 'speedActual/1');
add_line(choice, 'accelCmd/1', 'accelActual/1');
terminate(choice, {'speedIn', 'accelIn'});
choice = addChoice(src, 'Lag', 'FixsEgoSource==3');
add_block('simulink/Continuous/Transfer Fcn', [choice '/Lag'], 'Numerator', '1', ...
    'Denominator', '[p.LagTimeConstant 1]', 'Position', [200 40 280 80]);
add_line(choice, 'speedCmd/1', 'Lag/1');
add_line(choice, 'Lag/1', 'speedActual/1');
add_line(choice, 'accelCmd/1', 'accelActual/1');
terminate(choice, {'speedIn', 'accelIn'});

% The exchange with TrafficLayer, at the block's own discrete rate.
core = [blk '/Core'];
add_block('built-in/SubSystem', core, 'Position', [400 60 560 360], ...
    'TreatAsAtomicUnit', 'on', 'SystemSampleTime', 'p.SampleTime');
buildCore(core, root);
Simulink.BlockDiagram.arrangeSystem(core);

add_line(blk, 'speed/1', 'EgoSpeedSource/1');
add_line(blk, 'accel/1', 'EgoSpeedSource/2');
add_line(blk, 'EgoSpeedSource/1', 'Core/1', 'autorouting', 'on');
add_line(blk, 'EgoSpeedSource/2', 'Core/2', 'autorouting', 'on');
add_line(blk, 'pose/1', 'Core/3', 'autorouting', 'on');
add_line(blk, 'Core/1', 'EgoSpeedSource/3', 'autorouting', 'on');
add_line(blk, 'Core/2', 'EgoSpeedSource/4', 'autorouting', 'on');
for k = 1:numel(outs)
    add_line(blk, sprintf('Core/%d', k), [outs{k} '/1'], 'autorouting', 'on');
end
end

function buildCore(core, root)
add_block('built-in/Inport', [core '/speedActual'], 'Position', [20 400 50 414]);
add_block('built-in/Inport', [core '/accelActual'], 'Position', [20 450 50 464]);
% One step of delay on what comes back from the vehicle, so no algebraic loop forms.
add_block('simulink/Discrete/Unit Delay', [core '/MemSpeed'], 'SampleTime', 'p.SampleTime', 'Position', [90 395 120 419]);
add_block('simulink/Discrete/Unit Delay', [core '/MemAccel'], 'SampleTime', 'p.SampleTime', 'Position', [90 445 120 469]);
add_line(core, 'speedActual/1', 'MemSpeed/1');
add_line(core, 'accelActual/1', 'MemAccel/1');
add_block('built-in/Inport', [core '/poseActual'], 'Position', [20 500 50 514]);
add_block('simulink/Discrete/Unit Delay', [core '/MemPose'], 'SampleTime', 'p.SampleTime', 'Position', [90 495 120 519]);
add_line(core, 'poseActual/1', 'MemPose/1');

add_block('simulink/Sources/Digital Clock', [core '/Clock'], 'SampleTime', 'p.SampleTime', 'Position', [20 40 60 60]);
add_block('simulink/Sources/Constant', [core '/StepSize'], 'Value', 'p.StepSize', 'Position', [20 90 60 110]);

tr = [core '/Transport'];
addVariant(tr, [150 30 320 220], {'t', 'dt', 'txBytes', 'txN', 'sendTrigger'}, {'rxBytes', 'rxN', 'connState', 'dropped'});
addHostTransport(addChoice(tr, 'Host', 'FixsTransport==1'));
addDspaceTransport(addChoice(tr, 'dSPACE', 'FixsTransport==2'), root);

add_block('simulink/User-Defined Functions/MATLAB System', [core '/Depack'], 'System', 'fixs.Depack', ...
    'Position', [400 40 520 200]);
set_param([core '/Depack'], 'FieldMask', 'p.FieldMask', 'MaxVehicles', 'p.MaxVehicles', ...
    'EgoId', 'p.EgoId', 'EgoIdLength', 'p.EgoIdLength', 'Capacity', 'p.Capacity', ...
    'SimulateUsing', 'Interpreted execution');

add_block('simulink/Signal Routing/Bus Selector', [core '/EgoSpeedDesired'], 'OutputSignals', 'speedDesired', ...
    'Position', [600 230 605 270]);
add_block('simulink/Signal Routing/Bus Selector', [core '/TrafficTime'], 'OutputSignals', 'trafficTime', ...
    'Position', [600 330 605 370]);

add_block('simulink/User-Defined Functions/MATLAB System', [core '/SpeedCommand'], 'System', 'fixs.SpeedCommand', ...
    'Position', [700 220 820 340]);
set_param([core '/SpeedCommand'], 'Mode', 'p.Mode', 'StepSize', 'p.StepSize', 'InitialSpeed', 'p.InitialSpeed', ...
    'LookAheadTime', 'p.LookAheadTime', 'SpeedUpperBound', 'p.SpeedUpperBound', ...
    'SmoothWindow', 'p.SmoothWindow', 'SimulateUsing', 'Interpreted execution');

add_block('simulink/User-Defined Functions/MATLAB System', [core '/StepTrigger'], 'System', 'fixs.StepTrigger', ...
    'Position', [700 420 820 480]);
set_param([core '/StepTrigger'], 'StepSize', 'p.StepSize', 'SimulateUsing', 'Interpreted execution');

add_block('simulink/User-Defined Functions/MATLAB System', [core '/Pack'], 'System', 'fixs.Pack', ...
    'Position', [700 520 820 640]);
set_param([core '/Pack'], 'FieldMask', 'p.FieldMask', 'Color', 'p.Color', 'TxSize', 'p.TxSize', ...
    'SendPose', 'p.SendPose', 'EgoId', 'p.EgoId', 'EgoIdLength', 'p.EgoIdLength', ...
    'SimulateUsing', 'Interpreted execution');

outs = {'speedCmd', 'accelCmd', 'ego', 'traffic', 'status'};
for k = 1:numel(outs)
    add_block('built-in/Outport', [core '/' outs{k}], 'Position', [960 20+70*k 990 34+70*k]);
end

add_line(core, 'Clock/1', 'Transport/1', 'autorouting', 'on');
add_line(core, 'StepSize/1', 'Transport/2', 'autorouting', 'on');
add_line(core, 'Pack/1', 'Transport/3', 'autorouting', 'on');
add_line(core, 'Pack/2', 'Transport/4', 'autorouting', 'on');
add_line(core, 'StepTrigger/1', 'Transport/5', 'autorouting', 'on');
for k = 1:4
    add_line(core, sprintf('Transport/%d', k), sprintf('Depack/%d', k), 'autorouting', 'on');
end
add_line(core, 'Depack/1', 'EgoSpeedDesired/1', 'autorouting', 'on');
add_line(core, 'Depack/3', 'TrafficTime/1', 'autorouting', 'on');
add_line(core, 'Clock/1', 'SpeedCommand/1', 'autorouting', 'on');
add_line(core, 'Depack/3', 'SpeedCommand/2', 'autorouting', 'on');
add_line(core, 'EgoSpeedDesired/1', 'SpeedCommand/3', 'autorouting', 'on');
add_line(core, 'MemSpeed/1', 'SpeedCommand/4', 'autorouting', 'on');
add_line(core, 'Clock/1', 'StepTrigger/1', 'autorouting', 'on');
add_line(core, 'Depack/3', 'StepTrigger/2', 'autorouting', 'on');
add_line(core, 'Depack/1', 'Pack/1', 'autorouting', 'on');
add_line(core, 'MemSpeed/1', 'Pack/2', 'autorouting', 'on');
add_line(core, 'MemAccel/1', 'Pack/3', 'autorouting', 'on');
add_line(core, 'TrafficTime/1', 'Pack/4', 'autorouting', 'on');
add_line(core, 'MemPose/1', 'Pack/5', 'autorouting', 'on');
add_line(core, 'SpeedCommand/1', 'speedCmd/1', 'autorouting', 'on');
add_line(core, 'SpeedCommand/2', 'accelCmd/1', 'autorouting', 'on');
add_line(core, 'Depack/1', 'ego/1', 'autorouting', 'on');
add_line(core, 'Depack/2', 'traffic/1', 'autorouting', 'on');
add_line(core, 'Depack/3', 'status/1', 'autorouting', 'on');
end

function addHostTransport(c)
add_block('simulink/Sources/Constant', [c '/enable'], 'Value', 'true', 'OutDataTypeStr', 'boolean', ...
    'Position', [100 120 140 140]);
add_block('simulink/User-Defined Functions/S-Function', [c '/fixs_socket'], 'FunctionName', 'fixs_socket', ...
    'Parameters', '''127.0.0.1'', 0, 0, 1024, 1024', 'Position', [220 40 340 240]);
add_line(c, 't/1', 'fixs_socket/1');
add_line(c, 'dt/1', 'fixs_socket/2');
add_line(c, 'enable/1', 'fixs_socket/3');
add_line(c, 'txBytes/1', 'fixs_socket/4');
add_line(c, 'txN/1', 'fixs_socket/5');
terminate(c, {'sendTrigger'});
outs = {'rxBytes', 'rxN', 'connState', 'dropped'};
for k = 1:4
    add_line(c, sprintf('fixs_socket/%d', k), [outs{k} '/1']);
end
% Literal values above let the S-function create its ports; the block's own values replace them.
set_param([c '/fixs_socket'], 'Parameters', 'p.IP, p.Port, p.Log, p.Capacity, p.TxSize');
end

function addDspaceTransport(c, root)
% The ConfigurationDesk TCP model port blocks, as in the dSPACE template.
tpl = 'RealSimTemplate_dSPACE';
load_system(fullfile(fileparts(root), [tpl '.slx']));
src = [tpl '/RealSim Core/'];
add_block([src 'dSPACE TCP In'], [c '/dSPACE TCP In'], 'Position', [200 40 320 160]);
add_block([src 'dSPACE TCP Out'], [c '/dSPACE TCP Out'], 'Position', [200 220 320 320]);
add_block([src 'Status//Control_Out [TCP (1)]'], [c '/Status//Control_Out [TCP (1)]'], 'Position', [260 360 320 390]);
close_system(tpl, 0);
add_block('simulink/Sources/Constant', [c '/connectRequest'], 'Value', 'true', 'OutDataTypeStr', 'boolean', ...
    'Position', [150 365 190 385]);
add_line(c, 'connectRequest/1', 'Status//Control_Out [TCP (1)]/1');
add_block('simulink/Signal Attributes/Data Type Conversion', [c '/nByte'], 'OutDataTypeStr', 'double', ...
    'Position', [380 85 420 115]);
add_block('simulink/Sources/Constant', [c '/noDrops'], 'Value', '0', 'Position', [380 160 420 180]);
add_line(c, 'dSPACE TCP In/1', 'rxBytes/1');
add_line(c, 'dSPACE TCP In/2', 'nByte/1');
add_line(c, 'nByte/1', 'rxN/1');
add_line(c, 'dSPACE TCP In/3', 'connState/1');
add_line(c, 'noDrops/1', 'dropped/1');
add_line(c, 'txBytes/1', 'dSPACE TCP Out/1');
add_line(c, 'txN/1', 'dSPACE TCP Out/2');
add_line(c, 'sendTrigger/1', 'dSPACE TCP Out/3');
terminate(c, {'t', 'dt'});
end

%% ---- variant helpers -------------------------------------------------------
function addVariant(vs, pos, ins, outs)
add_block('simulink/Ports & Subsystems/Variant Subsystem', vs, 'Position', pos);
kids = find_system(vs, 'SearchDepth', 1, 'LookUnderMasks', 'all', 'MatchFilter', @Simulink.match.allVariants);
for k = 1:numel(kids)
    if ~strcmp(kids{k}, vs), delete_block(kids{k}); end
end
delete(find_system(vs, 'FindAll', 'on', 'SearchDepth', 1, 'Type', 'annotation'));   % the template's how-to note
for k = 1:numel(ins)
    add_block('built-in/Inport', [vs '/' ins{k}], 'Position', [20 40+50*k 50 54+50*k]);
end
for k = 1:numel(outs)
    add_block('built-in/Outport', [vs '/' outs{k}], 'Position', [500 40+50*k 530 54+50*k]);
end
set_param(vs, 'VariantActivationTime', 'update diagram');
set_param(vs, 'UserData', struct('ins', {ins}, 'outs', {outs}));
end

function c = addChoice(vs, name, condition)
c = [vs '/' name];
n = numel(find_system(vs, 'SearchDepth', 1, 'MatchFilter', @Simulink.match.allVariants, 'BlockType', 'SubSystem')) - 1;
add_block('built-in/SubSystem', c, 'Position', [200 40+120*n 320 120+120*n]);
io = get_param(vs, 'UserData');
for k = 1:numel(io.ins)
    add_block('built-in/Inport', [c '/' io.ins{k}], 'Position', [20 40+50*k 50 54+50*k]);
end
for k = 1:numel(io.outs)
    add_block('built-in/Outport', [c '/' io.outs{k}], 'Position', [560 40+50*k 590 54+50*k]);
end
set_param(c, 'VariantControl', condition);
end

function terminate(c, ports)
for k = 1:numel(ports)
    t = [c '/' ports{k} '_term'];
    pos = get_param([c '/' ports{k}], 'Position');
    add_block('built-in/Terminator', t, 'Position', pos + [60 0 60 0]);
    add_line(c, [ports{k} '/1'], [ports{k} '_term/1']);
end
end

%% ---- the dialog ----------------------------------------------------------
function addMask(blk)
m = Simulink.Mask.create(blk);
m.Type = 'FIXS';
m.Description = ['Connects this model to FIXS TrafficLayer as one ego vehicle. Reads config.yaml on every ' ...
    'model update. Outputs the speed command for your vehicle model, the ego and the subscribed traffic ' ...
    'as received, and a status bus. Inputs are your vehicle''s actual speed (m/s) and acceleration (m/s^2).'];
m.Help = 'web(fullfile(fileparts(which(''FIXS.slx'')), ''README.md''))';
m.SelfModifiable = 'on';   % "Pose input port" adds or removes input 3

tabs = m.addDialogControl('Type', 'tabcontainer', 'Name', 'Tabs');
tabs.addDialogControl('Type', 'tab', 'Name', 'TabConnection', 'Prompt', 'Connection');
tabs.addDialogControl('Type', 'tab', 'Name', 'TabVehicles', 'Prompt', 'Vehicles');
tabs.addDialogControl('Type', 'tab', 'Name', 'TabSpeed', 'Prompt', 'Speed');
tabs.addDialogControl('Type', 'tab', 'Name', 'TabAdvanced', 'Prompt', 'Advanced');

edit(m, 'ConfigFile', 'Config file', 'config.yaml', 'off', 'TabConnection');
browse = ['[f, d] = uigetfile({''*.yaml;*.yml'', ''FIXS config''}, ''FIXS config file''); ' ...
    'if ~isequal(f, 0), full = fullfile(d, f); md = fileparts(get_param(bdroot(gcb), ''FileName'')); ' ...
    'if ~isempty(md) && startsWith(lower(full), lower([md filesep])), full = full(numel(md) + 2:end); end; ' ...
    'set_param(gcb, ''ConfigFile'', full); end'];
m.addDialogControl('Type', 'pushbutton', 'Name', 'Browse', 'Prompt', 'Browse...', 'Callback', browse, ...
    'Container', 'TabConnection');
m.addParameter('Type', 'popup', 'Name', 'Transport', 'Prompt', 'Transport', ...
    'TypeOptions', {'Simulink (host PC)', 'dSPACE (ConfigurationDesk TCP)'}, ...
    'Value', 'Simulink (host PC)', 'Evaluate', 'off', 'Container', 'TabConnection');
edit(m, 'StepSize', 'Traffic simulator step (s)', '0.1', 'on', 'TabConnection');
edit(m, 'SampleTime', 'Block sample time (s)', '0.001', 'on', 'TabConnection');
m.addDialogControl('Type', 'text', 'Name', 'ConnText', 'Container', 'TabConnection', 'Prompt', ...
    ['A relative config path is taken from this model''s folder. IP and port come from the XilSetup ' ...
    '(else ApplicationSetup) vehicle subscription; on dSPACE they are set in ConfigurationDesk instead.']);

edit(m, 'MaxVehicles', 'Max vehicles', 'auto', 'off', 'TabVehicles');
edit(m, 'EgoIdOverride', 'Ego id (blank: first id of the subscription)', '', 'off', 'TabVehicles');
m.addDialogControl('Type', 'text', 'Name', 'VehText', 'Container', 'TabVehicles', 'Prompt', ...
    ['auto: one row per id when the subscription is by id with radius 0 (one for an ego-only setup). ' ...
    'A radius, link or all subscription needs a number. The traffic output has exactly this many rows; ' ...
    'status.nVeh says how many are filled and status.nDropped counts vehicles that did not fit.']);
m.addParameter('Type', 'checkbox', 'Name', 'PoseInput', 'Prompt', 'Pose input port (send the ego position and heading)', ...
    'Value', 'off', 'Evaluate', 'off', 'Container', 'TabVehicles');
m.addDialogControl('Type', 'text', 'Name', 'PoseText', 'Container', 'TabVehicles', 'Prompt', ...
    ['pose = [x; y; z; heading] in FIXS terms: the front bumper in the traffic network frame (m) and the ' ...
    'heading in degrees clockwise from north. TrafficLayer places the ego there when it hands the ego to a ' ...
    'vehicle simulator (CarMakerSetup.EnableCosimulation, EnableExternalDynamics off).']);

m.addParameter('Type', 'popup', 'Name', 'SpeedCommandMode', 'Prompt', 'Speed command', ...
    'TypeOptions', {'Traffic desired speed', 'Look-ahead from actual speed'}, ...
    'Value', 'Traffic desired speed', 'Evaluate', 'off', 'Container', 'TabSpeed');
edit(m, 'InitialSpeed', 'Speed before the ego enters (m/s)', '0', 'on', 'TabSpeed');
edit(m, 'LookAheadTime', 'Look-ahead time (s)', '0.1', 'on', 'TabSpeed');
edit(m, 'SmoothWindow', 'Look-ahead smoothing (steps)', '1', 'on', 'TabSpeed');
edit(m, 'SpeedUpperBound', 'Look-ahead speed limit (m/s)', '30', 'on', 'TabSpeed');
m.addParameter('Type', 'popup', 'Name', 'EgoSpeedSource', 'Prompt', 'Speed sent back to traffic', ...
    'TypeOptions', {'Input ports (vehicle model)', 'Ideal: equal to the command', 'First-order lag of the command'}, ...
    'Value', 'Input ports (vehicle model)', 'Evaluate', 'off', 'Container', 'TabSpeed');
edit(m, 'LagTimeConstant', 'Lag time constant (s)', '0.5', 'on', 'TabSpeed');
m.addDialogControl('Type', 'text', 'Name', 'SpeedText', 'Container', 'TabSpeed', 'Prompt', ...
    ['Ideal and first-order lag need no vehicle model: use them to try a co-simulation before ' ...
    'connecting yours. The lag is a continuous block, so it needs a continuous solver.']);

edit(m, 'Color', 'Ego colour in the traffic simulator [R G B A]', '[255 0 0 255]', 'on', 'TabAdvanced');
m.addParameter('Type', 'checkbox', 'Name', 'EnableLog', 'Prompt', 'Print every exchange to the command window', ...
    'Value', 'off', 'Evaluate', 'off', 'Container', 'TabAdvanced');

m.Initialization = sprintf('%s\n', ...
    'v = struct(''ConfigFile'', ConfigFile, ''Transport'', Transport, ''StepSize'', StepSize, ...', ...
    '    ''SampleTime'', SampleTime, ''MaxVehicles'', MaxVehicles, ''EgoIdOverride'', EgoIdOverride, ...', ...
    '    ''SpeedCommandMode'', SpeedCommandMode, ''InitialSpeed'', InitialSpeed, ''LookAheadTime'', LookAheadTime, ...', ...
    '    ''SmoothWindow'', SmoothWindow, ''SpeedUpperBound'', SpeedUpperBound, ''EgoSpeedSource'', EgoSpeedSource, ...', ...
    '    ''LagTimeConstant'', LagTimeConstant, ''Color'', Color, ''EnableLog'', EnableLog, ''PoseInput'', PoseInput);', ...
    'p = fixs.internal.maskInit(gcb, v);', ...
    'FixsTransport = p.Transport;', ...
    'FixsEgoSource = p.EgoSource;');
m.Display = sprintf('%s\n', 'disp(p.Icon);', ...
    'port_label(''input'', 1, ''speed'');', 'port_label(''input'', 2, ''accel'');', ...
    'if p.SendPose, port_label(''input'', 3, ''pose''); end', ...
    'port_label(''output'', 1, ''speedCmd'');', 'port_label(''output'', 2, ''accelCmd'');', ...
    'port_label(''output'', 3, ''ego'');', 'port_label(''output'', 4, ''traffic'');', ...
    'port_label(''output'', 5, ''status'');');
m.IconOpaque = 'opaque';
end

function edit(m, name, prompt, value, evaluate, container)
m.addParameter('Type', 'edit', 'Name', name, 'Prompt', prompt, 'Value', value, ...
    'Evaluate', evaluate, 'Container', container);
end
