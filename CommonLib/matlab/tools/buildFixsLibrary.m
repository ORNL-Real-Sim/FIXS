function buildFixsLibrary()
%BUILDFIXSLIBRARY Regenerate FIXS.slx (the FIXS and FIXS Test Vehicle blocks) and FIXS.sldd (bus types).
%   Run from any folder. The dSPACE transport is copied from CommonLib/RealSimTemplate_dSPACE.slx,
%   so building needs the dSPACE RTI installed; using the library does not.
%   Every line is drawn from explicit orthogonal points; tests/Matlab/TestFixsLibrary checks it.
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
add_block('built-in/SubSystem', blk, 'Position', [100 100 360 300], ...
    'BackgroundColor', '[0.82 0.90 1.0]', 'ForegroundColor', 'black');
buildContents(blk, root);
addMask(blk);

tv = [lib '/FIXS Test Vehicle'];
add_block('built-in/SubSystem', tv, 'Position', [460 150 620 250], ...
    'BackgroundColor', '[0.92 0.92 0.92]', 'ForegroundColor', 'black');
buildTestVehicle(tv);
addTestVehicleMask(tv);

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
    'nEgoInNetwork', 'newData', 'nDropped'};
els = Simulink.BusElement.empty;
for k = 1:numel(statusNames)
    e = Simulink.BusElement;
    e.Name = statusNames{k};
    els(end + 1) = e; %#ok<AGROW>
end
st.Elements = els;
st.Description = 'FIXS connection status: traffic time, vehicles this step, egos in the network, dropped vehicles.';
addEntry(sec, 'FixsStatusBus', st);
saveChanges(dd);
close(dd);
end

%% ---- the FIXS block --------------------------------------------------------
function buildContents(blk, root)
% The exchange with TrafficLayer, at the block's own discrete rate.
core = [blk '/Core'];
add_block('built-in/SubSystem', core, 'Position', [200 40 360 340], ...
    'TreatAsAtomicUnit', 'on', 'SystemSampleTime', 'p.SampleTime', 'ContentPreviewEnabled', 'off');
buildCore(core, root);
% No thumbnails of the inside on subsystem icons; they read as clutter.
for s = {core, [core '/Transport'], [core '/Transport/Host'], [core '/Transport/dSPACE']}
    set_param(s{1}, 'ContentPreviewEnabled', 'off');
end

ins = {'speed', 'accel'};
for k = 1:2
    srcAt([blk '/' ins{k}], 'built-in/Inport', core, k, 60);
    wire(blk, [ins{k} '/1'], ['Core/' num2str(k)]);
end
% An Inport when "Pose input" is on; maskInit swaps it, keeping this position.
srcAt([blk '/pose'], 'simulink/Sources/Constant', core, 3, 60, 'Value', 'zeros(4,1)');
wire(blk, 'pose/1', 'Core/3');
outs = {'speedCmd', 'accelCmd', 'ego', 'traffic', 'status'};
for k = 1:numel(outs)
    dstAt([blk '/' outs{k}], 'built-in/Outport', core, k, 460);
    wire(blk, ['Core/' num2str(k)], [outs{k} '/1']);
end
end

function buildCore(core, root)
% Columns, left to right: inputs | delays | Pack, StepTrigger | Transport | Depack | SpeedCommand | outputs.
% Signals used far from where they are made go by Goto/From tags: t, vActual, ego, status.
sel = 'simulink/Signal Routing/Bus Selector';
sys = 'simulink/User-Defined Functions/MATLAB System';

tr = [core '/Transport'];
addVariant(tr, [520 100 680 340], {'t', 'dt', 'sendTrigger', 'txBytes', 'txN'}, {'rxBytes', 'rxN', 'connState', 'dropped'});
addHostTransport(addChoice(tr, 'Host', 'FixsTransport==1'));
addDspaceTransport(addChoice(tr, 'dSPACE', 'FixsTransport==2'), root);

add_block(sys, [core '/Depack'], 'System', 'fixs.Depack', 'Position', [780 100 920 340]);
set_param([core '/Depack'], 'FieldMask', 'p.FieldMask', 'MaxVehicles', 'p.MaxVehicles', ...
    'EgoId', 'p.EgoId', 'EgoIdLength', 'p.EgoIdLength', 'Capacity', 'p.Capacity', ...
    'SimulateUsing', 'Interpreted execution');
for k = 1:4
    wire(core, sprintf('Transport/%d', k), sprintf('Depack/%d', k));
end

add_block(sys, [core '/Pack'], 'System', 'fixs.Pack', 'Position', [300 400 430 640]);
set_param([core '/Pack'], 'FieldMask', 'p.FieldMask', 'Color', 'p.Color', 'TxSize', 'p.TxSize', ...
    'SendPose', 'p.SendPose', 'EgoId', 'p.EgoId', 'EgoIdLength', 'p.EgoIdLength', ...
    'SimulateUsing', 'Interpreted execution');
wire(core, 'Pack/1', 'Transport/4', 470);
wire(core, 'Pack/2', 'Transport/5', 490);

add_block(sys, [core '/StepTrigger'], 'System', 'fixs.StepTrigger', 'Position', [300 0 430 60]);
set_param([core '/StepTrigger'], 'StepSize', 'p.StepSize', 'SimulateUsing', 'Interpreted execution');
alignTo([core '/StepTrigger'], 'out', 1, inY([core '/Transport'], 3));
wire(core, 'StepTrigger/1', 'Transport/3');

% Model time t and the traffic step into Transport.
add_block('simulink/Sources/Digital Clock', [core '/Clock'], 'SampleTime', 'p.SampleTime', 'Position', [40 20 80 50]);
add_block('built-in/Goto', [core '/Goto t'], 'GotoTag', 't', 'Position', [130 25 180 45], 'ShowName', 'off');
wire(core, 'Clock/1', 'Goto t/1');
fromAt(core, 'From t 1', 't', 'Transport', 1, 440);
srcAt([core '/StepSize'], 'simulink/Sources/Constant', [core '/Transport'], 2, 440, 'Value', 'p.StepSize');
wire(core, 'StepSize/1', 'Transport/2');
fromAt(core, 'From t 2', 't', 'StepTrigger', 1, 200);
fromAt(core, 'From status 1', 'status', 'StepTrigger', 2, 200);

% What the vehicle model sends: one block step late, so no algebraic loop forms.
names = {'speedActual', 'accelActual', 'poseActual'};
mems = {'MemSpeed', 'MemAccel', 'MemPose'};
packIn = [2 3 5];
for k = 1:3
    add_block('simulink/Discrete/Unit Delay', [core '/' mems{k}], 'SampleTime', 'p.SampleTime', 'Position', [130 0 160 24]);
    alignTo([core '/' mems{k}], 'in', 1, inY([core '/Pack'], packIn(k)));
    srcAt([core '/' names{k}], 'built-in/Inport', [core '/' mems{k}], 1, 40);
    wire(core, [names{k} '/1'], [mems{k} '/1']);
end
wire(core, 'MemSpeed/1', 'Pack/2');
wire(core, 'MemAccel/1', 'Pack/3');
wire(core, 'MemPose/1', 'Pack/5');
fromAt(core, 'From ego 1', 'ego', 'Pack', 1, 200);
add_block(sel, [core '/TrafficTime'], 'OutputSignals', 'trafficTime', 'Position', [240 0 245 30]);
alignTo([core '/TrafficTime'], 'out', 1, inY([core '/Pack'], 4));
wire(core, 'TrafficTime/1', 'Pack/4');
fromAt(core, 'From status 2', 'status', 'TrafficTime', 1, 140);

% Received: ego, traffic and status straight out, with tags for the users on the left.
% egoIn (1 per ego in the network this step) goes to SpeedCommand only.
outs = {'speedCmd', 'accelCmd', 'ego', 'traffic', 'status'};
for k = 3:5
    dstAt([core '/' outs{k}], 'built-in/Outport', [core '/Depack'], k - 2, 1380);
    wire(core, sprintf('Depack/%d', k - 2), [outs{k} '/1']);
end
tagAt(core, 950, outY([core '/Depack'], 1), 30, 'ego');
tagAt(core, 950, outY([core '/Depack'], 3), 30, 'status');
dstAt([core '/Goto egoIn'], 'built-in/Goto', [core '/Depack'], 4, 970);
set_param([core '/Goto egoIn'], 'GotoTag', 'egoIn', 'ShowName', 'off', 'Position', get_param([core '/Goto egoIn'], 'Position') + [0 0 20 0]);
wire(core, 'Depack/4', 'Goto egoIn/1');

% The speed command for the vehicle model.
add_block(sys, [core '/SpeedCommand'], 'System', 'fixs.SpeedCommand', 'Position', [1120 400 1260 560]);
set_param([core '/SpeedCommand'], 'InitialSpeed', 'p.InitialSpeed', 'LeadTime', 'p.LeadTime', ...
    'NumEgo', 'p.NumEgo', 'SimulateUsing', 'Interpreted execution');
fromAt(core, 'From status 3', 'status', 'SpeedCommand', 1, 960);
fromAt(core, 'From ego 2', 'ego', 'SpeedCommand', 2, 960);
fromAt(core, 'From egoIn', 'egoIn', 'SpeedCommand', 3, 960);
for k = 1:2
    dstAt([core '/' outs{k}], 'built-in/Outport', [core '/SpeedCommand'], k, 1380);
    wire(core, sprintf('SpeedCommand/%d', k), [outs{k} '/1']);
end
for k = 1:numel(outs)
    set_param([core '/' outs{k}], 'Port', num2str(k));
end
end

function addHostTransport(c)
s = [c '/fixs_socket'];
add_block('simulink/User-Defined Functions/S-Function', s, 'FunctionName', 'fixs_socket', ...
    'Parameters', '''127.0.0.1'', 0, 0, 1024, 1024', 'Position', [260 40 400 280]);
srcAt([c '/enable'], 'simulink/Sources/Constant', s, 3, 100, 'Value', 'true', 'OutDataTypeStr', 'boolean');
ins = {'t', 'dt', '', 'txBytes', 'txN'};
for k = [1 2 4 5]
    placeAt([c '/' ins{k}], 'in', s, k, 40);
end
for k = 1:5
    if k == 3, src = 'enable'; else, src = ins{k}; end
    wire(c, [src '/1'], sprintf('fixs_socket/%d', k));
end
outs = {'rxBytes', 'rxN', 'connState', 'dropped'};
for k = 1:4
    placeAt([c '/' outs{k}], 'out', s, k, 500);
    wire(c, sprintf('fixs_socket/%d', k), [outs{k} '/1']);
end
set_param([c '/sendTrigger'], 'Position', [40 320 70 334]);
terminate(c, {'sendTrigger'});
% Literal values above let the S-function create its ports; the block's own values replace them.
set_param(s, 'Parameters', 'p.IP, p.Port, p.Log, p.Capacity, p.TxSize');
end

function addDspaceTransport(c, root)
% The ConfigurationDesk TCP model port blocks, as in the dSPACE template.
tpl = 'RealSimTemplate_dSPACE';
load_system(fullfile(fileparts(root), [tpl '.slx']));
src = [tpl '/RealSim Core/'];
tcpIn = [c '/dSPACE TCP In'];
tcpOut = [c '/dSPACE TCP Out'];
ctl = [c '/Status//Control_Out [TCP (1)]'];
add_block([src 'dSPACE TCP In'], tcpIn, 'Position', [260 40 380 160]);
add_block([src 'dSPACE TCP Out'], tcpOut, 'Position', [260 220 380 320]);
add_block([src 'Status//Control_Out [TCP (1)]'], ctl, 'Position', [260 380 320 410]);
close_system(tpl, 0);

add_block('simulink/Signal Attributes/Data Type Conversion', [c '/nByte'], 'OutDataTypeStr', 'double', ...
    'Position', [420 0 460 30]);
alignTo([c '/nByte'], 'in', 1, outY(tcpIn, 2));
wire(c, 'dSPACE TCP In/2', 'nByte/1');
placeAt([c '/rxBytes'], 'out', tcpIn, 1, 540);
wire(c, 'dSPACE TCP In/1', 'rxBytes/1');
placeAt([c '/rxN'], 'out', [c '/nByte'], 1, 540);
wire(c, 'nByte/1', 'rxN/1');
placeAt([c '/connState'], 'out', tcpIn, 3, 540);
wire(c, 'dSPACE TCP In/3', 'connState/1');
add_block('simulink/Sources/Constant', [c '/noDrops'], 'Value', '0', 'Position', [420 180 460 200]);
placeAt([c '/dropped'], 'out', [c '/noDrops'], 1, 540);
wire(c, 'noDrops/1', 'dropped/1');

placeAt([c '/txBytes'], 'in', tcpOut, 1, 60);
placeAt([c '/txN'], 'in', tcpOut, 2, 60);
placeAt([c '/sendTrigger'], 'in', tcpOut, 3, 60);
wire(c, 'txBytes/1', 'dSPACE TCP Out/1');
wire(c, 'txN/1', 'dSPACE TCP Out/2');
wire(c, 'sendTrigger/1', 'dSPACE TCP Out/3');
srcAt([c '/connectRequest'], 'simulink/Sources/Constant', ctl, 1, 160, 'Value', 'true', 'OutDataTypeStr', 'boolean');
wire(c, 'connectRequest/1', 'Status//Control_Out [TCP (1)]/1');
set_param([c '/t'], 'Position', [60 440 90 454]);
set_param([c '/dt'], 'Position', [60 480 90 494]);
terminate(c, {'t', 'dt'});
end

%% ---- the FIXS Test Vehicle block ------------------------------------------
function buildTestVehicle(tv)
vm = [tv '/Vehicle'];
addVariant(vm, [160 40 320 160], {'speedCmd', 'accelCmd'}, {'speed', 'accel'});
c = addChoice(vm, 'Ideal', 'FixsTestVehicle==1');
wire(c, 'speedCmd/1', 'speed/1');
wire(c, 'accelCmd/1', 'accel/1');
c = addChoice(vm, 'Lag', 'FixsTestVehicle==2');
% speed' = accelCmd + (speedCmd - speed) / T, i.e. a first-order lag of u = speedCmd + T accelCmd.
% Zero-order-hold exact: speed(k+1) = a speed(k) + (1 - a) u(k).
add_block('simulink/Discrete/Discrete Transfer Fcn', [c '/Lag'], 'Numerator', '[0 1-q.a]', ...
    'Denominator', '[1 -q.a]', 'SampleTime', 'q.SampleTime', 'Position', [240 0 320 40]);
alignTo([c '/Lag'], 'in', 1, inY([c '/speed'], 1));
add_block('simulink/Math Operations/Sum', [c '/u'], 'Inputs', '++', 'IconShape', 'rectangular', ...
    'Position', [170 0 190 40]);
alignTo([c '/u'], 'out', 1, inY([c '/Lag'], 1));
add_block('simulink/Math Operations/Gain', [c '/T'], 'Gain', 'q.TimeConstant', 'Position', [100 0 130 30]);
alignTo([c '/T'], 'in', 1, outY([c '/accelCmd'], 1));
wire(c, 'accelCmd/1', 'T/1');
wire(c, 'speedCmd/1', 'u/1');
wire(c, 'T/1', 'u/2');
wire(c, 'u/1', 'Lag/1');
wire(c, 'Lag/1', 'speed/1');
% accel = (u - speed) / time constant, from branches of the two lines above.
add_block('simulink/Math Operations/Sum', [c '/err'], 'Inputs', '-+', 'IconShape', 'rectangular', ...
    'Position', [380 0 400 40]);
add_block('simulink/Math Operations/Gain', [c '/perTau'], 'Gain', '1/q.TimeConstant', 'Position', [440 0 480 30]);
alignTo([c '/perTau'], 'out', 1, inY([c '/accel'], 1));
alignTo([c '/err'], 'out', 1, inY([c '/accel'], 1));
wire(c, 'err/1', 'perTau/1');
wire(c, 'perTau/1', 'accel/1');
y = inY([c '/Lag'], 1);
h = get_param([c '/err'], 'PortHandles');
e1 = get_param(h.Inport(1), 'Position');
e2 = get_param(h.Inport(2), 'Position');
add_line(c, [350 y; 350 e1(2); e1]);
add_line(c, [215 y; 215 e2(2); e2]);

srcAt([tv '/speedCmd'], 'built-in/Inport', vm, 1, 40);
srcAt([tv '/accelCmd'], 'built-in/Inport', vm, 2, 40);
dstAt([tv '/speed'], 'built-in/Outport', vm, 1, 400);
dstAt([tv '/accel'], 'built-in/Outport', vm, 2, 400);
wire(tv, 'speedCmd/1', 'Vehicle/1');
wire(tv, 'accelCmd/1', 'Vehicle/2');
wire(tv, 'Vehicle/1', 'speed/1');
wire(tv, 'Vehicle/2', 'accel/1');
set_param(vm, 'ContentPreviewEnabled', 'off');
end

function addTestVehicleMask(tv)
m = Simulink.Mask.create(tv);
m.Type = 'FIXS Test Vehicle';
m.Description = ['Stand-in vehicle model for trying FIXS before yours is ready. Wire speedCmd and ' ...
    'accelCmd in from FIXS, and speed and accel back to it. Works on one ego or a vector of egos.'];
m.addParameter('Type', 'popup', 'Name', 'Response', 'Prompt', 'Response', ...
    'TypeOptions', {'Ideal: speed equals the command', 'First-order lag of the command'}, ...
    'Value', 'First-order lag of the command', 'Evaluate', 'off');
param(m, 'TimeConstant', 'Time constant (s)   [number > 0]', '0.5', 'on', '', ...
    'Time to reach 63% of a step in speedCmd; accelCmd is added as feed-forward. Example: 0.5');
param(m, 'SampleTime', 'Sample time (s)   [number > 0]', '0.01', 'on', '', ...
    'How often the lag updates. Example: 0.01');
constrain(m, 'tvPositive', {'TimeConstant', 'SampleTime'}, {'positive'});
m.Initialization = sprintf('%s\n', ...
    'FixsTestVehicle = 1 + strcmp(Response, ''First-order lag of the command'');', ...
    'q = struct(''a'', exp(-SampleTime / TimeConstant), ''TimeConstant'', TimeConstant, ''SampleTime'', SampleTime);');
m.Display = sprintf('%s\n', ...
    'if FixsTestVehicle == 1, disp(sprintf(''Test vehicle\nideal'')); else, disp(sprintf(''Test vehicle\nlag %g s'', TimeConstant)); end', ...
    'port_label(''input'', 1, ''speedCmd'');', 'port_label(''input'', 2, ''accelCmd'');', ...
    'port_label(''output'', 1, ''speed'');', 'port_label(''output'', 2, ''accel'');');
m.IconOpaque = 'opaque';
end

%% ---- the FIXS dialog -------------------------------------------------------
function addMask(blk)
m = Simulink.Mask.create(blk);
m.Type = 'FIXS';
m.Description = ['Connects your model to FIXS TrafficLayer.' newline ...
    'In: each ego''s speed (m/s) and acceleration (m/s^2).' newline ...
    'Out: speed commands, ego and traffic data, connection status.' newline ...
    'With several egos, the vehicle ports have one element per ego, in the order on the Vehicles tab.'];
m.Help = 'web(fullfile(fileparts(which(''FIXS.slx'')), ''README.md''))';
m.SelfModifiable = 'on';   % "Pose input" adds or removes input 3

tabs = m.addDialogControl('Type', 'tabcontainer', 'Name', 'Tabs');
tabs.addDialogControl('Type', 'tab', 'Name', 'TabConnection', 'Prompt', 'Connection');
tabs.addDialogControl('Type', 'tab', 'Name', 'TabVehicles', 'Prompt', 'Vehicles');
tabs.addDialogControl('Type', 'tab', 'Name', 'TabSpeed', 'Prompt', 'Speed');

param(m, 'ConfigFile', 'Config file   [text: path to a .yaml file]', 'config.yaml', 'off', 'TabConnection', ...
    'A relative path starts in this model''s folder. Examples: config.yaml, ..\configs\my_test.yaml');
pin = 'fixs.internal.maskInit(gcb, ''pinEgoOrder'');';
m.getParameter('ConfigFile').Callback = pin;
browse = ['[f, d] = uigetfile({''*.yaml;*.yml'', ''FIXS config''}, ''FIXS config file''); ' ...
    'if ~isequal(f, 0), full = fullfile(d, f); md = fileparts(get_param(bdroot(gcb), ''FileName'')); ' ...
    'if ~isempty(md) && startsWith(lower(full), lower([md filesep])), full = full(numel(md) + 2:end); end; ' ...
    'set_param(gcb, ''ConfigFile'', full); end'];
m.addDialogControl('Type', 'pushbutton', 'Name', 'Browse', 'Prompt', 'Browse...', 'Callback', browse, ...
    'Container', 'TabConnection');
m.addParameter('Type', 'popup', 'Name', 'Transport', 'Prompt', 'Runs on', ...
    'TypeOptions', {'Host PC (Simulink)', 'dSPACE real-time (ConfigurationDesk TCP)'}, ...
    'Value', 'Host PC (Simulink)', 'Evaluate', 'off', 'Container', 'TabConnection');
param(m, 'SampleTime', 'Block sample time (s)   [number > 0]', '0.001', 'on', 'TabConnection', ...
    'How often the block runs; must divide the traffic step. Example: 0.001');
param(m, 'StepSize', 'Traffic step (s)   [number > 0]', '0.1', 'on', 'TabConnection', ...
    'SUMO step-length or VISSIM simulation resolution. Example: 0.1');
m.addParameter('Type', 'checkbox', 'Name', 'EnableLog', 'Prompt', 'Log messages to the Command Window', ...
    'Value', 'off', 'Evaluate', 'off', 'Container', 'TabConnection');
note(m, 'ConnText', 'TabConnection', ['IP and port come from the config file (XilSetup, else ' ...
    'ApplicationSetup). On dSPACE, set them in ConfigurationDesk.']);

param(m, 'EgoOrder', 'Ego order   [text, from the config file]', '', 'off', 'TabVehicles', ...
    'Element k of each vehicle port is the k-th ego here. Example: ego, ego2, ego3');
m.getParameter('EgoOrder').Enabled = 'off';
m.addDialogControl('Type', 'pushbutton', 'Name', 'TakeEgoOrder', 'Prompt', 'Update ego order from config file', ...
    'Callback', 'fixs.internal.maskInit(gcb, ''updateEgoOrder'');', 'Container', 'TabVehicles');
param(m, 'MaxVehicles', 'Max traffic vehicles   [whole number >= 1, or auto]', 'auto', 'off', 'TabVehicles', ...
    'Rows of the traffic output. auto works for a subscription by id with radius 0. Example: 40');
m.addParameter('Type', 'checkbox', 'Name', 'PoseInput', 'Prompt', 'Pose input   [x; y; z; heading]', ...
    'Value', 'off', 'Evaluate', 'off', 'Container', 'TabVehicles');
param(m, 'Color', 'Ego colour   [4 whole numbers 0-255: R G B A]', '[255 0 0 255]', 'on', 'TabVehicles', ...
    'Colour in the traffic simulator. Example: [255 0 0 255] (opaque red)');
note(m, 'VehText', 'TabVehicles', ['Ego order: the subscription ids, as listed in the config file. ' ...
    'If that order changes, the model stops until you rewire and update it.' newline ...
    'Max traffic vehicles: needed for radius, link or "all" subscriptions. status.nDropped counts ' ...
    'vehicles that did not fit.' newline ...
    'Pose input (one ego only): front-bumper x, y, z (m) and heading (deg, clockwise from north).']);

param(m, 'InitialSpeed', 'Speed before entering (m/s)   [number >= 0]', '0', 'on', 'TabSpeed', ...
    'Command until the ego is in the traffic network. Example: 0');
param(m, 'LeadTime', 'Lead time (s)   [number >= 0]', '0', 'on', 'TabSpeed', ...
    'For a vehicle that takes speedCmd only: about its speed response time. Example: 0.5');
note(m, 'SpeedText', 'TabSpeed', ['accelCmd: the acceleration the traffic simulator planned for the ego. ' ...
    'Use it as feed-forward if your vehicle takes one.' newline ...
    'speedCmd: the desired speed, plus Lead time x accelCmd.']);

constrain(m, 'fixsPositive', {'SampleTime', 'StepSize'}, {'positive'});
constrain(m, 'fixsNonNegative', {'InitialSpeed', 'LeadTime'}, {'positive', 'zero'});

m.Initialization = sprintf('%s\n', ...
    'v = struct(''ConfigFile'', ConfigFile, ''Transport'', Transport, ''StepSize'', StepSize, ...', ...
    '    ''SampleTime'', SampleTime, ''MaxVehicles'', MaxVehicles, ''EgoOrder'', EgoOrder, ...', ...
    '    ''InitialSpeed'', InitialSpeed, ''LeadTime'', LeadTime, ...', ...
    '    ''Color'', Color, ''EnableLog'', EnableLog, ''PoseInput'', PoseInput);', ...
    'p = fixs.internal.maskInit(gcb, v);', ...
    'FixsTransport = p.Transport;');
m.Display = sprintf('%s\n', 'disp(p.Icon);', ...
    'port_label(''input'', 1, ''speed'');', 'port_label(''input'', 2, ''accel'');', ...
    'if p.SendPose, port_label(''input'', 3, ''pose''); end', ...
    'port_label(''output'', 1, ''speedCmd'');', 'port_label(''output'', 2, ''accelCmd'');', ...
    'port_label(''output'', 3, ''ego'');', 'port_label(''output'', 4, ''traffic'');', ...
    'port_label(''output'', 5, ''status'');');
m.IconOpaque = 'opaque';
end

function param(m, name, prompt, value, evaluate, container, tooltip)
args = {'Type', 'edit', 'Name', name, 'Prompt', prompt, 'Value', value, 'Evaluate', evaluate};
if ~isempty(container), args = [args, {'Container', container}]; end
m.addParameter(args{:});
dc = m.getDialogControl(name);
dc.Tooltip = tooltip;
end

function note(m, name, container, text)
m.addDialogControl('Type', 'text', 'Name', name, 'Container', container, 'Prompt', text);
end

function constrain(m, name, params, sign)
% Simulink rejects a value that breaks the rule as soon as it is entered.
m.addParameterConstraint('Name', name, 'Parameters', params, 'Rules', ...
    {'DataType', 'numeric', 'Dimension', {'scalar'}, 'Complexity', {'real'}, 'Sign', sign, 'Finiteness', {'finite'}});
end

%% ---- variant helpers -------------------------------------------------------
function addVariant(vs, pos, ins, outs)
add_block('simulink/Ports & Subsystems/Variant Subsystem', vs, 'Position', pos, 'ContentPreviewEnabled', 'off');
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
add_block('built-in/SubSystem', c, 'Position', [200 40+120*n 320 120+120*n], 'ContentPreviewEnabled', 'off');
io = get_param(vs, 'UserData');
for k = 1:numel(io.ins)
    add_block('built-in/Inport', [c '/' io.ins{k}], 'Position', [40 40+60*k 70 54+60*k]);
end
for k = 1:numel(io.outs)
    add_block('built-in/Outport', [c '/' io.outs{k}], 'Position', [560 40+60*k 590 54+60*k]);
end
set_param(c, 'VariantControl', condition);
end

function terminate(c, ports)
for k = 1:numel(ports)
    t = [c '/' ports{k} '_term'];
    pos = get_param([c '/' ports{k}], 'Position');
    add_block('built-in/Terminator', t, 'Position', [pos(3) + 40, pos(2), pos(3) + 54, pos(4)], 'ShowName', 'off');
    wire(c, [ports{k} '/1'], [ports{k} '_term/1']);
end
end

%% ---- layout helpers: straight, orthogonal lines ----------------------------
function y = inY(b, k)
h = get_param(b, 'PortHandles');
p = get_param(h.Inport(k), 'Position');
y = p(2);
end

function y = outY(b, k)
h = get_param(b, 'PortHandles');
p = get_param(h.Outport(k), 'Position');
y = p(2);
end

function alignTo(b, side, k, y)
% Move block b vertically so its port k on side 'in' or 'out' sits at height y.
% Simulink rounds port positions, so measure again until they meet.
for attempt = 1:4
    if strcmp(side, 'in'), cur = inY(b, k); else, cur = outY(b, k); end
    if cur == y, return; end
    pos = get_param(b, 'Position');
    set_param(b, 'Position', pos + [0 1 0 1] * (y - cur));
end
end

function srcAt(b, lib, dst, k, x, varargin)
% Add a one-output block at x, level with input k of dst.
add_block(lib, b, 'Position', [x 0 x + 30 14], varargin{:});
if ~strcmp(get_param(b, 'BlockType'), 'Inport')
    set_param(b, 'Position', [x 0 x + 40 20]);
end
alignTo(b, 'out', 1, inY(dst, k));
end

function dstAt(b, lib, src, k, x)
% Add a one-input block at x, level with output k of src.
add_block(lib, b, 'Position', [x 0 x + 30 14]);
alignTo(b, 'in', 1, outY(src, k));
end

function placeAt(b, side, other, k, x)
% Move an existing port block to x, level with port k of other.
pos = get_param(b, 'Position');
set_param(b, 'Position', [x pos(2) x + pos(3) - pos(1) pos(4)]);
if strcmp(side, 'in')
    alignTo(b, 'out', 1, inY(other, k));
else
    alignTo(b, 'in', 1, outY(other, k));
end
end

function fromAt(sys, name, tag, dst, k, x)
add_block('built-in/From', [sys '/' name], 'GotoTag', tag, 'Position', [x 0 x + 50 20], 'ShowName', 'off');
alignTo([sys '/' name], 'out', 1, inY([sys '/' dst], k));
wire(sys, [name '/1'], sprintf('%s/%d', dst, k));
end

function tagAt(sys, x, y, dy, tag)
% A Goto dy below (or above) the line at height y, fed by a branch at x.
g = [sys '/Goto ' tag];
add_block('built-in/Goto', g, 'GotoTag', tag, 'Position', [x + 20 0 x + 70 20], 'ShowName', 'off');
alignTo(g, 'in', 1, y + dy);
h = get_param(g, 'PortHandles');
pg = get_param(h.Inport, 'Position');   % Simulink may round the port a pixel off
add_line(sys, [x y; x pg(2); pg]);
end

function wire(sys, src, dst, xRun)
% Line from 'block/port' to 'block/port': straight when level, else one vertical run at xRun.
[ps, pd] = ends(sys, src, dst);
if nargin < 4, xRun = round((ps(1) + pd(1)) / 2); end
if ps(2) == pd(2)
    pts = [ps; pd];
else
    pts = [ps; xRun ps(2); xRun pd(2); pd];
end
add_line(sys, pts);
end

function [ps, pd] = ends(sys, src, dst)
[sb, sk] = splitPort(src);
[db, dk] = splitPort(dst);
hs = get_param([sys '/' sb], 'PortHandles');
hd = get_param([sys '/' db], 'PortHandles');
ps = get_param(hs.Outport(sk), 'Position');
pd = get_param(hd.Inport(dk), 'Position');
end

function [b, k] = splitPort(s)
i = find(s == '/', 1, 'last');
b = s(1:i - 1);
k = str2double(s(i + 1:end));
end
