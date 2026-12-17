function p = maskInit(blk, m)
%MASKINIT Parameters of the FIXS block from its mask values m and the config file they name.
%   Runs on every model update, so editing config.yaml takes effect on the next run.
%   Outside a compile (library open, model loading) a missing config only shows on the icon.
%   maskInit(blk, 'pinEgoOrder') records the config's ego order in the block (Config file callback);
%   maskInit(blk, 'updateEgoOrder') does the same and says what it found (the dialog's button).
if ischar(m)
    pinEgoOrder(blk, strcmp(m, 'updateEgoOrder'));
    return;
end
need = {'ConfigFile', 'Transport', 'StepSize', 'SampleTime', 'MaxVehicles', 'EgoOrder', ...
    'InitialSpeed', 'LeadTime', 'Color', 'EnableLog', 'PoseInput'};
if ~all(isfield(m, need))
    % A library loaded before FIXS was updated stays in memory with its old dialog.
    lib = 'FIXS';
    if bdIsLoaded(lib), lib = get_param(lib, 'FileName'); end
    error('FIXS:staleLibrary', ['FIXS block %s: the FIXS library in memory (%s) is older than the FIXS code ' ...
        '(%s). Close this model without saving, run close_system(''FIXS'') or restart MATLAB, and open it ' ...
        'again.'], blk, lib, fileparts(fileparts(fileparts(mfilename('fullpath')))));
end
transports = {'Host PC (Simulink)', 'dSPACE real-time (ConfigurationDesk TCP)'};

p.Transport = pick(m.Transport, transports);
p.StepSize = m.StepSize;
p.SampleTime = m.SampleTime;
ratio = m.StepSize / m.SampleTime;
if abs(ratio - round(ratio)) > 1e-6 * ratio
    error('FIXS:mask', ['FIXS block %s: "Block sample time" (%g s) must divide "Traffic step" (%g s) ' ...
        'evenly, for example 0.001 or 0.01 for a 0.1 s step.'], blk, m.SampleTime, m.StepSize);
end
p.InitialSpeed = m.InitialSpeed;
p.LeadTime = m.LeadTime;
p.Log = double(strcmp(m.EnableLog, 'on'));
rgba = double(m.Color);
if numel(rgba) ~= 4 || any(rgba(:) ~= round(rgba(:))) || any(rgba(:) < 0 | rgba(:) > 255)
    error('FIXS:mask', 'FIXS block %s: "Ego colour" must be 4 whole numbers from 0 to 255, like [255 0 0 255].', blk);
end
p.Color = sum(rgba(:)' .* [2^24 2^16 2^8 1]);
p.SendPose = strcmp(m.PoseInput, 'on');
if ~isLibrary(blk)
    setPosePort(blk, p.SendPose);
end

% Defaults that let the block draw and load before a config is readable.
L = fixs.internal.vehicleLayout();
p.FieldMask = ones(1, size(L, 1));
p.IP = '127.0.0.1';
p.Port = 0;
p.MaxVehicles = 1;
p.NumEgo = 1;
p.EgoId = zeros(fixs.internal.maxStringLength(), 1, 'uint8');
p.EgoIdLength = 0;
egoText = '?';
note = '';

compiling = ~isLibrary(blk) && ~strcmp(get_param(bdroot(blk), 'SimulationStatus'), 'stopped');
file = resolvePath(blk, m.ConfigFile);
if isfile(file)
    cfg = fixs.internal.readConfig(file);
    p.FieldMask = cfg.FieldMask;
    p.IP = cfg.IP;
    p.Port = cfg.Port;
    ids = cfg.EgoIds;
    if isempty(ids), ids = {''}; end   % no id: the first vehicle received is the ego
    p.NumEgo = numel(ids);
    p.EgoId = zeros(fixs.internal.maxStringLength(), p.NumEgo, 'uint8');
    p.EgoIdLength = zeros(1, p.NumEgo);
    for k = 1:p.NumEgo
        if numel(ids{k}) > fixs.internal.maxStringLength()
            error('FIXS:mask', 'FIXS block %s: ego id "%s" is longer than %d characters.', blk, ids{k}, fixs.internal.maxStringLength());
        end
        p.EgoId(1:numel(ids{k}), k) = uint8(ids{k});
        p.EgoIdLength(k) = numel(ids{k});
    end
    egoText = orderText(ids);
    pinned = strtrim(m.EgoOrder);
    if ~isempty(pinned) && ~strcmp(pinned, egoText)
        if compiling
            error('FIXS:egoOrder', ['FIXS block %s: %s lists the egos as "%s", but this block''s ports are ' ...
                'in the order "%s". Rewire your vehicle models for the new order, then press "Update ego ' ...
                'order from config file" (Vehicles tab).'], blk, file, egoText, pinned);
        end
        note = [newline 'ego order changed: see the Vehicles tab'];
    end
    if p.SendPose && p.NumEgo > 1 && compiling
        error('FIXS:mask', ['FIXS block %s: "Pose input" works with one ego, because TrafficLayer places ' ...
            'one vehicle by pose. %s lists %d: %s.'], blk, file, p.NumEgo, egoText);
    end
    [p.MaxVehicles, vehNote] = maxVehicles(blk, m.MaxVehicles, cfg, file, compiling);
    note = [note vehNote];
    missing = setdiff({'positionX', 'positionY', 'heading'}, L(logical(p.FieldMask), 1));
    if p.SendPose && ~isempty(missing)
        if compiling
            error('FIXS:mask', 'FIXS block %s: "Pose input" is on, but %s does not list %s in VehicleMessageField.', ...
                blk, file, strjoin(missing, ', '));
        end
        note = sprintf('\nVehicleMessageField lacks %s', strjoin(missing, ', '));
    end
    if ~any(strcmp('acceleration', L(logical(p.FieldMask), 1)))
        if compiling && p.LeadTime > 0
            error('FIXS:mask', ['FIXS block %s: "Lead time" uses the ego''s acceleration, but %s does not ' ...
                'list acceleration in VehicleMessageField.'], blk, file);
        end
        note = [note newline 'accelCmd is 0: no acceleration field'];
    end
elseif compiling
    error('FIXS:mask', 'FIXS block %s: config file not found: %s\nSet "Config file" in the block dialog (a relative path is taken from the model''s folder).', blk, file);
else
    note = sprintf('\nconfig not found');
end

% One message holds every subscribed vehicle at the longest strings TrafficLayer may send.
p.Capacity = 9 + p.MaxVehicles * fixs.internal.recordSizeMax(p.FieldMask, 255);
p.TxSize = max(1024, 9 + p.NumEgo * fixs.internal.recordSizeMax(p.FieldMask, fixs.internal.maxStringLength()));
egoLabel = 'ego';
if p.NumEgo > 1, egoLabel = 'egos'; end
p.Icon = sprintf('FIXS %s\n%s\n%s: %s\ntraffic vehicles: %d%s', fixs.version(), ...
    regexprep(transports{p.Transport}, ' \(.*', ''), egoLabel, egoText, p.MaxVehicles, note);
end

function pinEgoOrder(blk, report)
% The order the ports are wired for; left empty when the config cannot be read yet.
old = get_param(blk, 'EgoOrder');
order = '';
problem = '';
try
    file = resolvePath(blk, get_param(blk, 'ConfigFile'));
    if isfile(file)
        order = orderText(fixs.internal.readConfig(file).EgoIds);
    else
        problem = sprintf('Config file not found:%s%s', newline, file);
    end
catch e
    problem = e.message;
end
if ~report
    set_param(blk, 'EgoOrder', order);
elseif ~isempty(problem)
    warndlg(problem, 'FIXS ego order');
elseif strcmp(order, old)
    msgbox(sprintf('Ego order unchanged:%s%s', newline, order), 'FIXS ego order');
else
    set_param(blk, 'EgoOrder', order);
    msgbox(sprintf('Ego order updated:%s%s%s(was: %s)%sCheck that your vehicle models are wired in this order.', ...
        newline, order, newline, old, newline), 'FIXS ego order');
end
end

function s = orderText(ids)
if isempty(ids) || isempty(ids{1})
    s = 'first vehicle';
else
    s = strjoin(ids, ', ');
end
end

function [n, note] = maxVehicles(blk, setting, cfg, file, compiling)
s = strtrim(setting);
note = '';
if strcmpi(s, 'auto') || isempty(s)
    if isnan(cfg.AutoVehicles) && ~compiling   % the dialog may set Max traffic vehicles next
        n = 1;
        note = [newline 'set Max traffic vehicles'];
        return;
    elseif isnan(cfg.AutoVehicles)
        error('FIXS:mask', ['FIXS block %s: %s subscribes by radius, link or "all", so the number of ' ...
            'vehicles per step is not fixed. Set "Max traffic vehicles" (Vehicles tab).'], blk, file);
    end
    n = cfg.AutoVehicles;
else
    n = str2double(s);
    if ~(isscalar(n) && n >= 1 && n == round(n))
        error('FIXS:mask', 'FIXS block %s: "Max traffic vehicles" must be auto or a whole number of at least 1, got "%s".', blk, s);
    end
end
end

function setPosePort(blk, want)
% Input 3 is an Inport only while the pose is sent; otherwise a constant feeds the same line.
b = [blk '/pose'];
if want == strcmp(get_param(b, 'BlockType'), 'Inport')
    return;
end
pos = get_param(b, 'Position');
delete_line(blk, 'pose/1', 'Core/3');
delete_block(b);
if want
    add_block('built-in/Inport', b, 'Position', pos, 'Port', '3', 'PortDimensions', '4');
else
    add_block('built-in/Constant', b, 'Position', pos, 'Value', 'zeros(4,1)');
end
add_line(blk, 'pose/1', 'Core/3');
end

function k = pick(value, options)
k = find(strcmp(value, options), 1);
if isempty(k), k = 1; end
end

function tf = isLibrary(blk)
tf = strcmp(get_param(bdroot(blk), 'BlockDiagramType'), 'library');
end

function file = resolvePath(blk, name)
name = strtrim(name);
if isempty(name) || isAbsolute(name)
    file = name;
    return;
end
mdlFile = get_param(bdroot(blk), 'FileName');
if isempty(mdlFile)
    base = pwd;
else
    base = fileparts(mdlFile);
end
file = fullfile(base, name);
end

function tf = isAbsolute(name)
tf = ~isempty(regexp(name, '^([a-zA-Z]:[\\/]|[\\/]{2}|/)', 'once'));
end
