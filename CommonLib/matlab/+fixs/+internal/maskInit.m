function p = maskInit(blk, m)
%MASKINIT Parameters of the FIXS block from its mask values m and the config file they name.
%   Runs on every model update, so editing config.yaml takes effect on the next run.
%   Outside a compile (library open, model loading) a missing config only shows on the icon.
transports = {'Simulink (host PC)', 'dSPACE (ConfigurationDesk TCP)'};
sources = {'Input ports (vehicle model)', 'Ideal: equal to the command', 'First-order lag of the command'};
modes = {'Traffic desired speed', 'Look-ahead from actual speed'};

p.Transport = pick(m.Transport, transports);
p.EgoSource = pick(m.EgoSpeedSource, sources);
p.Mode = pick(m.SpeedCommandMode, modes);
p.StepSize = m.StepSize;
p.SampleTime = m.SampleTime;
p.InitialSpeed = m.InitialSpeed;
p.LookAheadTime = m.LookAheadTime;
p.SmoothWindow = max(1, round(m.SmoothWindow));
p.SpeedUpperBound = m.SpeedUpperBound;
p.LagTimeConstant = m.LagTimeConstant;
p.Log = double(strcmp(m.EnableLog, 'on'));
rgba = double(m.Color);
p.Color = sum(rgba(:)' .* [2^24 2^16 2^8 1]);
p.TxSize = 1024;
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
    ego = strtrim(m.EgoIdOverride);
    if isempty(ego)
        ego = cfg.EgoId;
    end
    if numel(ego) > fixs.internal.maxStringLength()
        error('FIXS:mask', 'FIXS block %s: ego id "%s" is longer than %d characters.', blk, ego, fixs.internal.maxStringLength());
    end
    p.EgoId(1:numel(ego)) = uint8(ego);
    p.EgoIdLength = numel(ego);
    egoText = ego;
    if isempty(ego), egoText = 'first vehicle'; end
    p.MaxVehicles = maxVehicles(blk, m.MaxVehicles, cfg, file);
    missing = setdiff({'positionX', 'positionY', 'heading'}, L(logical(p.FieldMask), 1));
    if p.SendPose && ~isempty(missing)
        if compiling
            error('FIXS:mask', 'FIXS block %s: "Pose input port" is on, but %s does not list %s in VehicleMessageField.', ...
                blk, file, strjoin(missing, ', '));
        end
        note = sprintf('\nVehicleMessageField lacks %s', strjoin(missing, ', '));
    end
elseif compiling
    error('FIXS:mask', 'FIXS block %s: config file not found: %s\nSet "Config file" in the block dialog (a relative path is taken from the model''s folder).', blk, file);
else
    note = sprintf('\nconfig not found');
end

% One message holds every subscribed vehicle at the longest strings TrafficLayer may send.
p.Capacity = 9 + p.MaxVehicles * fixs.internal.recordSizeMax(p.FieldMask, 255);
p.Icon = sprintf('FIXS %s\n%s\nego: %s   vehicles: %d%s', fixs.version(), ...
    regexprep(transports{p.Transport}, ' \(.*', ''), egoText, p.MaxVehicles, note);
end

function n = maxVehicles(blk, setting, cfg, file)
s = strtrim(setting);
if strcmpi(s, 'auto') || isempty(s)
    if isnan(cfg.AutoVehicles)
        error('FIXS:mask', ['FIXS block %s: %s subscribes by radius, link or "all", so the number of ' ...
            'vehicles per step is not fixed. Set "Max vehicles" in the block dialog.'], blk, file);
    end
    n = cfg.AutoVehicles;
else
    n = str2double(s);
    if ~(isscalar(n) && n >= 1 && n == round(n))
        error('FIXS:mask', 'FIXS block %s: "Max vehicles" must be auto or a positive integer, got "%s".', blk, s);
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
