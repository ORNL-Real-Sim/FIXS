function cfg = readConfig(file)
%READCONFIG What the FIXS block needs from config.yaml.
%   cfg.FieldMask    1xN, 1 per vehicleLayout() field in SimulationSetup.VehicleMessageField
%   cfg.IP, cfg.Port the subscription this client connects to (XilSetup, else ApplicationSetup)
%   cfg.EgoId        first id of that subscription ('' if none)
%   cfg.AutoVehicles vehicles per step when the subscription is by id only (radius 0), else NaN
%   cfg.Section      'XilSetup' or 'ApplicationSetup'
y = fixs.internal.readYaml(file);
L = fixs.internal.vehicleLayout();

sim = getField(y, 'SimulationSetup', struct());
if isfield(sim, 'VehicleMessageField') && ~isempty(sim.VehicleMessageField)
    fields = asCellstr(sim.VehicleMessageField);
else
    % TrafficLayer's default when the key is absent (ConfigHelper.cpp); its list spells
    % accelerationDesired wrong, so that field is not sent and is left out here too.
    fields = {'id', 'type', 'speed', 'positionX', 'positionY', 'positionZ', 'heading', 'color', ...
        'linkId', 'laneId', 'distanceTravel', 'acceleration', 'speedDesired', 'hasPrecedingVehicle', ...
        'precedingVehicleId', 'precedingVehicleDistance', 'precedingVehicleSpeed', 'signalLightDistance', ...
        'signalLightColor', 'speedLimit', 'speedLimitNext', 'speedLimitChangeDistance', 'linkIdNext', ...
        'grade', 'activeLaneChange', 'signalLightId', 'signalLightHeadId', 'lightIndicators'};
end
unknown = setdiff(fields, L(:, 1));
if ~isempty(unknown)
    error('FIXS:config', '%s: VehicleMessageField has unknown field(s): %s.\nKnown fields: %s', ...
        file, strjoin(unknown, ', '), strjoin(L(:, 1)', ', '));
end
cfg.FieldMask = double(ismember(L(:, 1)', fields));

xil = getField(y, 'XilSetup', struct());
app = getField(y, 'ApplicationSetup', struct());
if isTrue(getField(xil, 'EnableXil', false))
    cfg.Section = 'XilSetup';
    subs = getField(xil, 'VehicleSubscription', {});
elseif isTrue(getField(app, 'EnableApplicationLayer', false))
    cfg.Section = 'ApplicationSetup';
    subs = getField(app, 'VehicleSubscription', {});
else
    error('FIXS:config', '%s: enable XilSetup.EnableXil or ApplicationSetup.EnableApplicationLayer.', file);
end
if isstruct(subs), subs = num2cell(subs); end
if isempty(subs)
    error('FIXS:config', '%s: %s.VehicleSubscription is empty; the block needs one to connect to.', file, cfg.Section);
end

sub = pickSubscription(subs, y, file, cfg.Section);
cfg.IP = firstString(getField(sub, 'ip', '127.0.0.1'));
cfg.Port = firstNumber(getField(sub, 'port', NaN));
if isnan(cfg.Port)
    error('FIXS:config', '%s: the %s subscription has no port.', file, cfg.Section);
end
attr = getField(sub, 'attribute', struct());
ids = asCellstr(getField(attr, 'id', {}));
cfg.EgoId = '';
if ~isempty(ids)
    cfg.EgoId = ids{1};
end
radius = cell2mat(cellfun(@double, asCell(getField(attr, 'radius', {0})), 'UniformOutput', false));
byIdOnly = ~isempty(ids) && all(radius == 0) && ~isfield(attr, 'all') ...
    && ismember(lower(firstString(getField(sub, 'type', 'ego'))), {'ego', 'vehicle'});
if byIdOnly
    cfg.AutoVehicles = numel(ids);
else
    cfg.AutoVehicles = NaN;
end
end

function sub = pickSubscription(subs, y, file, section)
% One subscription, or two when CarMaker takes the other (the legacy CarMaker-for-Simulink case).
if numel(subs) == 1
    sub = subs{1};
    return;
end
cm = getField(y, 'CarMakerSetup', struct());
if numel(subs) == 2 && isfield(cm, 'CarMakerPort')
    for k = 1:2
        if firstNumber(getField(subs{k}, 'port', NaN)) ~= double(cm.CarMakerPort)
            sub = subs{k};
            return;
        end
    end
end
error('FIXS:config', ['%s: %s has %d vehicle subscriptions; the block supports one ' ...
    '(or two when CarMakerSetup.CarMakerPort names the other).'], file, section, numel(subs));
end

function v = getField(s, name, default)
if isstruct(s) && isfield(s, name) && ~isempty(s.(name))
    v = s.(name);
else
    v = default;
end
end

function tf = isTrue(v)
tf = (islogical(v) || isnumeric(v)) && isscalar(v) && v ~= 0 ...
    || ischar(v) && any(strcmpi(v, {'true', 'yes', 'on', '1'}));
end

function c = asCell(v)
if iscell(v), c = v; else, c = {v}; end
end

function c = asCellstr(v)
c = cellfun(@(x) num2strIfNeeded(x), asCell(v), 'UniformOutput', false);
end

function s = num2strIfNeeded(x)
if ischar(x), s = x; elseif islogical(x), s = mat2str(x); else, s = num2str(x); end
end

function s = firstString(v)
c = asCellstr(v);
if isempty(c), s = ''; else, s = c{1}; end
end

function n = firstNumber(v)
c = asCell(v);
if isempty(c), n = NaN; elseif ischar(c{1}), n = str2double(c{1}); else, n = double(c{1}); end
end
