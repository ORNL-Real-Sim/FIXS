classdef TestFixsCodec < matlab.unittest.TestCase
    % Message encode/decode, stream reassembly and config reading of CommonLib/matlab/+fixs.
    % Run: matlab -batch "addpath('CommonLib/matlab'); runtests('tests/Matlab')"

    methods (TestClassSetup)
        function addFixsPath(tc)
            root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
            tc.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, 'CommonLib', 'matlab')));
        end
    end

    methods (Test)
        function roundTripAllFields(tc)
            mask = ones(1, 37);
            v = sampleVehicle('veh_7', 12.5);
            [buf, pos] = fixs.internal.encodeVehicle(zeros(2000, 1, 'uint8'), 1, v, mask);
            [w, ok] = fixs.internal.decodeVehicle(fixs.internal.emptyVehicle(), buf, 1, pos - 1, mask);
            tc.verifyTrue(ok);
            tc.verifyEqual(w, v, 'AbsTol', 1e-5);
        end

        function roundTripSubsetLeavesOthersEmpty(tc)
            L = fixs.internal.vehicleLayout();
            mask = double(ismember(L(:, 1)', {'id', 'speed', 'speedDesired', 'lightIndicators'}));
            v = sampleVehicle('ego', 3);
            [buf, pos] = fixs.internal.encodeVehicle(zeros(2000, 1, 'uint8'), 1, v, mask);
            [w, ok] = fixs.internal.decodeVehicle(fixs.internal.emptyVehicle(), buf, 1, pos - 1, mask);
            tc.verifyTrue(ok);
            tc.verifyEqual(w.speed, v.speed, 'AbsTol', 1e-5);
            tc.verifyEqual(w.lightIndicators, v.lightIndicators);
            tc.verifyEqual(w.positionX, 0);
            tc.verifyEqual(w.typeLength, 0);
        end

        function truncatedBodyIsRejected(tc)
            mask = ones(1, 37);
            [buf, pos] = fixs.internal.encodeVehicle(zeros(2000, 1, 'uint8'), 1, sampleVehicle('a', 1), mask);
            [~, ok] = fixs.internal.decodeVehicle(fixs.internal.emptyVehicle(), buf, 1, pos - 5, mask);
            tc.verifyFalse(ok);
        end

        function wholeMessage(tc)
            mask = ones(1, 37);
            msg = message(mask, {sampleVehicle('car1', 1), sampleVehicle('ego', 2), sampleVehicle('car3', 3)});
            d = depack(mask, 'ego', 5, 1e5);
            [ego, traffic, st] = d(padTo(msg, 4096), numel(msg), 3, 0);
            tc.verifyEqual(st.nVeh, 3);
            tc.verifyEqual(st.newData, 1);
            tc.verifyEqual(st.nEgoInNetwork, 1);
            tc.verifyEqual(ego.speed, 2, 'AbsTol', 1e-6);
            tc.verifyEqual(traffic(3).speed, 3, 'AbsTol', 1e-6);
            tc.verifyEqual(traffic(4).idLength, 0);
            tc.verifyEqual(st.trafficTime, 42.5, 'AbsTol', 1e-4);
        end

        function arbitraryChunksGiveTheSameResult(tc)
            mask = ones(1, 37);
            msg = [message(mask, {sampleVehicle('ego', 4), sampleVehicle('x', 5)}); ...
                   message(mask, {sampleVehicle('x', 6), sampleVehicle('ego', 7)})];
            d = depack(mask, 'ego', 2, 1e5);
            rng(1);
            i = 1; frames = 0;
            while i <= numel(msg)
                n = min(randi(37), numel(msg) - i + 1);
                [ego, ~, st] = d(padTo(msg(i:i + n - 1), 64), n, 3, 0);
                frames = frames + st.newData;
                i = i + n;
            end
            tc.verifyEqual(frames, 2);
            tc.verifyEqual(ego.speed, 7, 'AbsTol', 1e-6);
            tc.verifyEqual(st.nDropped, 0);
        end

        function moreVehiclesThanRowsAreCounted(tc)
            mask = ones(1, 37);
            msg = message(mask, {sampleVehicle('a', 1), sampleVehicle('b', 2), sampleVehicle('ego', 3)});
            d = depack(mask, 'ego', 2, 1e5);
            [ego, traffic, st] = d(msg, numel(msg), 3, 0);
            tc.verifyEqual(st.nVeh, 2);
            tc.verifyEqual(st.nDropped, 1);
            tc.verifyEqual(ego.speed, 3, 'AbsTol', 1e-6);   % the ego is found even past MaxVehicles
            tc.verifyEqual(traffic(2).speed, 2, 'AbsTol', 1e-6);
        end

        function capacityOverflowKeepsWholeRecords(tc)
            mask = ones(1, 37);
            vs = {sampleVehicle('a', 1), sampleVehicle('b', 2), sampleVehicle('c', 3)};
            msg = message(mask, vs);
            one = numel(message(mask, vs(1)));
            d = depack(mask, '', 3, one + 10);   % room for one record only
            [~, traffic, st] = d(msg, numel(msg), 3, 0);
            tc.verifyEqual(st.nVeh, 1);
            tc.verifyEqual(st.nDropped, 2);
            tc.verifyEqual(traffic(1).speed, 1, 'AbsTol', 1e-6);
        end

        function nonVehicleRecordsAreSkipped(tc)
            mask = ones(1, 37);
            veh = message(mask, {sampleVehicle('ego', 9)});
            tls = uint8([7; 0; 2; 1; 2; 3; 4]);      % a 7-byte type-2 record
            body = [tls; veh(10:end)];
            msg = [veh(1:5); typecast(uint32(9 + numel(body)), 'uint8')'; body];
            d = depack(mask, 'ego', 1, 1e5);
            [ego, ~, st] = d(msg, numel(msg), 3, 0);
            tc.verifyEqual(st.nVeh, 1);
            tc.verifyEqual(ego.speed, 9, 'AbsTol', 1e-6);
            tc.verifyEqual(st.nDropped, 0);
        end

        function emptyMessageMeansEgoNotInNetwork(tc)
            mask = ones(1, 37);
            d = depack(mask, 'ego', 1, 1e5);
            m1 = message(mask, {sampleVehicle('ego', 1)});
            d(m1, numel(m1), 3, 0);
            m0 = message(mask, {});
            [~, ~, st] = d(m0, numel(m0), 3, 0);
            tc.verifyEqual(st.nEgoInNetwork, 0);
            tc.verifyEqual(st.nVeh, 0);
        end

        function disconnectResets(tc)
            mask = ones(1, 37);
            d = depack(mask, 'ego', 1, 1e5);
            m1 = message(mask, {sampleVehicle('ego', 1)});
            d(m1(1:20), 20, 3, 0);                  % half a message, then the link drops
            d(m1, 0, 0, 0);
            [ego, ~, st] = d(m1, numel(m1), 3, 0);  % a whole message after reconnect parses
            tc.verifyEqual(st.newData, 1);
            tc.verifyEqual(ego.speed, 1, 'AbsTol', 1e-6);
        end

        function packIsReadByDepack(tc)
            L = fixs.internal.vehicleLayout();
            mask = double(ismember(L(:, 1)', {'id', 'type', 'speed', 'speedDesired', 'accelerationDesired', 'color'}));
            p = fixs.Pack('FieldMask', mask, 'Color', 255);
            [bytes, n] = p(sampleVehicle('ego', 5), 11, -1.5, 3.2, zeros(4, 1));
            d = depack(mask, 'ego', 1, 1e5);
            [ego, ~, st] = d(bytes, n, 3, 0);
            tc.verifyEqual(st.newData, 1);
            tc.verifyEqual(ego.speedDesired, 11, 'AbsTol', 1e-6);
            tc.verifyEqual(ego.accelerationDesired, -1.5, 'AbsTol', 1e-6);
            tc.verifyEqual(ego.color, 255);
            tc.verifyEqual(st.trafficTime, 3.2, 'AbsTol', 1e-5);
        end

        function packSendsPoseUnderTheEgoId(tc)
            L = fixs.internal.vehicleLayout();
            mask = double(ismember(L(:, 1)', {'id', 'speed', 'speedDesired', 'positionX', 'positionY', 'positionZ', 'heading'}));
            id = zeros(50, 1, 'uint8');
            id(1:5) = uint8('egoCm');
            p = fixs.Pack('FieldMask', mask, 'SendPose', true, 'EgoId', id, 'EgoIdLength', 5);
            % Before TrafficLayer has sent the ego, the echoed record is empty.
            [bytes, n] = p(fixs.internal.emptyVehicle(), 7, 0, 1, [120.5; -3.25; 0.5; 270]);
            d = depack(mask, 'egoCm', 1, 1e5);
            [ego, ~, st] = d(bytes, n, 3, 0);
            tc.verifyEqual(st.nEgoInNetwork, 1);
            tc.verifyEqual([ego.positionX ego.positionY ego.positionZ ego.heading], [120.5 -3.25 0.5 270], 'AbsTol', 1e-4);
            tc.verifyEqual([ego.speed ego.speedDesired], [7 7], 'AbsTol', 1e-6);
        end

        function egosComeOutInTheOrderOfTheirIds(tc)
            mask = ones(1, 37);
            msg = message(mask, {sampleVehicle('a', 1), sampleVehicle('x', 2), sampleVehicle('b', 3)});
            d = depack(mask, {'b', 'a', 'c'}, 5, 1e5);
            [ego, ~, st, egoIn] = d(msg, numel(msg), 3, 0);
            tc.verifyEqual([ego.speed]', [3; 1; 0], 'AbsTol', 1e-6);
            tc.verifyEqual(egoIn, [1; 1; 0]);
            tc.verifyEqual(st.nEgoInNetwork, 2);
        end

        function packSendsOneRecordPerEgo(tc)
            L = fixs.internal.vehicleLayout();
            mask = double(ismember(L(:, 1)', {'id', 'speed', 'speedDesired', 'acceleration'}));
            [id, n] = ids({'a', 'b'});
            p = fixs.Pack('FieldMask', mask, 'EgoId', id, 'EgoIdLength', n);
            egos = [sampleVehicle('a', 0); sampleVehicle('b', 0)];
            [bytes, nb] = p(egos, [4; 6], [0.5; -0.5], 1, zeros(4, 1));
            d = depack(mask, {'a', 'b'}, 2, 1e5);
            [ego, ~, st] = d(bytes, nb, 3, 0);
            tc.verifyEqual(st.nVeh, 2);
            tc.verifyEqual([ego.speedDesired]', [4; 6], 'AbsTol', 1e-6);
            tc.verifyEqual([ego.acceleration]', [0.5; -0.5], 'AbsTol', 1e-6);
            q = fixs.Pack('FieldMask', mask, 'EgoId', id, 'EgoIdLength', n);
            tc.verifyError(@() q(egos, [4; 6; 8], [0; 0; 0], 1, zeros(4, 1)), 'FIXS:egoCount');
        end

        function speedCommandHoldsEgosNotYetInTheNetwork(tc)
            sc = fixs.SpeedCommand('InitialSpeed', 3, 'NumEgo', 2);
            st = struct('connected', 1, 'simState', 1, 'trafficTime', 1, 'nEgoInNetwork', 1);
            egos = [sampleVehicle('a', 0); sampleVehicle('b', 0)];
            egos(1).speedDesired = 12;
            egos(1).acceleration = 2;
            egos(2).speedDesired = 15;
            [v, a] = sc(st, egos, [1; 0]);
            tc.verifyEqual(v, [12; 3]);
            tc.verifyEqual(a, [2; 0]);
        end

        function speedCommandLeadsByThePlannedAcceleration(tc)
            % accelCmd is the planned acceleration; speedCmd = desired + lead * accelCmd, never below 0
            sc = fixs.SpeedCommand('LeadTime', 0.5, 'NumEgo', 2);
            st = struct('connected', 1, 'simState', 1, 'trafficTime', 1, 'nEgoInNetwork', 2);
            egos = [sampleVehicle('a', 0); sampleVehicle('b', 0)];
            egos(1).speedDesired = 10; egos(1).acceleration = 2.6;
            egos(2).speedDesired = 0.5; egos(2).acceleration = -4.5;
            [v, a] = sc(st, egos, [1; 1]);
            tc.verifyEqual(v, [11.3; 0], 'AbsTol', 1e-6);
            tc.verifyEqual(a, [2.6; -4.5], 'AbsTol', 1e-6);
            st.connected = 0;
            [v, a] = sc(st, egos, [1; 1]);
            tc.verifyEqual([v a], zeros(2, 2));
        end

        function configEgoOnlyIsOneVehicle(tc)
            cfg = fixs.internal.readConfig(echoConfig('config_ego_only.yaml'));
            tc.verifyEqual(cfg.AutoVehicles, 1);
            tc.verifyEqual(cfg.EgoIds, {'ego'});
            tc.verifyEqual(cfg.Port, 2444);
            L = fixs.internal.vehicleLayout();
            tc.verifyEqual(L(cfg.FieldMask == 1, 1)', {'id', 'type', 'vehicleClass', 'speed', 'acceleration', 'speedDesired'});
        end

        function configRadiusNeedsAMaximum(tc)
            cfg = fixs.internal.readConfig(echoConfig('config_radius.yaml'));
            tc.verifyTrue(isnan(cfg.AutoVehicles));
        end

        function unknownFieldIsAnError(tc)
            f = [tempname '.yaml'];
            fid = fopen(f, 'w');
            fprintf(fid, 'SimulationSetup:\n  VehicleMessageField: [id, speeed]\nApplicationSetup:\n  EnableApplicationLayer: true\n  VehicleSubscription:\n  - type: ego\n    attribute: {id: [ego], radius: [0]}\n    ip: [127.0.0.1]\n    port: [1]\n');
            fclose(fid);
            tc.verifyError(@() fixs.internal.readConfig(f), 'FIXS:config');
            delete(f);
        end
    end
end

function v = sampleVehicle(id, speed)
v = fixs.internal.emptyVehicle();
L = fixs.internal.vehicleLayout();
for k = 1:size(L, 1)
    switch L{k, 2}
        case 's'
            s = sprintf('%s_%d', L{k, 1}(1:min(4, end)), k);
            v.(L{k, 1})(1:numel(s)) = uint8(s);
            v.([L{k, 1} 'Length']) = numel(s);
        case 'f', v.(L{k, 1}) = k + 0.25;
        case 'I', v.(L{k, 1}) = 4000000000;
        case 'i', v.(L{k, 1}) = -k;
        case 'H', v.(L{k, 1}) = 9;
        case 'b', v.(L{k, 1}) = -1;
    end
end
v.id(:) = 0;
v.id(1:numel(id)) = uint8(id);
v.idLength = numel(id);
v.speed = speed;
end

function msg = message(mask, vehicles)
% A TrafficLayer message: 9-byte header, then one length-prefixed record per vehicle.
body = zeros(0, 1, 'uint8');
for k = 1:numel(vehicles)
    [buf, pos] = fixs.internal.encodeVehicle(zeros(2000, 1, 'uint8'), 4, vehicles{k}, mask);
    buf(1:2) = typecast(uint16(pos - 1), 'uint8');
    buf(3) = 1;
    body = [body; buf(1:pos - 1)]; %#ok<AGROW>
end
msg = [uint8(1); typecast(single(42.5), 'uint8')'; typecast(uint32(9 + numel(body)), 'uint8')'; body];
end

function d = depack(mask, egoIds, maxVeh, capacity)
[id, n] = ids(egoIds);
d = fixs.Depack('FieldMask', mask, 'MaxVehicles', maxVeh, 'EgoId', id, ...
    'EgoIdLength', n, 'Capacity', capacity);
end

function [id, n] = ids(names)
% One column per ego id, as the block passes them.
names = cellstr(names);
id = zeros(50, numel(names), 'uint8');
n = zeros(1, numel(names));
for k = 1:numel(names)
    id(1:numel(names{k}), k) = uint8(names{k});
    n(k) = numel(names{k});
end
end

function b = padTo(b, n)
b = [b; zeros(n - numel(b), 1, 'uint8')];
end

function f = echoConfig(name)
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
f = fullfile(root, 'tests', 'Python', 'SimpleEchoClient', name);
end
