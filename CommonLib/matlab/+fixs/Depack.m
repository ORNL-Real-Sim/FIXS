classdef Depack < matlab.System
    %DEPACK Turn the TrafficLayer byte stream into the egos, a traffic array and a status bus.
    %   The input may be a whole message (host socket) or any slice of the TCP stream
    %   (dSPACE): messages are reassembled here, so both transports share this code.
    %   Ego k is the vehicle whose id is column k of EgoId; it holds its last record while absent.
    %   Vehicle records that do not fit Capacity or MaxVehicles are counted in nDropped.

    properties (Nontunable)
        FieldMask = ones(1, 37);             % 1 per vehicleLayout() field on the wire
        MaxVehicles = 1;                     % rows of the traffic output
        EgoId = zeros(50, 1, 'uint8');       % one column per ego id
        EgoIdLength = 0;                     % per ego; 0 (one ego only) takes the first vehicle
        Capacity = 4096;                     % bytes of one reassembled message
    end

    properties (Access = private)
        buf; hdr; hk; rh; rk; phase; remaining; stored; bodyLeft; keep;
        ego; traffic; nVeh; simState; tTraffic; egoIn; nDropped; connected;
    end

    methods
        function obj = Depack(varargin)
            setProperties(obj, nargin, varargin{:});
        end
    end

    methods (Access = protected)
        function setupImpl(obj)
            obj.buf = zeros(obj.Capacity, 1, 'uint8');
            obj.hdr = zeros(9, 1, 'uint8');
            obj.rh = zeros(3, 1, 'uint8');
            resetAll(obj);
        end

        function resetImpl(obj)
            resetAll(obj);
        end

        function [ego, traffic, status, egoIn] = stepImpl(obj, bytes, n, connState, droppedUpstream)
            connected = abs(double(connState) - 3) < 1e-5;
            newData = false;
            if ~connected
                if obj.connected
                    resetAll(obj);   % a reconnect starts from a clean state (#85)
                end
            else
                nIn = min(round(double(n)), numel(bytes));
                i = 1;
                while i <= nIn
                    [i, done] = consume(obj, bytes, i, nIn);
                    if done
                        decodeFrame(obj);
                        newData = true;
                    end
                end
            end
            obj.connected = connected;
            ego = obj.ego;
            egoIn = double(obj.egoIn);
            traffic = obj.traffic;
            status = struct('connected', double(connected), 'connectionState', double(connState), ...
                'simState', obj.simState, 'trafficTime', obj.tTraffic, 'nVeh', obj.nVeh, ...
                'nEgoInNetwork', sum(double(obj.egoIn)), 'newData', double(newData), ...
                'nDropped', obj.nDropped + double(droppedUpstream));
        end

        function [s1, s2, s3, s4] = getOutputSizeImpl(obj)
            n = numel(obj.EgoIdLength);
            s1 = [n 1]; s2 = [obj.MaxVehicles 1]; s3 = [1 1]; s4 = [n 1];
        end

        function [d1, d2, d3, d4] = getOutputDataTypeImpl(~)
            d1 = 'FixsVehBus'; d2 = 'FixsVehBus'; d3 = 'FixsStatusBus'; d4 = 'double';
        end

        function [f1, f2, f3, f4] = isOutputFixedSizeImpl(~)
            f1 = true; f2 = true; f3 = true; f4 = true;
        end

        function [c1, c2, c3, c4] = isOutputComplexImpl(~)
            c1 = false; c2 = false; c3 = false; c4 = false;
        end

        function n = getNumInputsImpl(~)
            n = 4;
        end
    end

    methods (Access = private)
        function resetAll(obj)
            obj.hk = 0; obj.rk = 0; obj.phase = 0;
            obj.remaining = 0; obj.stored = 0; obj.bodyLeft = 0; obj.keep = false;
            obj.ego = repmat(fixs.internal.emptyVehicle(), numel(obj.EgoIdLength), 1);
            obj.traffic = repmat(fixs.internal.emptyVehicle(), obj.MaxVehicles, 1);
            obj.nVeh = 0; obj.simState = 0; obj.tTraffic = 0; obj.egoIn = false(numel(obj.EgoIdLength), 1);
            obj.nDropped = 0; obj.connected = false;
        end

        function [i, done] = consume(obj, bytes, i, nIn)
            % Advance the reassembly over bytes(i:nIn); stop as soon as one message is complete.
            done = false;
            while i <= nIn && ~done
                switch obj.phase
                    case 0  % 9-byte message header
                        obj.hk = obj.hk + 1;
                        obj.hdr(obj.hk) = bytes(i);
                        i = i + 1;
                        if obj.hk == 9
                            obj.hk = 0;
                            total = double(typecast(obj.hdr(6:9), 'uint32'));
                            obj.buf(1:9) = obj.hdr;
                            obj.stored = 9;
                            obj.remaining = total - 9;
                            if obj.remaining == 0
                                done = finishMessage(obj);
                            elseif obj.remaining > 0
                                obj.phase = 1;
                            end
                        end
                    case 1  % 3-byte record header: uint16 size (header included) + uint8 type
                        obj.rk = obj.rk + 1;
                        obj.rh(obj.rk) = bytes(i);
                        i = i + 1;
                        if obj.rk == 3
                            obj.rk = 0;
                            sz = double(typecast(obj.rh(1:2), 'uint16'));
                            if sz < 3 || sz > obj.remaining
                                obj.phase = 0;   % corrupt framing: drop the message, read a header next
                            else
                                obj.remaining = obj.remaining - sz;
                                isVeh = obj.rh(3) == 1;
                                obj.keep = isVeh && obj.stored + sz <= obj.Capacity;
                                if isVeh && ~obj.keep
                                    obj.nDropped = obj.nDropped + 1;
                                end
                                if obj.keep
                                    obj.buf(obj.stored + 1:obj.stored + 3) = obj.rh;
                                    obj.stored = obj.stored + 3;
                                end
                                obj.bodyLeft = sz - 3;
                                if obj.bodyLeft == 0
                                    done = endRecord(obj);
                                else
                                    obj.phase = 2;
                                end
                            end
                        end
                    otherwise  % record body
                        m = min(obj.bodyLeft, nIn - i + 1);
                        if obj.keep
                            if coder.target('MATLAB')
                                obj.buf(obj.stored + 1:obj.stored + m) = bytes(i:i + m - 1);
                            else
                                for j = 1:m
                                    obj.buf(obj.stored + j) = bytes(i + j - 1);
                                end
                            end
                            obj.stored = obj.stored + m;
                        end
                        i = i + m;
                        obj.bodyLeft = obj.bodyLeft - m;
                        if obj.bodyLeft == 0
                            done = endRecord(obj);
                        end
                end
            end
        end

        function done = endRecord(obj)
            if obj.remaining == 0
                done = finishMessage(obj);
            else
                obj.phase = 1;
                done = false;
            end
        end

        function done = finishMessage(obj)
            obj.buf(6:9) = typecast(uint32(obj.stored), 'uint8');
            obj.phase = 0;
            done = true;
        end

        function decodeFrame(obj)
            obj.simState = double(obj.buf(1));
            obj.tTraffic = double(typecast(obj.buf(2:5), 'single'));
            traffic = repmat(fixs.internal.emptyVehicle(), obj.MaxVehicles, 1);
            nVeh = 0;
            egoFound = false(numel(obj.EgoIdLength), 1);
            p = 10;
            while p + 2 <= obj.stored
                sz = double(typecast(obj.buf(p:p + 1), 'uint16'));
                if sz < 3 || p + sz - 1 > obj.stored
                    break;
                end
                [v, ok] = fixs.internal.decodeVehicle(fixs.internal.emptyVehicle(), ...
                    obj.buf, p + 3, p + sz - 1, obj.FieldMask);
                if ok
                    if nVeh < obj.MaxVehicles
                        nVeh = nVeh + 1;
                        traffic(nVeh) = v;
                    else
                        obj.nDropped = obj.nDropped + 1;
                    end
                    for k = 1:numel(obj.EgoIdLength)
                        if ~egoFound(k) && isEgo(obj, v, k)
                            obj.ego(k) = v;
                            egoFound(k) = true;
                        end
                    end
                end
                p = p + sz;
            end
            obj.traffic = traffic;
            obj.nVeh = nVeh;
            obj.egoIn = egoFound;
        end

        function tf = isEgo(obj, v, k)
            n = obj.EgoIdLength(k);
            if n == 0
                tf = true;
                return;
            end
            tf = v.idLength == n;
            for j = 1:n
                tf = tf && v.id(j) == obj.EgoId(j, k);
            end
        end
    end
end
