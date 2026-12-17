classdef Pack < matlab.System
    %PACK Build the message this block sends back to TrafficLayer: one record per ego.
    %   Each received ego record is echoed with speed / acceleration and speedDesired /
    %   accelerationDesired set to the vehicle model's actual values. With SendPose (one ego),
    %   its position and heading come from the pose input [x; y; z; heading] in FIXS wire terms.

    properties (Nontunable)
        FieldMask = ones(1, 37);
        Color = 4278190335;      % RGBA packed as uint32 (default opaque red)
        TxSize = 1024;           % output width in bytes
        SendPose = false;
        EgoId = zeros(50, 1, 'uint8');   % one column per ego id
        EgoIdLength = 0;
    end

    methods
        function obj = Pack(varargin)
            setProperties(obj, nargin, varargin{:});
        end
    end

    methods (Access = protected)
        function [bytes, n] = stepImpl(obj, ego, speed, accel, trafficTime, pose)
            bytes = zeros(obj.TxSize, 1, 'uint8');
            bytes(1) = uint8(1);   % simState
            bytes(2:5) = typecast(single(trafficTime), 'uint8');
            pos = 10;
            for k = 1:numel(obj.EgoIdLength)
                v = ego(k);
                v.speed = double(speed(k));
                v.acceleration = double(accel(k));
                v.speedDesired = double(speed(k));
                v.accelerationDesired = double(accel(k));
                v.color = obj.Color;
                v.activeLaneChange = 0;
                if obj.SendPose
                    v.positionX = double(pose(1));
                    v.positionY = double(pose(2));
                    v.positionZ = double(pose(3));
                    v.heading = double(pose(4));
                    % The ego must be named even before TrafficLayer has sent it back.
                    if obj.EgoIdLength(k) > 0
                        v.id = obj.EgoId(:, k);
                        v.idLength = obj.EgoIdLength(k);
                    end
                end
                [bytes, next] = fixs.internal.encodeVehicle(bytes, pos + 3, v, obj.FieldMask);
                bytes(pos:pos + 1) = typecast(uint16(next - pos), 'uint8');
                bytes(pos + 2) = uint8(1);  % record type: vehicle
                pos = next;
            end
            n = pos - 1;
            bytes(6:9) = typecast(uint32(n), 'uint8');
        end

        function validateInputsImpl(obj, ~, speed, accel, ~, ~)
            n = numel(obj.EgoIdLength);
            if numel(speed) ~= n || numel(accel) ~= n
                error('FIXS:egoCount', ['FIXS block: speed and accel need one element per ego (%d, in the ' ...
                    'order on the block icon); got %d and %d.'], n, numel(speed), numel(accel));
            end
        end

        function [s1, s2] = getOutputSizeImpl(obj)
            s1 = [obj.TxSize 1]; s2 = [1 1];
        end

        function [d1, d2] = getOutputDataTypeImpl(~)
            d1 = 'uint8'; d2 = 'double';
        end

        function [f1, f2] = isOutputFixedSizeImpl(~)
            f1 = true; f2 = true;
        end

        function [c1, c2] = isOutputComplexImpl(~)
            c1 = false; c2 = false;
        end
    end
end
