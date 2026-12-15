classdef Pack < matlab.System
    %PACK Build the one-vehicle message this block sends back to TrafficLayer.
    %   The received ego record is echoed with speedDesired / accelerationDesired set
    %   to the vehicle model's actual speed and acceleration.

    properties (Nontunable)
        FieldMask = ones(1, 37);
        Color = 4278190335;      % RGBA packed as uint32 (default opaque red)
        TxSize = 1024;           % output width in bytes
    end

    methods
        function obj = Pack(varargin)
            setProperties(obj, nargin, varargin{:});
        end
    end

    methods (Access = protected)
        function [bytes, n] = stepImpl(obj, ego, speed, accel, trafficTime)
            v = ego;
            v.speedDesired = double(speed);
            v.accelerationDesired = double(accel);
            v.color = obj.Color;
            v.activeLaneChange = 0;
            bytes = zeros(obj.TxSize, 1, 'uint8');
            bytes(1) = uint8(1);   % simState
            bytes(2:5) = typecast(single(trafficTime), 'uint8');
            [bytes, pos] = fixs.internal.encodeVehicle(bytes, 13, v, obj.FieldMask);
            total = pos - 1;
            bytes(6:9) = typecast(uint32(total), 'uint8');
            bytes(10:11) = typecast(uint16(total - 9), 'uint8');
            bytes(12) = uint8(1);  % record type: vehicle
            n = total;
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
