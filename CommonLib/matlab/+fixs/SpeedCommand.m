classdef SpeedCommand < matlab.System
    %SPEEDCOMMAND Speed and acceleration command for each ego's vehicle model.
    %   accelCmd: the acceleration the traffic simulator planned for the ego from the speed
    %   last sent (its acceleration field). speedCmd: its desired speed + LeadTime * accelCmd,
    %   never below 0. Until an ego is in the network: InitialSpeed and 0.

    properties (Nontunable)
        InitialSpeed = 0;
        LeadTime = 0;
        NumEgo = 1;
    end

    methods
        function obj = SpeedCommand(varargin)
            setProperties(obj, nargin, varargin{:});
        end
    end

    methods (Access = protected)
        function [speedCmd, accelCmd] = stepImpl(obj, status, ego, egoIn)
            n = obj.NumEgo;
            speedCmd = obj.InitialSpeed * ones(n, 1);
            accelCmd = zeros(n, 1);
            if status.connected < 0.5
                return;
            end
            for k = 1:n
                if egoIn(k) > 0.5
                    accelCmd(k) = double(ego(k).acceleration);
                    speedCmd(k) = max(0, double(ego(k).speedDesired) + obj.LeadTime * accelCmd(k));
                end
            end
        end

        function [s1, s2] = getOutputSizeImpl(obj)
            s1 = [obj.NumEgo 1]; s2 = [obj.NumEgo 1];
        end

        function [d1, d2] = getOutputDataTypeImpl(~)
            d1 = 'double'; d2 = 'double';
        end

        function [f1, f2] = isOutputFixedSizeImpl(~)
            f1 = true; f2 = true;
        end

        function [c1, c2] = isOutputComplexImpl(~)
            c1 = false; c2 = false;
        end
    end
end
