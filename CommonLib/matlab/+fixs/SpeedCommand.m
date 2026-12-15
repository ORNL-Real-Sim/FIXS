classdef SpeedCommand < matlab.System
    %SPEEDCOMMAND Speed and acceleration command for the vehicle model from the traffic ego.
    %   Mode 1 (look-ahead): the actual speed advanced by LookAheadTime toward the traffic
    %   simulator's desired speed. Mode 2: the traffic simulator's desired speed as is.
    %   Until the ego is in the network the command holds InitialSpeed.

    properties (Nontunable)
        Mode = 2;
        StepSize = 0.1;          % traffic simulator step (s)
        InitialSpeed = 0;
        LookAheadTime = 0.1;
        SpeedUpperBound = 30;
        SmoothWindow = 1;        % moving-average points over the desired speed
    end

    properties (Access = private)
        tStart; started; tReceivePrev; accelPrev; lookAheadPrev; history; wasConnected;
    end

    methods
        function obj = SpeedCommand(varargin)
            setProperties(obj, nargin, varargin{:});
        end
    end

    methods (Access = protected)
        function setupImpl(obj)
            obj.history = zeros(max(1, round(obj.SmoothWindow)), 1);
            resetAll(obj);
        end

        function resetImpl(obj)
            resetAll(obj);
        end

        function [speedCmd, accelCmd] = stepImpl(obj, t, status, speedDesired, speedActual)
            connected = status.connected > 0.5;
            if obj.wasConnected && ~connected
                resetAll(obj);
            end
            obj.wasConnected = connected;
            if connected && status.simState > 0.5 && ~obj.started
                obj.tStart = t;
                obj.started = true;
            end
            tSim = t - obj.tStart;

            inNetwork = connected && obj.started && status.egoInNetwork > 0.5;
            if ~inNetwork
                speedCmd = obj.InitialSpeed;
                accelCmd = 0;
                return;
            end

            if obj.Mode == 2
                speedCmd = speedDesired;
                accelCmd = 0;
                return;
            end

            % Recompute only when a new traffic step has arrived; hold in between.
            tReceive = status.trafficTime;
            if tReceive >= 2 * obj.StepSize && abs(tReceive - obj.tReceivePrev) > 1e-5
                obj.tReceivePrev = tReceive;
                dtRem = obj.StepSize - mod(tSim, obj.StepSize);
                if dtRem < 1e-6
                    dtRem = obj.StepSize;
                end
                w = numel(obj.history);
                obj.history(1:w - 1) = obj.history(2:w);
                obj.history(w) = speedDesired;
                accel = min(max(-5, (mean(obj.history) - speedActual) / dtRem), 5);
                obj.accelPrev = accel;
                obj.lookAheadPrev = min(max(0, speedActual + obj.LookAheadTime * accel), obj.SpeedUpperBound);
            end
            speedCmd = obj.lookAheadPrev;
            accelCmd = obj.accelPrev;
        end

        function [s1, s2] = getOutputSizeImpl(~)
            s1 = [1 1]; s2 = [1 1];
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

    methods (Access = private)
        function resetAll(obj)
            obj.tStart = 0; obj.started = false; obj.tReceivePrev = 0;
            obj.accelPrev = 0; obj.lookAheadPrev = obj.InitialSpeed;
            obj.history(:) = 0; obj.wasConnected = false;
        end
    end
end
