classdef StepTrigger < matlab.System
    %STEPTRIGGER Send trigger for the dSPACE transport: once per traffic step, after a new message.
    %   Fires when both the model clock and the traffic time have advanced one StepSize.
    %   The reference times reset on disconnect so a reconnect triggers again (#85).

    properties (Nontunable)
        StepSize = 0.1;
    end

    properties (Access = private)
        tPrev; tTrafficPrev;
    end

    methods
        function obj = StepTrigger(varargin)
            setProperties(obj, nargin, varargin{:});
        end
    end

    methods (Access = protected)
        function setupImpl(obj)
            obj.tPrev = 0; obj.tTrafficPrev = 0;
        end

        function resetImpl(obj)
            obj.tPrev = 0; obj.tTrafficPrev = 0;
        end

        function trigger = stepImpl(obj, t, status)
            trigger = 0;
            if status.connected < 0.5
                obj.tPrev = 0; obj.tTrafficPrev = 0;
                return;
            end
            if status.simState > 0.5 && t >= obj.tPrev + obj.StepSize - 1e-5 ...
                    && status.trafficTime >= obj.tTrafficPrev + obj.StepSize - 1e-3
                obj.tPrev = t;
                obj.tTrafficPrev = status.trafficTime;
                trigger = 1;
            end
        end

        function s = getOutputSizeImpl(~), s = [1 1]; end
        function d = getOutputDataTypeImpl(~), d = 'double'; end
        function f = isOutputFixedSizeImpl(~), f = true; end
        function c = isOutputComplexImpl(~), c = false; end
    end
end
