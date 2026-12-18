classdef FlightMode < Simulink.IntEnumType
%FLIGHTMODE Enumeração dos estados de missão do software de bordo Andorinha VTVL.
%   Utilizada em GuidanceCmdBus.flight_mode entre Guidance, Control e Telemetria.

    enumeration
        IDLE(0)
        PREFLIGHT(1)
        ARMED(2)
        TAKEOFF(3)
        HOVER(4)
        DESCENT(5)
        FLARE(6)
        TOUCHDOWN(7)
        ABORT(8)
    end

    methods (Static)
        function defaultVal = getDefaultValue()
            defaultVal = FlightMode.IDLE;
        end

        function flag = addClassNameToEnumNames()
            flag = false;
        end
    end
end
