function [simOut, metrics, data] = run_flight_test(plotResults, enable3D, mode, windSeed)
%RUN_FLIGHT_TEST Atalho rápido para o ensaio de referência em 4 fases (ou hover).
%   Encaminha diretamente para run_scenario("flight_test" | "hover", ...).
%
%   Utilização simples:
%     run_flight_test()                      % gráficos + animação 3D
%     run_flight_test(false, false)          % corrida rápida sem gráficos/3D
%     run_flight_test(true, false, "hover")  % modo hover calmo sem janela 3D

    if nargin < 1 || isempty(plotResults), plotResults = true;      end
    if nargin < 2 || isempty(enable3D),    enable3D    = true;      end
    if nargin < 3 || isempty(mode),        mode        = "mission"; end
    if nargin < 4,                         windSeed    = [];        end

    scen = "flight_test";
    if string(mode) == "hover"
        scen = "hover";
    end

    [simOut, metrics, data] = run_scenario(scen, ...
        PlotResults=logical(plotResults), ...
        Enable3D=logical(enable3D), ...
        PrintKpis=true, ...
        WindSeed=windSeed);
end
