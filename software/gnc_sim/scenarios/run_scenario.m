function [simOut, metrics, data, cfg] = run_scenario(scenarioName, options)
%RUN_SCENARIO Executa qualquer cenário nomeado (ou pré-construído) com KPIs e gráficos.
%   Utilização:
%     run_scenario("flight_test")                                 % gráficos + 3D + KPIs
%     run_scenario("hover", Enable3D=false)                       % hover calmo
%     run_scenario("flight_test", WindSeed=42, PlotResults=false, Enable3D=false)
%
%   Também aceita um cenário já construído via ScenarioArgs (struct) ou
%   sobreposições diretas (VehicleOverrides, EnvOverrides, SimOverrides).

    arguments
        scenarioName (1,1) string {mustBeMember(scenarioName, ["flight_test", "hover"])} = "flight_test"
        options.PlotResults      (1,1) logical = true
        options.Enable3D         (1,1) logical = true
        options.PrintKpis        (1,1) logical = true
        options.WindSeed         double = []
        options.VehicleOverrides (1,1) struct = struct()
        options.EnvOverrides     (1,1) struct = struct()
        options.SimOverrides     (1,1) struct = struct()
        options.HoverArgs        (1,1) struct = struct()
    end

    setup_paths();

    switch scenarioName
        case "flight_test"
            [cfg, refInput, meta] = scenario_flight_test( ...
                WindSeed=options.WindSeed, ...
                VehicleOverrides=options.VehicleOverrides, ...
                EnvOverrides=options.EnvOverrides, ...
                SimOverrides=options.SimOverrides);
        case "hover"
            nv = namedargs2cell(options.HoverArgs);
            [cfg, refInput, meta] = scenario_hover(nv{:}, ...
                VehicleOverrides=options.VehicleOverrides, ...
                EnvOverrides=options.EnvOverrides, ...
                SimOverrides=options.SimOverrides);
    end

    [simOut, data] = run_sim(cfg, refInput, Enable3D=options.Enable3D);
    metrics        = compute_flight_kpis(data, cfg, meta, Print=options.PrintKpis);

    if options.PlotResults
        plot_flight_dashboard(data, cfg, meta);
    end
end
