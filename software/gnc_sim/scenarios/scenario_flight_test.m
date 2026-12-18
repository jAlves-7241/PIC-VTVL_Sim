function [cfg, refInput, meta] = scenario_flight_test(options)
%SCENARIO_FLIGHT_TEST Define o ensaio unificado de 4 fases (22.5 s) do Andorinha VTVL.
%   [cfg, refInput, meta] = SCENARIO_FLIGHT_TEST() define todos os parâmetros
%   específicos desta missão (duração, rajada, turbulência, trajetória zigzag e
%   janelas de avaliação) de forma autocontida.
%
%   Fases:
%     1) Repouso nas 3 pernas -> descolagem e hover a 3.0 m AGL (0.0 - 6.0 s)
%     2) Rajada oblíqua (~3.2 m/s) + momento de CP e recuperação (6.0 - 10.5 s)
%     3) Seguimento de trajetória zigzag limpa, sem vento (10.5 - 15.5 s)
%     4) Continuação do zigzag com turbulência aleatória + recuperação (15.5 - 22.5 s)
%
%   Opções Name=Value:
%     WindSeed         (double) : semente de turbulência ([] = aleatória)
%     VehicleOverrides (struct) : perturbações opcionais na planta física P
%     EnvOverrides     (struct) : sobreposições opcionais no ambiente E
%     SimOverrides     (struct) : sobreposições opcionais em SimCfg

    arguments
        options.WindSeed double = []
        options.VehicleOverrides (1,1) struct = struct()
        options.EnvOverrides     (1,1) struct = struct()
        options.SimOverrides     (1,1) struct = struct()
    end

    % 1. Parâmetros de ambiente e duração próprios deste cenário
    envSpec = struct( ...
        "windBaseNed",   [0.0; 0.0; 0.0], ...
        "gustStart",     6.0, ...
        "gustEnd",       7.7, ...
        "gustTau",       0.25, ...
        "gustVecNed",    [2.0; 2.5; 0.0], ...   % rajada oblíqua (~3.2 m/s)
        "windTurbStart", 15.5, ...
        "windTurbStd",   [1.1; 1.1; 0.20], ...  % turbulência na fase 4
        "windTurbTs",    0.35 ...
    );
    if isempty(options.WindSeed)
        rs = RandStream("mt19937ar", "Seed", "shuffle");
    else
        rs = RandStream("mt19937ar", "Seed", options.WindSeed);
    end
    envSpec.windTurbSeed = randi(rs, [1000, 99999], 3, 1);
    envSpec = merge_structs(envSpec, options.EnvOverrides);

    simSpec = merge_structs(struct("stopTime", 22.5), options.SimOverrides);

    % 2. Carregar defaults limpos em memória + aplicar parâmetros do cenário
    cfg = load_defaults( ...
        VehicleOverrides=options.VehicleOverrides, ...
        EnvOverrides=envSpec, ...
        SimOverrides=simSpec);

    % 3. Trajetória de referência (grelha 50 Hz do Guidance)
    dt = cfg.FSW.Rates.Ts_slow;
    t  = (0:dt:cfg.SimCfg.stopTime).';

    takeoffTime  = 0.5;
    hoverAltAgl  = 3.0;
    climbRateMax = 1.2;
    refAltTau    = 0.60;

    hAgl0   = max(0.0, -cfg.SimCfg.initPosNed(3) - cfg.P.yCG);
    hAglRef = traj_smooth_step(t, hAgl0, hoverAltAgl, takeoffTime, climbRateMax, refAltTau);

    waypoints = [ ...
        0.00,  0.00; ...
        0.30,  0.50; ...
        0.60, -0.50; ...
        0.90,  0.50; ...
        1.20,  0.00];
    [xRef, yRef] = traj_waypoints_xy(t, waypoints, 10.5, 20.5, 0.9);
    psiRef       = zeros(size(t));

    refInput = make_mission_ref(t, hAglRef, xRef, yRef, psiRef, cfg.P, ArmTime=takeoffTime);

    % 4. Metadados e janelas de avaliação de KPIs
    meta = struct( ...
        "name",        "flight_test", ...
        "title",       "Andorinha VTVL — Descolagem 3 Pernas, Rajada + CP, Zigzag Limpo e com Vento", ...
        "takeoffTime", takeoffTime, ...
        "hoverAltAgl", hoverAltAgl, ...
        "trajWindow",  [10.5, 20.5], ...
        "stages", struct( ...
            "hoverCheck", [5.2,  6.0], ...
            "gustRecov",  [9.5, 10.5], ...
            "cleanTraj",  [10.5, 15.5], ...
            "pertTraj",   [15.5, 20.5], ...
            "finalRecov", [21.0, cfg.SimCfg.stopTime]) ...
    );
end

function out = merge_structs(base, over)
    out = base;
    flds = fieldnames(over);
    for k = 1:numel(flds)
        out.(flds{k}) = over.(flds{k});
    end
end
