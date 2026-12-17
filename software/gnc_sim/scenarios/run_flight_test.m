function [simOut, metrics] = run_flight_test(options)
%RUN_FLIGHT_TEST Ensaio unificado 6-DoF em 4 fases (22.5 s):
%   1) Descolagem e estabilizacao em hover (0.0 - 6.0 s)
%   2) Rajada obliqua isolada + recuperacao (6.0 - 10.5 s)
%   3) Seguimento de trajetoria zigzag limpa, sem vento (10.5 - 15.5 s)
%   4) Continuacao do zigzag com perturbacoes aleatorias medias + recuperacao (15.5 - 22.5 s)
%
%   Opcoes Name=Value:
%     PlotResults   (logical) : gera painel grafico 2x2 (default = true)
%     Enable3D      (logical) : ativa janela Animacao_3D_6DoF (default = true)
%     Mode          (string)  : "mission" (default, 4 fases) ou "hover" (degraus)
%     WindSeed      (double)  : semente p/ vento aleatorio ([] = aleatorio cada corrida)
%     VehicleParams (struct)  : estrutura P alternativa (opcional, planta real)
%     CtrlParams    (struct)  : estrutura C alternativa (opcional, controlador)
%     SimConfig     (struct)  : estrutura simCfg alternativa (opcional, cenario)
%     RefInput      (Dataset) : referencia externa alternativa (opcional)

    arguments
        options.PlotResults (1,1) logical = true
        options.Enable3D (1,1) logical = true
        options.Mode (1,1) string {mustBeMember(options.Mode, ["mission", "hover"])} = "mission"
        options.WindSeed double = []
        options.VehicleParams struct = struct.empty()
        options.CtrlParams struct = struct.empty()
        options.SimConfig struct = struct.empty()
        options.RefInput = []
    end

    gncRoot = fileparts(fileparts(mfilename("fullpath")));
    addpath(fullfile(gncRoot, "data"), fullfile(gncRoot, "models"), ...
        fullfile(gncRoot, "scenarios"), fullfile(gncRoot, "tools"));

    % 1. Parametros base + sementes de vento aleatorio
    [P, C, simCfg] = init_andorinha();
    if ~isempty(options.VehicleParams), P = options.VehicleParams; end
    if ~isempty(options.CtrlParams),    C = options.CtrlParams;    end
    if ~isempty(options.SimConfig),     simCfg = options.SimConfig; end

    if any(simCfg.windTurbStd > 0)
        if isempty(options.WindSeed)
            rs = RandStream("mt19937ar", "Seed", "shuffle");
        else
            rs = RandStream("mt19937ar", "Seed", options.WindSeed);
        end
        simCfg.windTurbSeed = randi(rs, [1000, 99999], 3, 1);
    end

    % 2. Referencia externa (Dataset) -> Root Inports de andorinha_6dof.slx
    [refDefault, stages] = build_flight_reference(simCfg, Mode=options.Mode);
    if isempty(options.RefInput)
        refInput = refDefault;
    else
        refInput = options.RefInput;
    end

    % 3. Executar simulacao 6-DoF
    [simOut, d] = run_sim(P, C, simCfg, refInput, Enable3D=options.Enable3D);

    % 4. Calcular KPIs por fase
    horizErr = hypot(d.Xe(1, :).' - d.xRef, d.Xe(2, :).' - d.yRef);
    altErr = abs(d.alt - d.hRef);
    windSpeed = vecnorm(d.vento, 2, 1);

    inWin = @(w) (d.t >= w(1)) & (d.t < w(2));
    idxHover = inWin(stages.hoverCheck);
    idxGustRecov = inWin(stages.gustRecov);
    idxClean = inWin(stages.cleanTraj);
    idxPert = inWin(stages.pertTraj);
    idxFinal = d.t >= max(0.0, simCfg.stopTime - 1.5);

    metrics = struct( ...
        "allFinite", d.allFinite, ...
        "minAltM", min(d.alt), ...
        "hoverAltErrM", safe_max(altErr(idxHover)), ...
        "gustRecovAltErrM", safe_max(altErr(idxGustRecov)), ...
        "gustRecovHorizErrM", safe_max(horizErr(idxGustRecov)), ...
        "cleanTrackRmseM", safe_rmse(horizErr(idxClean)), ...
        "cleanMaxWindMS", safe_max(windSpeed(idxClean)), ...
        "pertTrackRmseM", safe_rmse(horizErr(idxPert)), ...
        "pertMaxWindMS", safe_max(windSpeed(idxPert)), ...
        "finalAltErrM", safe_max(altErr(idxFinal)), ...
        "finalHorizErrM", safe_max(horizErr(idxFinal)), ...
        "maxPhiDeg", max(abs(d.eulerDeg(1, :))), ...
        "maxThetaDeg", max(abs(d.eulerDeg(2, :))), ...
        "maxTiltDeg", max(max(abs(d.eulerDeg(1:2, :)))), ...
        "maxRollAxialDeg", max(abs(d.eulerDeg(3, :))), ...
        "maxTvcDeflDeg", max(max(abs(d.deltasDeg(1:2, :)))), ...
        "maxRollVaneDeg", max(abs(d.deltasDeg(3, :))), ...
        "minThrustN", min(d.tReal), ...
        "maxThrustN", max(d.tReal), ...
        "thrustMaxAvailN", P.thrustMax, ...
        "maxWindSpeedMS", max(windSpeed) ...
    );

    print_kpis(metrics, P, simCfg, options.Mode);

    if options.PlotResults
        idxTraj = select_trajectory_window(d, stages, simCfg, options.Mode, ~isempty(options.RefInput));
        plot_flight_dashboard(d, horizErr, P, simCfg, idxTraj);
    end
end

function print_kpis(m, P, simCfg, mode)
    fprintf("\n=== KPIs — Ensaio 6-DoF (%s | %.1f s | h=%.1f m | m=%.2f kg) ===\n", ...
        mode, simCfg.stopTime, simCfg.hoverAlt, P.mass);
    if mode == "mission"
        fprintf("  [1] Hover pos-descolagem (alt err)   : %.4f m (min alt: %+.4f m)\n", ...
            m.hoverAltErrM, m.minAltM);
        fprintf("  [2] Recuperacao pos-rajada (alt/XY)  : %.4f / %.4f m\n", ...
            m.gustRecovAltErrM, m.gustRecovHorizErrM);
        fprintf("  [3] Zigzag limpo RMSE (vento %.1f)   : %.3f m\n", ...
            m.cleanMaxWindMS, m.cleanTrackRmseM);
        fprintf("  [4] Zigzag perturbado RMSE (max %.1f): %.3f m (final XY: %.3f m)\n", ...
            m.pertMaxWindMS, m.pertTrackRmseM, m.finalHorizErrM);
    else
        fprintf("  Erro final altitude / horizontal     : %.4f / %.4f m (min alt: %+.4f m)\n", ...
            m.finalAltErrM, m.finalHorizErrM, m.minAltM);
    end
    fprintf("  Inclinacao maxima (phi / theta / psi): %.2f / %.2f / %.2f deg\n", ...
        m.maxPhiDeg, m.maxThetaDeg, m.maxRollAxialDeg);
    fprintf("  Atuadores max (TVC / Aletas Roll)    : %.2f / %.2f deg (lim: %.0f / %.0f)\n", ...
        m.maxTvcDeflDeg, m.maxRollVaneDeg, rad2deg(P.tvcLimitNom), rad2deg(P.rollVaneLimit));
    fprintf("  Impulsao EDF [min, max]              : [%.2f, %.2f] N (max disp.: %.2f N)\n", ...
        m.minThrustN, m.maxThrustN, P.thrustMax);
end

function plot_flight_dashboard(d, horizErr, P, simCfg, idxTraj)
    fig = figure("Name", "Andorinha VTVL - Ensaio Completo 6-DoF");
    tl = tiledlayout(fig, 2, 2, "TileSpacing", "compact", "Padding", "compact");
    title(tl, "Andorinha VTVL - Descolagem, Rajada, Zigzag Limpo e Perturbado", ...
        "FontWeight", "bold");

    refLines = gobjects(0);
    limitLines = gobjects(0);
    shadeRegions = gobjects(0);

    % 1. Trajetoria Horizontal (X-Y) — apenas janela da trajetoria de referencia
    ax1 = nexttile(tl);
    hold(ax1, "on");
    tTraj = d.t(idxTraj);
    xReal = d.Xe(1, idxTraj);
    yReal = d.Xe(2, idxTraj);
    xRefTraj = d.xRef(idxTraj);
    yRefTraj = d.yRef(idxTraj);
    plot(ax1, xReal, yReal, "-", "LineWidth", 1.8, "DisplayName", "Trajetória Real");
    refLines(end+1) = plot(ax1, xRefTraj, yRefTraj, "--", "LineWidth", 1.4, ...
        "DisplayName", "Referência");
    plot(ax1, xRefTraj(1), yRefTraj(1), "o", "MarkerSize", 7, "LineWidth", 1.5, ...
        "DisplayName", "Início");
    plot(ax1, xRefTraj(end), yRefTraj(end), "s", "MarkerSize", 7, "LineWidth", 1.5, ...
        "DisplayName", "Fim");
    grid(ax1, "on");
    xlabel(ax1, "Norte X [m]");
    ylabel(ax1, "Este Y [m]");
    title(ax1, sprintf("Trajetória Horizontal (X-Y, %.1f–%.1f s)", tTraj(1), tTraj(end)));

    % 2. Altitude e Erro de Seguimento + Zonas de Perturbacao
    ax2 = nexttile(tl);
    hold(ax2, "on");
    plot(ax2, d.t, d.alt, "-", "LineWidth", 1.8, "DisplayName", "Altitude h [m]");
    plot(ax2, d.t, horizErr, "-", "LineWidth", 1.4, "DisplayName", "Erro Horizontal [m]");
    refLines(end+1) = plot(ax2, d.t, d.hRef, "--", "LineWidth", 1.3, ...
        "DisplayName", "Altitude Ref.");
    if norm(simCfg.gustVecNed) > 0 && simCfg.gustEnd > simCfg.gustStart
        shadeRegions(end+1) = xregion(ax2, simCfg.gustStart, simCfg.gustEnd, ...
            "EdgeColor", "none", "DisplayName", "Rajada");
    end
    if any(simCfg.windTurbStd > 0) && simCfg.windTurbStart < simCfg.stopTime
        shadeRegions(end+1) = xregion(ax2, simCfg.windTurbStart, simCfg.stopTime, ...
            "EdgeColor", "none", "DisplayName", "Vento Aleatório");
    end
    grid(ax2, "on");
    xlabel(ax2, "Tempo [s]");
    ylabel(ax2, "Distância [m]");
    title(ax2, "Altitude e Erro de Seguimento");

    % 3. Atitude do Foguete
    ax3 = nexttile(tl);
    hold(ax3, "on");
    plot(ax3, d.t, d.eulerDeg(1, :), "LineWidth", 1.5, "DisplayName", "\phi (Tilt X) [deg]");
    plot(ax3, d.t, d.eulerDeg(2, :), "LineWidth", 1.5, "DisplayName", "\theta (Tilt Y) [deg]");
    plot(ax3, d.t, d.eulerDeg(3, :), "LineWidth", 1.5, "DisplayName", "\psi (Roll Axial) [deg]");
    grid(ax3, "on");
    xlabel(ax3, "Tempo [s]");
    ylabel(ax3, "Ângulo [deg]");
    title(ax3, "Atitude do Foguete");

    % 4. Atuadores (TVC + Aletas Roll)
    ax4 = nexttile(tl);
    hold(ax4, "on");
    plot(ax4, d.t, d.deltasDeg(1, :), "LineWidth", 1.5, "DisplayName", "\delta_x TVC [deg]");
    plot(ax4, d.t, d.deltasDeg(2, :), "LineWidth", 1.5, "DisplayName", "\delta_y TVC [deg]");
    plot(ax4, d.t, d.deltasDeg(3, :), "LineWidth", 1.4, "DisplayName", "\delta_r Aletas Roll [deg]");
    limitLines(end+1) = yline(ax4, rad2deg(P.tvcLimitNom), "--", "LineWidth", 1.1, ...
        "DisplayName", "Limite Nom. TVC");
    limitLines(end+1) = yline(ax4, -rad2deg(P.tvcLimitNom), "--", "LineWidth", 1.1, ...
        "HandleVisibility", "off");
    grid(ax4, "on");
    xlabel(ax4, "Tempo [s]");
    ylabel(ax4, "Deflexão [deg]");
    title(ax4, "Atuadores: Gimbal TVC e Aletas de Roll");

    timeAxes = [ax2, ax3, ax4];
    for k = 1:numel(timeAxes)
        xlim(timeAxes(k), [d.t(1), d.t(end)]);
    end

    axesList = [ax1, ax2, ax3, ax4];
    style_dashboard(fig, axesList, ...
        RefLines=refLines, LimitLines=limitLines, ShadeRegions=shadeRegions, EqualAxes=ax1);
    for k = 1:numel(axesList)
        legend(axesList(k), "Location", "best");
    end
end

function idxTraj = select_trajectory_window(d, stages, simCfg, mode, hasCustomRef)
    if ~hasCustomRef && mode == "mission"
        idxTraj = (d.t >= stages.cleanTraj(1)) & (d.t <= stages.pertTraj(2));
    elseif ~hasCustomRef && mode == "hover" && (simCfg.targetX ~= 0 || simCfg.targetY ~= 0)
        idxTraj = d.t >= simCfg.targetStepTime;
    else
        refStep = hypot(diff(d.xRef), diff(d.yRef));
        iFirst = find(refStep > 1e-6, 1, "first");
        iLast = find(refStep > 1e-6, 1, "last");
        if ~isempty(iFirst) && ~isempty(iLast)
            idxTraj = false(size(d.t));
            idxTraj(iFirst:(iLast + 1)) = true;
        else
            idxTraj = true(size(d.t));
        end
    end
    if ~any(idxTraj)
        idxTraj = true(size(d.t));
    end
end

function val = safe_max(x)
    if isempty(x), val = 0; else, val = max(x); end
end

function val = safe_rmse(x)
    if isempty(x), val = 0; else, val = sqrt(mean(x.^2)); end
end
