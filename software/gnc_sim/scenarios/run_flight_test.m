function [simOut, metrics] = run_flight_test(plotResults, enable3D, mode, windSeed)
%RUN_FLIGHT_TEST Executa o ensaio 6-DoF de referência em 4 fases do Andorinha VTVL.
%   Fases (22.5 s):
%     1) Repouso nas 3 pernas -> descolagem e hover a 3.0 m AGL (0.0 - 6.0 s)
%     2) Rajada oblíqua (~3.2 m/s) + momento de CP e recuperação (6.0 - 10.5 s)
%     3) Seguimento de trajetória zigzag limpa, sem vento (10.5 - 15.5 s)
%     4) Continuação do zigzag com turbulência aleatória + recuperação (15.5 - 22.5 s)
%
%   Utilização simples:
%     run_flight_test()                      % gráficos + animação 3D
%     run_flight_test(false, false)          % corrida rápida sem gráficos/3D
%     run_flight_test(true, false, "hover")  % modo hover sem janela 3D

    if nargin < 1 || isempty(plotResults), plotResults = true;      end
    if nargin < 2 || isempty(enable3D),    enable3D    = true;      end
    if nargin < 3 || isempty(mode),        mode        = "mission"; end
    if nargin < 4,                         windSeed    = [];        end
    mode = string(mode);

    % 1. Carregar parâmetros modulares (P, S, FSW, E, SimCfg)
    [P, S, FSW, E, SimCfg] = init_andorinha();

    % Semente de turbulência (aleatória ou determinística)
    if any(E.windTurbStd > 0)
        if isempty(windSeed)
            rs = RandStream("mt19937ar", "Seed", "shuffle");
        else
            rs = RandStream("mt19937ar", "Seed", windSeed);
        end
        E.windTurbSeed = randi(rs, [1000, 99999], 3, 1);
    end

    % 2. Construir Dataset de referência externa (MissionCmdBus)
    [refInput, stages] = build_flight_reference(SimCfg, P, FSW, mode);

    % 3. Correr simulação 6-DoF modular (andorinha_sim_top.slx)
    [simOut, d] = run_sim(P, S, FSW, E, SimCfg, refInput, enable3D);

    % 4. Calcular KPIs físicos e de seguimento por fase
    horizErr  = hypot(d.Xe(1, :).' - d.xRef, d.Xe(2, :).' - d.yRef);
    altErr    = abs(d.altAgl - d.hAglRef);
    windSpeed = vecnorm(d.windNed, 2, 1);

    inWin = @(w) (d.t >= w(1)) & (d.t < w(2));
    idxHover     = inWin(stages.hoverCheck);
    idxGustRecov = inWin(stages.gustRecov);
    idxClean     = inWin(stages.cleanTraj);
    idxPert      = inWin(stages.pertTraj);
    idxFinal     = d.t >= max(0.0, SimCfg.stopTime - 1.5);
    idxPad       = d.t < max(0.05, SimCfg.takeoffTime - 0.05);

    metrics.allFinite          = d.allFinite;
    metrics.padTotalLegForceN  = mean(sum(d.legForcesZ(:, idxPad), 1));
    metrics.minAltAglM         = min(d.altAgl);
    metrics.hoverAltErrM       = safe_max(altErr(idxHover));
    metrics.gustRecovAltErrM   = safe_max(altErr(idxGustRecov));
    metrics.gustRecovHorizErrM = safe_max(horizErr(idxGustRecov));
    metrics.cleanTrackRmseM    = safe_rmse(horizErr(idxClean));
    metrics.pertTrackRmseM     = safe_rmse(horizErr(idxPert));
    metrics.finalAltErrM       = safe_max(altErr(idxFinal));
    metrics.finalHorizErrM     = safe_max(horizErr(idxFinal));
    metrics.maxPhiDeg          = max(abs(d.eulerDeg(1, :)));
    metrics.maxThetaDeg        = max(abs(d.eulerDeg(2, :)));
    metrics.maxTiltDeg         = max(max(abs(d.eulerDeg(1:2, :))));
    metrics.maxRollAxialDeg    = max(abs(d.eulerDeg(3, :)));
    metrics.maxTvcDeflDeg      = max(max(abs(d.deltasDeg(1:2, :))));
    metrics.maxRollVaneDeg     = max(abs(d.deltasDeg(3, :)));
    metrics.minThrustN         = min(d.tReal);
    metrics.maxThrustN         = max(d.tReal);
    metrics.maxWindSpeedMS     = max(windSpeed);

    print_kpis(metrics, P, SimCfg, mode);

    if plotResults
        idxTraj = (d.t >= stages.cleanTraj(1)) & (d.t <= stages.pertTraj(2));
        if mode ~= "mission" || ~any(idxTraj)
            idxTraj = true(size(d.t));
        end
        plot_flight_dashboard(d, horizErr, P, E, SimCfg, idxTraj);
    end
end

function print_kpis(m, P, SimCfg, mode)
    fprintf("\n=== KPIs — Andorinha VTVL Modular 6-DoF (%s | %.1f s | h_AGL=%.1f m | m=%.2f kg) ===\n", ...
        mode, SimCfg.stopTime, SimCfg.hoverAltAgl, P.mass);
    fprintf("  [0] Repouso na rampa (3 pernas)      : %.2f N (peso = %.2f N, min AGL = %+.4f m)\n", ...
        m.padTotalLegForceN, P.weight, m.minAltAglM);
    if mode == "mission"
        fprintf("  [1] Hover pós-descolagem (erro alt.) : %.4f m\n", m.hoverAltErrM);
        fprintf("  [2] Recuperação pós-rajada (alt/XY)  : %.4f / %.4f m\n", ...
            m.gustRecovAltErrM, m.gustRecovHorizErrM);
        fprintf("  [3] Zigzag limpo RMSE                : %.3f m\n", m.cleanTrackRmseM);
        fprintf("  [4] Zigzag com vento RMSE (max %.1f) : %.3f m (final XY: %.3f m)\n", ...
            m.maxWindSpeedMS, m.pertTrackRmseM, m.finalHorizErrM);
    else
        fprintf("  Erro final (altitude / XY)           : %.4f / %.4f m\n", ...
            m.finalAltErrM, m.finalHorizErrM);
    end
    fprintf("  Atitude máxima (phi / theta / psi)   : %.2f / %.2f / %.2f deg\n", ...
        m.maxPhiDeg, m.maxThetaDeg, m.maxRollAxialDeg);
    fprintf("  Atuadores máx. (TVC / Aletas Roll)   : %.2f / %.2f deg (lim: %.0f / %.0f)\n", ...
        m.maxTvcDeflDeg, m.maxRollVaneDeg, rad2deg(P.tvcLimitNom), rad2deg(P.rollVaneLimit));
    fprintf("  Impulsão EDF [min, max]              : [%.2f, %.2f] N (disp.: %.2f N)\n", ...
        m.minThrustN, m.maxThrustN, P.thrustMax);
end

function plot_flight_dashboard(d, horizErr, P, E, SimCfg, idxTraj)
    fig = figure("Name", "Andorinha VTVL - Ensaio 6-DoF Modular");
    tl  = tiledlayout(fig, 2, 2, "TileSpacing", "compact", "Padding", "compact");
    title(tl, "Andorinha VTVL — Descolagem 3 Pernas, Rajada + CP, Zigzag Limpo e com Vento", ...
        "FontWeight", "bold");

    refLines     = gobjects(0);
    limitLines   = gobjects(0);
    shadeRegions = gobjects(0);

    % 1. Trajetória Horizontal (X-Y)
    ax1 = nexttile(tl);
    hold(ax1, "on");
    plot(ax1, d.Xe(1, idxTraj), d.Xe(2, idxTraj), "-", "LineWidth", 1.8, "DisplayName", "Trajetória Real");
    refLines(end+1) = plot(ax1, d.xRef(idxTraj), d.yRef(idxTraj), "--", "LineWidth", 1.4, "DisplayName", "Referência");
    grid(ax1, "on");
    xlabel(ax1, "Norte X [m]");
    ylabel(ax1, "Este Y [m]");
    title(ax1, "Trajetória Horizontal (X-Y)");

    % 2. Altura AGL dos Pés e Erro Horizontal
    ax2 = nexttile(tl);
    hold(ax2, "on");
    plot(ax2, d.t, d.altAgl,  "-", "LineWidth", 1.8, "DisplayName", "Altura AGL [m]");
    plot(ax2, d.t, horizErr,  "-", "LineWidth", 1.4, "DisplayName", "Erro Horizontal [m]");
    refLines(end+1) = plot(ax2, d.t, d.hAglRef, "--", "LineWidth", 1.3, "DisplayName", "AGL Ref.");
    if norm(E.gustVecNed) > 0 && E.gustEnd > E.gustStart
        shadeRegions(end+1) = xregion(ax2, E.gustStart, E.gustEnd, "EdgeColor", "none", "DisplayName", "Rajada");
    end
    if any(E.windTurbStd > 0) && E.windTurbStart < SimCfg.stopTime
        shadeRegions(end+1) = xregion(ax2, E.windTurbStart, SimCfg.stopTime, "EdgeColor", "none", "DisplayName", "Turbulência");
    end
    grid(ax2, "on");
    xlabel(ax2, "Tempo [s]");
    ylabel(ax2, "Distância [m]");
    title(ax2, "Altura AGL e Erro de Seguimento");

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

    % 4. Atuadores (TVC + Aletas de Roll)
    ax4 = nexttile(tl);
    hold(ax4, "on");
    plot(ax4, d.t, d.deltasDeg(1, :), "LineWidth", 1.5, "DisplayName", "\delta_x TVC [deg]");
    plot(ax4, d.t, d.deltasDeg(2, :), "LineWidth", 1.5, "DisplayName", "\delta_y TVC [deg]");
    plot(ax4, d.t, d.deltasDeg(3, :), "LineWidth", 1.4, "DisplayName", "\delta_r Aletas Roll [deg]");
    limitLines(end+1) = yline(ax4,  rad2deg(P.tvcLimitNom), "--", "LineWidth", 1.1, "DisplayName", "Limite Nom. TVC");
    limitLines(end+1) = yline(ax4, -rad2deg(P.tvcLimitNom), "--", "LineWidth", 1.1, "HandleVisibility", "off");
    grid(ax4, "on");
    xlabel(ax4, "Tempo [s]");
    ylabel(ax4, "Deflexão [deg]");
    title(ax4, "Atuadores: Gimbal TVC e Aletas de Roll");

    for ax = [ax2, ax3, ax4]
        xlim(ax, [d.t(1), d.t(end)]);
    end

    axesList = [ax1, ax2, ax3, ax4];
    style_dashboard(fig, axesList, ...
        RefLines=refLines, LimitLines=limitLines, ShadeRegions=shadeRegions, EqualAxes=ax1);
    for k = 1:numel(axesList)
        legend(axesList(k), "Location", "best");
    end
end

function val = safe_max(x)
    if isempty(x), val = 0; else, val = max(x); end
end

function val = safe_rmse(x)
    if isempty(x), val = 0; else, val = sqrt(mean(x.^2)); end
end
