function fig = plot_flight_dashboard(d, cfg, meta)
%PLOT_FLIGHT_DASHBOARD Gera painel gráfico 2x2 estilizado para qualquer cenário.
%   fig = PLOT_FLIGHT_DASHBOARD(d, cfg, meta)

    arguments
        d (1,1) struct
        cfg (1,1) struct
        meta (1,1) struct = struct()
    end

    P      = cfg.P;
    E      = cfg.E;
    SimCfg = cfg.SimCfg;

    horizErr = hypot(d.Xe(1, :).' - d.xRef, d.Xe(2, :).' - d.yRef);

    % Janela de trajetória horizontal (se o cenário definir meta.trajWindow)
    if isfield(meta, "trajWindow") && numel(meta.trajWindow) == 2
        idxTraj = (d.t >= meta.trajWindow(1)) & (d.t <= meta.trajWindow(2));
    else
        idxTraj = true(size(d.t));
    end
    if ~any(idxTraj)
        idxTraj = true(size(d.t));
    end

    figTitle = "Andorinha VTVL — Ensaio 6-DoF Modular";
    if isfield(meta, "title") && strlength(string(meta.title)) > 0
        figTitle = string(meta.title);
    end

    fig = figure("Name", char(figTitle));
    tl  = tiledlayout(fig, 2, 2, "TileSpacing", "compact", "Padding", "compact");
    title(tl, figTitle, "FontWeight", "bold");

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
    plot(ax2, d.t, d.altAgl, "-", "LineWidth", 1.8, "DisplayName", "Altura AGL [m]");
    plot(ax2, d.t, horizErr, "-", "LineWidth", 1.4, "DisplayName", "Erro Horizontal [m]");
    refLines(end+1) = plot(ax2, d.t, d.hAglRef, "--", "LineWidth", 1.3, "DisplayName", "AGL Ref.");
    if norm(E.gustVecNed) > 0 && E.gustEnd > E.gustStart
        shadeRegions(end+1) = xregion(ax2, E.gustStart, E.gustEnd, ...
            "EdgeColor", "none", "DisplayName", "Rajada");
    end
    if any(E.windTurbStd > 0) && E.windTurbStart < SimCfg.stopTime
        shadeRegions(end+1) = xregion(ax2, E.windTurbStart, SimCfg.stopTime, ...
            "EdgeColor", "none", "DisplayName", "Turbulência");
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
