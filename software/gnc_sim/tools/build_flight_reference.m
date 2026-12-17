function [refInput, stages] = build_flight_reference(simCfg, options)
%BUILD_FLIGHT_REFERENCE Gera Dataset de referencia externa para andorinha_6dof.slx.
%   [refInput, stages] = BUILD_FLIGHT_REFERENCE(simCfg) gera a missao unificada
%   de 4 fases (descolagem -> rajada + recuperacao -> zigzag limpo -> zigzag
%   com perturbacoes + recuperacao final).
%
%   Opcoes Name=Value:
%     Mode : "mission" (default, 4 fases) ou "hover" (apenas descolagem/degraus)

    arguments
        simCfg (1,1) struct
        options.Mode (1,1) string {mustBeMember(options.Mode, ["mission", "hover"])} = "mission"
    end

    dt = simCfg.stepSize;
    t = (0:dt:simCfg.stopTime).';
    n = numel(t);

    % 1. Altitude suave: degrau -> limitador de velocidade -> filtro 1a ordem + h0
    h0 = -simCfg.initPosNed(3);
    dhTarget = (simCfg.hoverAlt - h0) * double(t >= simCfg.takeoffTime);
    dhRate = apply_rate_limit(dhTarget, simCfg.climbRateMax, dt);

    dhSmooth = zeros(n, 1);
    if simCfg.refAltTau > 0
        alpha = exp(-dt / simCfg.refAltTau);
        for k = 2:n
            dhSmooth(k) = alpha * dhSmooth(k-1) + (1 - alpha) * dhRate(k-1);
        end
    else
        dhSmooth = dhRate;
    end
    hRef = h0 + dhSmooth;

    % 2. Referencia horizontal (X, Y) e Roll Axial (psi)
    stages = struct( ...
        "hoverCheck", [5.2, 6.0], ...
        "gust",       [simCfg.gustStart, simCfg.gustEnd], ...
        "gustRecov",  [9.5, 10.5], ...
        "cleanTraj",  [10.5, 15.5], ...
        "pertTraj",   [15.5, 20.5], ...
        "finalRecov", [21.0, simCfg.stopTime] ...
    );

    if options.Mode == "mission"
        [xRef, yRef] = build_zigzag_xy(t, stages.cleanTraj(1), stages.pertTraj(2));
        psiRef = zeros(n, 1);
    else
        stepLat = double(t >= simCfg.targetStepTime);
        xRef = apply_rate_limit(simCfg.targetX * stepLat, simCfg.horizSpeedMax, dt);
        yRef = apply_rate_limit(simCfg.targetY * stepLat, simCfg.horizSpeedMax, dt);
        psiRef = simCfg.targetPsiRad * stepLat;
    end

    refInput = make_ref_input(t, hRef, xRef, yRef, psiRef);
end

function [xRef, yRef] = build_zigzag_xy(t, tStart, tEnd)
    % Zigzag simetrico: metade limpa (10..15 s) + metade perturbada (15..20 s)
    wp = [ ...
        0.00,  0.00; ...
        0.30,  0.50; ...
        0.60, -0.50; ...
        0.90,  0.50; ...
        1.20,  0.00];

    segLen = hypot(diff(wp(:, 1)), diff(wp(:, 2)));
    sWp = [0; cumsum(segLen)];

    u = min(max((t - tStart) / (tEnd - tStart), 0), 1);
    s = sWp(end) * (0.5 - 0.5 * cos(pi * u));

    xRaw = interp1(sWp, wp(:, 1), s, "linear");
    yRaw = interp1(sWp, wp(:, 2), s, "linear");

    % Suaviza os cantos do zigzag mantendo o inicio/fim exatos
    dt = t(2) - t(1);
    win = max(3, round(0.9 / dt));
    xRef = smoothdata(xRaw, "gaussian", win);
    yRef = smoothdata(yRaw, "gaussian", win);
    xRef(t <= tStart) = wp(1, 1);
    yRef(t <= tStart) = wp(1, 2);
    xRef(t >= tEnd)   = wp(end, 1);
    yRef(t >= tEnd)   = wp(end, 2);
end

function y = apply_rate_limit(u, rateMax, dt)
    y = zeros(size(u));
    y(1) = u(1);
    maxStep = abs(rateMax) * dt;
    for k = 2:numel(u)
        delta = u(k) - y(k-1);
        y(k) = y(k-1) + min(max(delta, -maxStep), maxStep);
    end
end
