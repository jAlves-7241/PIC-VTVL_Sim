function [refInput, stages] = build_flight_reference(SimCfg, P, FSW, mode)
%BUILD_FLIGHT_REFERENCE Gera um Dataset de trajetória suave no formato MissionCmdBus.
%   [refInput, stages] = BUILD_FLIGHT_REFERENCE(SimCfg, P, FSW, mode)
%
%   Modos:
%     "mission" (omissão) : ensaio de 4 fases (descolagem -> rajada -> zigzag limpo -> zigzag com vento)
%     "hover"             : descolagem + degrau lateral/orientação opcional
%
%   Nota de coordenadas:
%     O solo físico está em z_n = 0, logo o CG em repouso vertical fica em z = -P.yCG.
%     A altura pretendida dos pés h_AGL corresponde à cota CG z_ref = -(h_AGL + P.yCG).

    if nargin < 2 || isempty(P),    P   = params_vehicle(); end
    if nargin < 3 || isempty(FSW),  FSW = params_fsw(P);    end
    if nargin < 4 || isempty(mode), mode = "mission";       end
    mode = string(mode);

    dt = FSW.Rates.Ts_slow; % Grelha de atualização a 50 Hz do Guidance
    t  = (0:dt:SimCfg.stopTime).';
    n  = numel(t);

    % 1. Perfil suave de altitude (altura AGL dos pés -> cota CG em NED)
    hAgl0    = max(0.0, -SimCfg.initPosNed(3) - P.yCG);
    dhTarget = (SimCfg.hoverAltAgl - hAgl0) * double(t >= SimCfg.takeoffTime);
    dhRate   = apply_rate_limit(dhTarget, SimCfg.climbRateMax, dt);
    dhSmooth = first_order_smooth(dhRate, SimCfg.refAltTau, dt);

    hAglRef = hAgl0 + dhSmooth;
    zCgRef  = -(hAglRef + P.yCG);

    % 2. Trajetória horizontal (X, Y) e Roll Axial (psi)
    stages.hoverCheck = [5.2,  6.0];
    stages.gustRecov  = [9.5, 10.5];
    stages.cleanTraj  = [10.5, 15.5];
    stages.pertTraj   = [15.5, 20.5];
    stages.finalRecov = [21.0, SimCfg.stopTime];

    if mode == "mission"
        [xRef, yRef] = build_zigzag_xy(t, stages.cleanTraj(1), stages.pertTraj(2));
        psiRef = zeros(n, 1);
    else
        stepLat = double(t >= SimCfg.targetStepTime);
        xRef   = apply_rate_limit(SimCfg.targetX * stepLat, SimCfg.horizSpeedMax, dt);
        yRef   = apply_rate_limit(SimCfg.targetY * stepLat, SimCfg.horizSpeedMax, dt);
        psiRef = SimCfg.targetPsiRad * stepLat;
    end

    % 3. Feedforward simples de velocidade (aceleração FF a zero para seguimento suave)
    posRefNed = [xRef, yRef, zCgRef];
    velRefNed = [ ...
        gradient(xRef, dt), ...
        gradient(yRef, dt), ...
        gradient(zCgRef, dt) ...
    ];
    accRefNed = zeros(n, 3);

    % 4. Sinais de arming e lançamento (desarmado na rampa até takeoffTime)
    armCmd    = (t >= SimCfg.takeoffTime);
    launchCmd = (t >= SimCfg.takeoffTime);
    abortCmd  = false(n, 1);
    gcsLinkOk = true(n, 1);

    refInput = make_ref_input(t, posRefNed, velRefNed, accRefNed, psiRef, ...
        armCmd, launchCmd, abortCmd, gcsLinkOk);
end

function [xRef, yRef] = build_zigzag_xy(t, tStart, tEnd)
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

    % Suavizar os cantos do zigzag mantendo exatamente o início e o fim
    dt  = t(2) - t(1);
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
        delta = u(k) - y(k - 1);
        y(k) = y(k - 1) + min(max(delta, -maxStep), maxStep);
    end
end

function y = first_order_smooth(u, tau, dt)
    if tau <= 0
        y = u;
        return;
    end
    y = zeros(size(u));
    y(1) = u(1);
    alpha = exp(-dt / tau);
    for k = 2:numel(u)
        y(k) = alpha * y(k - 1) + (1 - alpha) * u(k - 1);
    end
end
