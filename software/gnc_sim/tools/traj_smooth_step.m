function y = traj_smooth_step(t, y0, yTarget, tStart, rateMax, smoothTau)
%TRAJ_SMOOTH_STEP Gera um perfil suave (degrau -> limitador de taxa -> filtro 1.ª ordem).
%   y = TRAJ_SMOOTH_STEP(t, y0, yTarget, tStart, rateMax, smoothTau)
%   Usado por cenários para criar perfis suaves de altitude AGL ou degraus laterais.

    arguments
        t (:,1) double {mustBeFinite}
        y0 (1,1) double {mustBeFinite}
        yTarget (1,1) double {mustBeFinite}
        tStart (1,1) double {mustBeFinite}
        rateMax (1,1) double {mustBeNonnegative} = inf
        smoothTau (1,1) double {mustBeNonnegative} = 0.0
    end

    n  = numel(t);
    dt = t(2) - t(1);

    dyTarget = (yTarget - y0) * double(t >= tStart);

    % 1. Limitador de velocidade (taxa máxima)
    if isfinite(rateMax) && rateMax > 0
        dyRate = zeros(n, 1);
        dyRate(1) = dyTarget(1);
        maxStep = rateMax * dt;
        for k = 2:n
            delta = dyTarget(k) - dyRate(k - 1);
            dyRate(k) = dyRate(k - 1) + min(max(delta, -maxStep), maxStep);
        end
    else
        dyRate = dyTarget;
    end

    % 2. Filtro exponencial discreto de 1.ª ordem
    if smoothTau > 0
        dySmooth = zeros(n, 1);
        dySmooth(1) = dyRate(1);
        alpha = exp(-dt / smoothTau);
        for k = 2:n
            dySmooth(k) = alpha * dySmooth(k - 1) + (1 - alpha) * dyRate(k - 1);
        end
    else
        dySmooth = dyRate;
    end

    y = y0 + dySmooth;
end
