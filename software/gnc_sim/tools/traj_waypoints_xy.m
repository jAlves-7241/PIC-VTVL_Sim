function [xRef, yRef] = traj_waypoints_xy(t, waypoints, tStart, tEnd, smoothWindowS)
%TRAJ_WAYPOINTS_XY Gera trajetória horizontal suave (X, Y) por waypoints.
%   [xRef, yRef] = TRAJ_WAYPOINTS_XY(t, waypoints, tStart, tEnd, smoothWindowS)
%   Percorre os waypoints [N x 2] com perfil temporal em cosseno suave entre
%   tStart e tEnd e suavização gaussiana nos cantos preservando início e fim.

    arguments
        t (:,1) double {mustBeFinite}
        waypoints (:,2) double {mustBeFinite}
        tStart (1,1) double {mustBeFinite}
        tEnd (1,1) double {mustBeFinite}
        smoothWindowS (1,1) double {mustBeNonnegative} = 0.9
    end

    segLen = hypot(diff(waypoints(:, 1)), diff(waypoints(:, 2)));
    sWp = [0; cumsum(segLen)];

    u = min(max((t - tStart) / max(tEnd - tStart, eps), 0), 1);
    s = sWp(end) * (0.5 - 0.5 * cos(pi * u));

    xRaw = interp1(sWp, waypoints(:, 1), s, "linear");
    yRaw = interp1(sWp, waypoints(:, 2), s, "linear");

    if smoothWindowS > 0
        dt  = t(2) - t(1);
        win = max(3, round(smoothWindowS / dt));
        xRef = smoothdata(xRaw, "gaussian", win);
        yRef = smoothdata(yRaw, "gaussian", win);
    else
        xRef = xRaw;
        yRef = yRaw;
    end

    % Preservar exatamente os pontos de início e fim
    xRef(t <= tStart) = waypoints(1, 1);
    yRef(t <= tStart) = waypoints(1, 2);
    xRef(t >= tEnd)   = waypoints(end, 1);
    yRef(t >= tEnd)   = waypoints(end, 2);
end
