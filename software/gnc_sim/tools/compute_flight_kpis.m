function metrics = compute_flight_kpis(d, cfg, meta, options)
%COMPUTE_FLIGHT_KPIS Calcula KPIs físicos e de seguimento a partir dos dados de run_sim.
%   Partilhado por cenários (run_scenario) e testes automatizados (test_andorinha),
%   garantindo uma única definição de métricas sem duplicação de código.
%
%   Opções Name=Value:
%     Print (logical) : imprime resumo formatado na consola (omissão = false)

    arguments
        d (1,1) struct
        cfg (1,1) struct
        meta (1,1) struct = struct()
        options.Print (1,1) logical = false
    end

    horizErr  = hypot(d.Xe(1, :).' - d.xRef, d.Xe(2, :).' - d.yRef);
    altErr    = abs(d.altAgl - d.hAglRef);
    windSpeed = vecnorm(d.windNed, 2, 1);

    takeoffTime = get_field_or(meta, "takeoffTime", 0.5);
    idxPad      = d.t < max(0.05, takeoffTime - 0.05);
    idxFinal    = d.t >= max(0.0, cfg.SimCfg.stopTime - 1.5);

    metrics.allFinite         = d.allFinite;
    metrics.padTotalLegForceN = safe_mean(sum(d.legForcesZ(:, idxPad), 1));
    metrics.minAltAglM        = min(d.altAgl);
    metrics.finalAltErrM      = safe_max(altErr(idxFinal));
    metrics.finalHorizErrM    = safe_max(horizErr(idxFinal));
    metrics.maxPhiDeg         = max(abs(d.eulerDeg(1, :)));
    metrics.maxThetaDeg       = max(abs(d.eulerDeg(2, :)));
    metrics.maxTiltDeg        = max(max(abs(d.eulerDeg(1:2, :))));
    metrics.maxRollAxialDeg   = max(abs(d.eulerDeg(3, :)));
    metrics.maxTvcDeflDeg     = max(max(abs(d.deltasDeg(1:2, :))));
    metrics.maxRollVaneDeg    = max(abs(d.deltasDeg(3, :)));
    metrics.minThrustN        = min(d.tReal);
    metrics.maxThrustN        = max(d.tReal);
    metrics.maxWindSpeedMS    = max(windSpeed);

    % KPIs opcionais por janela de fase (definidos por cada cenário em meta.stages)
    if isfield(meta, "stages") && isstruct(meta.stages)
        st = meta.stages;
        inWin = @(w) (d.t >= w(1)) & (d.t < w(2));
        if isfield(st, "hoverCheck")
            metrics.hoverAltErrM = safe_max(altErr(inWin(st.hoverCheck)));
        end
        if isfield(st, "gustRecov")
            metrics.gustRecovAltErrM   = safe_max(altErr(inWin(st.gustRecov)));
            metrics.gustRecovHorizErrM = safe_max(horizErr(inWin(st.gustRecov)));
        end
        if isfield(st, "cleanTraj")
            metrics.cleanTrackRmseM = safe_rmse(horizErr(inWin(st.cleanTraj)));
        end
        if isfield(st, "pertTraj")
            metrics.pertTrackRmseM = safe_rmse(horizErr(inWin(st.pertTraj)));
        end
    end

    if options.Print
        print_kpis(metrics, cfg, meta);
    end
end

function print_kpis(m, cfg, meta)
    P = cfg.P;
    scenName = get_field_or(meta, "name", "custom");
    hoverAlt = get_field_or(meta, "hoverAltAgl", max(0, max(cfg.SimCfg.stopTime * 0)));

    fprintf("\n=== KPIs — Andorinha VTVL 6-DoF (%s | %.1f s | h_AGL=%.1f m | m=%.2f kg) ===\n", ...
        scenName, cfg.SimCfg.stopTime, hoverAlt, P.mass);
    fprintf("  [0] Repouso na rampa (3 pernas)      : %.2f N (peso = %.2f N, min AGL = %+.4f m)\n", ...
        m.padTotalLegForceN, P.weight, m.minAltAglM);
    if isfield(m, "hoverAltErrM") && isfield(m, "cleanTrackRmseM")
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

function val = get_field_or(s, fld, fallback)
    if isfield(s, fld), val = s.(fld); else, val = fallback; end
end

function val = safe_max(x)
    if isempty(x), val = 0; else, val = max(x); end
end

function val = safe_mean(x)
    if isempty(x), val = 0; else, val = mean(x); end
end

function val = safe_rmse(x)
    if isempty(x), val = 0; else, val = sqrt(mean(x.^2)); end
end
