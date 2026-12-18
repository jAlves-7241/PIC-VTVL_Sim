function [simOut, data] = run_sim(cfg, refInput, options)
%RUN_SIM Executa a simulação 6-DoF modular do Andorinha (andorinha_sim_top.slx).
%   [simOut, data] = RUN_SIM(cfg, refInput) executa com a estrutura modular cfg
%   (campos P, S, FSW, E, SimCfg) e o Dataset MissionCmdBus refInput.
%
%   Todos os parâmetros são injetados em memória via Simulink.SimulationInput
%   sem alterar ficheiros em disco (seguro para varrimentos e Monte Carlo).
%
%   Opções Name=Value:
%     Enable3D (logical) : ativa janela Animacao_3D_6DoF (omissão = true)

    arguments
        cfg (1,1) struct
        refInput (1,1) Simulink.SimulationData.Dataset
        options.Enable3D (1,1) logical = true
    end

    setup_paths();
    modelName = "andorinha_sim_top";

    % Manter Base Workspace sem cópias em conflito com o Data Dictionary
    evalin("base", "clear P S FSW E SimCfg NAV_MODE GUID_MODE CTRL_MODE");
    assignin("base", "refInput", refInput);

    % Configurar SimulationInput (sobrepõe andorinha_dict.sldd apenas em memória)
    simIn = Simulink.SimulationInput(char(modelName));
    simIn = setVariable(simIn, "P",         cfg.P);
    simIn = setVariable(simIn, "S",         cfg.S);
    simIn = setVariable(simIn, "FSW",       cfg.FSW);
    simIn = setVariable(simIn, "E",         cfg.E);
    simIn = setVariable(simIn, "SimCfg",    cfg.SimCfg);
    simIn = setVariable(simIn, "NAV_MODE",  cfg.SimCfg.navMode);
    simIn = setVariable(simIn, "GUID_MODE", cfg.SimCfg.guidMode);
    simIn = setVariable(simIn, "CTRL_MODE", cfg.SimCfg.ctrlMode);
    simIn = setExternalInput(simIn, refInput);

    load_system(modelName);
    animMatches = find_system(char(modelName), "SearchDepth", 2, "Name", "Animacao_3D_6DoF");
    if ~isempty(animMatches)
        animState = "off";
        if options.Enable3D
            animState = "on";
        end
        simIn = setBlockParameter(simIn, animMatches{1}, "u8", char(animState));
    end

    simOut = sim(simIn);

    % Extrair sinais estruturados das 4 Outports de Bus:
    %   yout{1}: out_plant | yout{2}: out_nav | yout{3}: out_guid | yout{4}: out_act
    plant = simOut.yout{1}.Values;
    nav   = simOut.yout{2}.Values;
    guid  = simOut.yout{3}.Values;
    act   = simOut.yout{4}.Values;

    t = plant.Xe.Time(:);
    n = numel(t);

    Xe         = to_rows(plant.Xe.Data, n);
    Ve         = to_rows(plant.Ve.Data, n);
    eulerDeg   = rad2deg(to_rows(plant.euler.Data, n));
    deltasDeg  = rad2deg(to_rows(plant.deltas_real.Data, n));
    tReal      = reshape(squeeze(plant.T_real.Data), n, 1);
    legForcesZ = to_rows(plant.leg_forces_z.Data, n);
    windNed    = to_rows(plant.wind_ned.Data, n);

    % Alinhar sinais discretos do FSW (50/400 Hz) com o vetor de tempo da planta
    posRef = to_rows(resample_ts(guid.pos_ref_ned, t), n);
    psiRef = reshape(resample_ts(guid.psi_ref, t), n, 1);
    tCmd   = reshape(resample_ts(act.T_cmd, t), n, 1);

    altCg   = -Xe(3, :).';
    altAgl  = altCg - cfg.P.yCG;
    hCgRef  = -posRef(3, :).';
    hAglRef = hCgRef - cfg.P.yCG;

    allFinite = all(isfinite(Xe(:))) && all(isfinite(Ve(:))) && ...
                all(isfinite(eulerDeg(:))) && all(isfinite(deltasDeg(:))) && ...
                all(isfinite(tReal(:))) && all(isfinite(tCmd(:)));

    data = struct( ...
        "t",          t, ...
        "Xe",         Xe, ...
        "Ve",         Ve, ...
        "altCg",      altCg, ...
        "altAgl",     altAgl, ...
        "hCgRef",     hCgRef, ...
        "hAglRef",    hAglRef, ...
        "xRef",       posRef(1, :).', ...
        "yRef",       posRef(2, :).', ...
        "psiRefDeg",  rad2deg(psiRef), ...
        "eulerDeg",   eulerDeg, ...
        "deltasDeg",  deltasDeg, ...
        "tReal",      tReal, ...
        "tCmd",       tCmd, ...
        "legForcesZ", legForcesZ, ...
        "windNed",    windNed, ...
        "nav",        nav, ...
        "allFinite",  allFinite ...
    );
end

function M = to_rows(rawData, nSamples)
    M = squeeze(rawData);
    if size(M, 2) ~= nSamples
        M = M.';
    end
end

function vals = resample_ts(tsObj, tTarget)
    % Interpolação em patamar (ZOH) para sinais discretos do FSW
    tSrc = tsObj.Time(:);
    raw  = squeeze(tsObj.Data);
    if isvector(raw)
        vals = interp1(tSrc, double(raw(:)), tTarget, "previous", "extrap");
    else
        if size(raw, 1) ~= numel(tSrc)
            raw = raw.';
        end
        vals = interp1(tSrc, double(raw), tTarget, "previous", "extrap");
    end
end
