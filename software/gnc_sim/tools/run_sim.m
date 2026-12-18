function [simOut, data] = run_sim(P, S, FSW, E, SimCfg, refInput, enable3D)
%RUN_SIM Executa a simulação 6-DoF modular do Andorinha (andorinha_sim_top.slx).
%   [simOut, data] = RUN_SIM(P, S, FSW, E, SimCfg, refInput, enable3D)
%
%   Todos os parâmetros são injetados em memória via Simulink.SimulationInput
%   sem alterar os ficheiros em disco (seguro para varrimentos e Monte Carlo).

    if nargin < 7 || isempty(enable3D)
        enable3D = true;
    end

    gncRoot = fileparts(fileparts(mfilename("fullpath")));
    folders = [ ...
        fullfile(gncRoot, "data"), ...
        fullfile(gncRoot, "models"), ...
        fullfile(gncRoot, "models", "env"), ...
        fullfile(gncRoot, "models", "plant"), ...
        fullfile(gncRoot, "models", "sensors"), ...
        fullfile(gncRoot, "models", "fsw"), ...
        fullfile(gncRoot, "scenarios"), ...
        fullfile(gncRoot, "tools")];
    for k = 1:numel(folders)
        if isfolder(folders(k))
            addpath(folders(k));
        end
    end

    workDir = fullfile(gncRoot, "work");
    if isfolder(workDir)
        Simulink.fileGenControl("set", CacheFolder=workDir, CodeGenFolder=workDir);
    end

    modelName = "andorinha_sim_top";

    % Manter Base Workspace sem cópias em conflito com o Data Dictionary
    evalin("base", "clear P S FSW E SimCfg NAV_MODE GUID_MODE CTRL_MODE");
    assignin("base", "refInput", refInput);

    % Configurar SimulationInput (sobrepõe andorinha_dict.sldd apenas em memória)
    simIn = Simulink.SimulationInput(char(modelName));
    simIn = setVariable(simIn, "P",         P);
    simIn = setVariable(simIn, "S",         S);
    simIn = setVariable(simIn, "FSW",       FSW);
    simIn = setVariable(simIn, "E",         E);
    simIn = setVariable(simIn, "SimCfg",    SimCfg);
    simIn = setVariable(simIn, "NAV_MODE",  SimCfg.navMode);
    simIn = setVariable(simIn, "GUID_MODE", SimCfg.guidMode);
    simIn = setVariable(simIn, "CTRL_MODE", SimCfg.ctrlMode);
    simIn = setExternalInput(simIn, refInput);

    load_system(modelName);
    animMatches = find_system(char(modelName), "SearchDepth", 2, "Name", "Animacao_3D_6DoF");
    if ~isempty(animMatches)
        animBlock = animMatches{1};
        if enable3D
            simIn = setBlockParameter(simIn, animBlock, "u8", "on");
        else
            simIn = setBlockParameter(simIn, animBlock, "u8", "off");
        end
    end

    simOut = sim(simIn);

    % Extrair sinais estruturados das 4 Outports de Bus do modelo principal:
    %   yout{1}: out_plant (PlantStateBus)
    %   yout{2}: out_nav   (NavStateBus)
    %   yout{3}: out_guid  (GuidanceCmdBus)
    %   yout{4}: out_act   (ActuatorCmdBus)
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
    altAgl  = altCg - P.yCG;
    hCgRef  = -posRef(3, :).';
    hAglRef = hCgRef - P.yCG;

    allFinite = all(isfinite(Xe(:))) && all(isfinite(Ve(:))) && ...
                all(isfinite(eulerDeg(:))) && all(isfinite(deltasDeg(:))) && ...
                all(isfinite(tReal(:))) && all(isfinite(tCmd(:)));

    data.t          = t;
    data.Xe         = Xe;
    data.Ve         = Ve;
    data.altCg      = altCg;
    data.altAgl     = altAgl;
    data.hCgRef     = hCgRef;
    data.hAglRef    = hAglRef;
    data.xRef       = posRef(1, :).';
    data.yRef       = posRef(2, :).';
    data.psiRefDeg  = rad2deg(psiRef);
    data.eulerDeg   = eulerDeg;
    data.deltasDeg  = deltasDeg;
    data.tReal      = tReal;
    data.tCmd       = tCmd;
    data.legForcesZ = legForcesZ;
    data.windNed    = windNed;
    data.nav        = nav;
    data.allFinite  = allFinite;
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
