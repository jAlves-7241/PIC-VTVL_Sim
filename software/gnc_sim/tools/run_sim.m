function [simOut, data] = run_sim(P, C, simCfg, refInput, options)
%RUN_SIM Executa andorinha_6dof.slx com referencia externa (Dataset) e extrai sinais.
%   [simOut, data] = RUN_SIM(P, C, simCfg, refInput) alimenta as 4 Root Inports
%   de andorinha_6dof.slx (h_ref, x_ref, y_ref, psi_ref) via setExternalInput e
%   devolve os sinais registados diretamente das Outports do modelo.
%
%   Opcoes Name=Value:
%     Enable3D (logical) : ativa janela Animacao_3D_6DoF (default = true)

    arguments
        P (1,1) struct
        C (1,1) struct
        simCfg (1,1) struct
        refInput (1,1) Simulink.SimulationData.Dataset
        options.Enable3D (1,1) logical = true
    end

    gncRoot = fileparts(fileparts(mfilename("fullpath")));
    addpath(fullfile(gncRoot, "data"), fullfile(gncRoot, "models"), ...
        fullfile(gncRoot, "scenarios"), fullfile(gncRoot, "tools"));

    workDir = fullfile(gncRoot, "work");
    if isfolder(workDir)
        Simulink.fileGenControl("set", CacheFolder=workDir, CodeGenFolder=workDir);
    end

    modelName = "andorinha_6dof";
    modelPath = fullfile(gncRoot, "models", modelName + ".slx");
    if ~isfile(modelPath)
        error("Modelo Simulink nao encontrado: %s", modelPath);
    end

    % Disponibiliza P, C, simCfg e refInput no Workspace para poder clicar "Run" no Simulink
    assignin("base", "P", P);
    assignin("base", "C", C);
    assignin("base", "simCfg", simCfg);
    assignin("base", "refInput", refInput);

    simIn = Simulink.SimulationInput(char(modelName));
    simIn = simIn.setVariable("P", P);
    simIn = simIn.setVariable("C", C);
    simIn = simIn.setVariable("simCfg", simCfg);
    simIn = simIn.setExternalInput(refInput);
    if options.Enable3D
        simIn = simIn.setBlockParameter(char(modelName + "/Animacao_3D_6DoF"), "u8", "on");
    else
        simIn = simIn.setBlockParameter(char(modelName + "/Animacao_3D_6DoF"), "u8", "off");
    end
    simOut = sim(simIn);

    % Outports: 1:Xe, 2:Euler_deg, 3:Deltas_deg, 4:T_real, 5:h_ref, 6:T_cmd, 7:vento, 8:ref
    yout = simOut.yout;
    t = yout{1}.Values.Time(:);
    n = numel(t);

    Xe = squeeze_to_rows(yout{1}.Values.Data, n);
    eulerDeg = squeeze_to_rows(yout{2}.Values.Data, n);
    deltasDeg = squeeze_to_rows(yout{3}.Values.Data, n);
    tReal = reshape(squeeze(yout{4}.Values.Data), n, 1);
    hRef = reshape(squeeze(yout{5}.Values.Data), n, 1);
    tCmd = reshape(squeeze(yout{6}.Values.Data), n, 1);
    vento = squeeze_to_rows(yout{7}.Values.Data, n);

    % Referencias reais consumidas pelo Controlador (registadas em out_ref)
    refMat = squeeze_to_rows(yout{8}.Values.Data, n);
    hRef = refMat(1, :).';
    xRef = refMat(2, :).';
    yRef = refMat(3, :).';
    psiRefDeg = rad2deg(refMat(4, :).');

    allFinite = all(isfinite(Xe(:))) && all(isfinite(eulerDeg(:))) && ...
                all(isfinite(deltasDeg(:))) && all(isfinite(tReal(:))) && ...
                all(isfinite(tCmd(:))) && all(isfinite(vento(:))) && ...
                all(isfinite(refMat(:)));

    data = struct( ...
        "t", t, ...
        "Xe", Xe, ...
        "alt", -Xe(3, :).', ...
        "hRef", hRef, ...
        "xRef", xRef, ...
        "yRef", yRef, ...
        "psiRefDeg", psiRefDeg, ...
        "eulerDeg", eulerDeg, ...
        "deltasDeg", deltasDeg, ...
        "tReal", tReal, ...
        "tCmd", tCmd, ...
        "vento", vento, ...
        "allFinite", allFinite ...
    );
end

function M = squeeze_to_rows(rawData, nSamples)
    M = squeeze(rawData);
    if size(M, 2) ~= nSamples
        M = M.';
    end
end
