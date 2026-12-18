function [P, S, FSW, E, SimCfg, refInput] = init_andorinha()
%INIT_ANDORINHA Carrega todos os parâmetros modulares e sincroniza andorinha_dict.sldd.
%   Corre automaticamente ao abrir o projeto AndorinhaGNC.prj, ou manualmente
%   antes de clicar em "Run" no modelo Simulink andorinha_sim_top.slx.
%
%   Estruturas devolvidas:
%     P        : Parâmetros físicos reais do veículo (sincronizados com o ICD)
%     S        : Parâmetros de sensores multi-taxa (ruído, bias, vibração)
%     FSW      : Software de bordo (Taxas, Modelo Nominal, Nav, Guid, Ctrl)
%     E        : Ambiente (Ar, Vento, Rajadas, Turbulência e Solo 3 Pernas)
%     SimCfg   : Passo de simulação, condições iniciais, cenário e seletores de variante
%     refInput : Dataset externo por omissão (MissionCmdBus)

    % Garantir que todas as pastas do projeto estão no path do MATLAB
    dataDir = fileparts(mfilename("fullpath"));
    gncRoot = fileparts(dataDir);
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

    % Garantir que andorinha_dict.sldd existe com os 7 contratos Simulink.Bus
    dictPath = fullfile(dataDir, "andorinha_dict.sldd");
    if ~isfile(dictPath)
        define_buses(dictPath);
    end

    % 1. Carregar estruturas modulares
    P   = params_vehicle();
    S   = params_sensors();
    FSW = params_fsw(P);
    E   = params_env();

    % 2. Configuração da simulação e seletores de variante
    %    O plano do solo está em z_n = 0, logo o CG em repouso está em z = -P.yCG.
    SimCfg.Ts_sim        = 0.0005;              % [s] 2000 Hz (divisor inteiro de 400/100/50 Hz)
    SimCfg.stopTime      = 22.5;                % [s] duração da missão padrão
    SimCfg.initPosNed    = [0.0; 0.0; -P.yCG];  % [m] em repouso vertical nas 3 pernas
    SimCfg.initVelBody   = [0.0; 0.0; 0.0];     % [m/s]
    SimCfg.initEulerRad  = [0.0; 0.0; 0.0];     % [rad] [phi; theta; psi]
    SimCfg.initOmegaBody = [0.0; 0.0; 0.0];     % [rad/s] [p; q; r]

    % Parâmetros de trajetória (modo External_Ref)
    SimCfg.takeoffTime    = 0.5;                % [s] instante de arming + início de subida
    SimCfg.hoverAltAgl    = 3.0;                % [m] altura alvo dos pés acima do solo (AGL)
    SimCfg.climbRateMax   = 1.2;                % [m/s]
    SimCfg.horizSpeedMax  = 0.5;                % [m/s]
    SimCfg.refAltTau      = 0.60;               % [s] suavização da referência vertical
    SimCfg.targetStepTime = 4.0;                % [s] instante de degrau lateral (modo hover)
    SimCfg.targetX        = 0.0;                % [m]
    SimCfg.targetY        = 0.0;                % [m]
    SimCfg.targetPsiRad   = 0.0;                % [rad]

    % Seletores de Variante ativos (0 = Baseline atual)
    %   navMode  : 0 = Ideal_GroundTruth | 1 = PreFilter_Mahony_LinearKF (Fase C)
    %   guidMode : 0 = External_Ref      | 1 = Stateflow_FSM_Flare (Fase D)
    %   ctrlMode : 0 = Cascaded_PID_Vel  | 1 = LQI_Multivariable (Fase D)
    SimCfg.navMode  = 0;
    SimCfg.guidMode = 0;
    SimCfg.ctrlMode = 0;

    % 3. Gerar referência externa por omissão (grelha de 50 Hz do Guidance)
    refInput = build_flight_reference(SimCfg, P, FSW);

    % 4. Sincronizar valores no Data Dictionary (fonte única de verdade p/ todos os modelos)
    sync_params_to_dict(dictPath, P, S, FSW, E, SimCfg);

    % 5. Manter Base Workspace limpo de cópias duplicadas (apenas refInput p/ botão "Run")
    if nargout == 0
        evalin("base", "clear P S FSW E SimCfg NAV_MODE GUID_MODE CTRL_MODE");
        assignin("base", "refInput", refInput);
        fprintf("Parâmetros Andorinha VTVL sincronizados em andorinha_dict.sldd (refInput pronto no Workspace).\n");
    end
end

function sync_params_to_dict(dictPath, P, S, FSW, E, SimCfg)
    dd = Simulink.data.dictionary.open(dictPath);
    dData = getSection(dd, "Design Data");
    entries = { ...
        "P",         P; ...
        "S",         S; ...
        "FSW",       FSW; ...
        "E",         E; ...
        "SimCfg",    SimCfg; ...
        "NAV_MODE",  SimCfg.navMode; ...
        "GUID_MODE", SimCfg.guidMode; ...
        "CTRL_MODE", SimCfg.ctrlMode ...
    };
    changed = false;
    for k = 1:size(entries, 1)
        key = entries{k, 1};
        val = entries{k, 2};
        if ~exist(dData, key) || ~isequaln(getValue(getEntry(dData, key)), val)
            assignin(dData, key, val);
            changed = true;
        end
    end
    if changed
        saveChanges(dd);
    end
    close(dd);
end
