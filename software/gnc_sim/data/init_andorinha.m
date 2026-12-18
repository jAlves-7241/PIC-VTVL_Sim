function [cfg, refInput, meta] = init_andorinha(scenarioName)
%INIT_ANDORINHA Arranque do projeto AndorinhaGNC e preparação para "Run" no Simulink.
%   INIT_ANDORINHA() corre automaticamente ao abrir AndorinhaGNC.prj. Configura
%   o path, carrega o cenário por omissão ("flight_test"), sincroniza os valores
%   em andorinha_dict.sldd (apenas se alterados) e coloca refInput no Base Workspace
%   para poder clicar diretamente em "Run" no modelo andorinha_sim_top.slx.
%
%   INIT_ANDORINHA(scenarioName) permite preparar o Simulink para qualquer cenário:
%     init_andorinha("flight_test")   % missão de 4 fases (22.5 s) [omissão]
%     init_andorinha("hover")         % hover calmo (12.0 s)

    if nargin < 1 || strlength(string(scenarioName)) == 0
        scenarioName = "flight_test";
    end
    scenarioName = string(scenarioName);

    % 1. Configurar paths e pastas de cache (fonte única de verdade)
    dataDir = fileparts(mfilename("fullpath"));
    gncRoot = fileparts(dataDir);
    addpath(fullfile(gncRoot, "tools"));
    setup_paths();

    % 2. Garantir que andorinha_dict.sldd existe com os 12 contratos Simulink.Bus
    dictPath = fullfile(dataDir, "andorinha_dict.sldd");
    if ~isfile(dictPath)
        define_buses(dictPath);
    end

    % 3. Carregar o cenário pretendido (cada cenário define os seus próprios parâmetros)
    switch lower(scenarioName)
        case "flight_test"
            [cfg, refInput, meta] = scenario_flight_test(WindSeed=42);
        case "hover"
            [cfg, refInput, meta] = scenario_hover();
        otherwise
            error("init_andorinha:UnknownScenario", ...
                "Cenário desconhecido: '%s'. Opções: ""flight_test"", ""hover"".", scenarioName);
    end

    % 4. Sincronizar Data Dictionary (guarda em disco apenas se algum campo mudar)
    sync_params_to_dict(dictPath, cfg);

    % 5. Manter Base Workspace limpo de cópias duplicadas (apenas refInput p/ botão "Run")
    if nargout == 0
        evalin("base", "clear P S FSW E SimCfg NAV_MODE GUID_MODE CTRL_MODE");
        assignin("base", "refInput", refInput);
        fprintf("Andorinha VTVL pronto (%s | %.1f s): andorinha_dict.sldd sincronizado e refInput no Workspace.\n", ...
            meta.name, cfg.SimCfg.stopTime);
    end
end

function sync_params_to_dict(dictPath, cfg)
    dd = Simulink.data.dictionary.open(dictPath);
    dData = getSection(dd, "Design Data");
    entries = { ...
        "P",         cfg.P; ...
        "S",         cfg.S; ...
        "FSW",       cfg.FSW; ...
        "E",         cfg.E; ...
        "SimCfg",    cfg.SimCfg; ...
        "NAV_MODE",  cfg.SimCfg.navMode; ...
        "GUID_MODE", cfg.SimCfg.guidMode; ...
        "CTRL_MODE", cfg.SimCfg.ctrlMode ...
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
