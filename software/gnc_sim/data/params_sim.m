function SimCfg = params_sim(P, overrides)
%PARAMS_SIM Configuração do integrador, condições iniciais e variantes Simulink.
%   SimCfg = PARAMS_SIM(P) devolve apenas os parâmetros consumidos diretamente
%   pelos modelos Simulink (sem parâmetros de trajetória de cenário).
%   SimCfg = PARAMS_SIM(P, overrides) aplica sobreposições opcionais.

    if nargin < 1 || isempty(P)
        P = params_vehicle();
    end

    % --- Integrador físico (ode4, divisor inteiro de 400 / 100 / 50 Hz) ---
    SimCfg.Ts_sim   = 0.0005;              % [s] 2000 Hz
    SimCfg.stopTime = 12.0;                % [s] duração base (sobreposta por cada cenário)

    % --- Condições iniciais (repouso vertical nas 3 pernas, solo em z = 0) ---
    SimCfg.initPosNed    = [0.0; 0.0; -P.yCG]; % [m]   posição inicial do CG em NED
    SimCfg.initVelBody   = [0.0; 0.0; 0.0];    % [m/s] velocidade inicial no corpo
    SimCfg.initEulerRad  = [0.0; 0.0; 0.0];    % [rad] atitude inicial [phi; theta; psi]
    SimCfg.initOmegaBody = [0.0; 0.0; 0.0];    % [rad/s] taxas angulares iniciais [p; q; r]

    % --- Seletores de Variante FSW (0 = Baseline atual) ---
    %   navMode  : 0 = Ideal_GroundTruth | 1 = PreFilter_Mahony_LinearKF (Fase C)
    %   guidMode : 0 = External_Ref      | 1 = Stateflow_FSM_Flare (Fase D)
    %   ctrlMode : 0 = Cascaded_PID_Vel  | 1 = LQI_Multivariable (Fase D)
    SimCfg.navMode  = 0;
    SimCfg.guidMode = 0;
    SimCfg.ctrlMode = 0;

    if nargin >= 2 && isstruct(overrides) && ~isempty(fieldnames(overrides))
        flds = fieldnames(overrides);
        for k = 1:numel(flds)
            SimCfg.(flds{k}) = overrides.(flds{k});
        end
    end
end
