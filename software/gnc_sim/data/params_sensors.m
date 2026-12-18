function S = params_sensors()
%PARAMS_SENSORS Parâmetros multi-taxa de ruído, bias e vibração dos sensores.
%   Utilizado por models/sensors/sensors_suite.slx (Fase C / Fase 2 do projeto).

    % --- IMU (400 Hz, Dual IMU na Matek H743-SLIM V3) ---
    S.imuAccelNoiseStd = [0.15; 0.15; 0.20];          % [m/s^2] desvio padrão do ruído branco
    S.imuAccelBias     = [0.05; -0.04; 0.08];         % [m/s^2] bias constante inicial
    S.imuGyroNoiseStd  = deg2rad([0.15; 0.15; 0.15]); % [rad/s] desvio padrão do ruído branco
    S.imuGyroBias      = deg2rad([0.20; -0.15; 0.10]);% [rad/s] bias constante inicial
    S.edfVibAccelAmp   = 1.5;                         % [m/s^2] pico de vibração EDF à impulsão máx.
    S.edfVibGyroAmp    = deg2rad(2.0);                % [rad/s] pico de vibração no giroscópio

    % --- LiDAR MicoAir MTF-01P (100 Hz) ---
    S.lidarNoiseStd    = 0.010;                       % [m]     precisão ~+/-2 cm
    S.lidarRangeMin    = 0.02;                        % [m]     alcance mínimo válido
    S.lidarRangeMax    = 8.00;                        % [m]     alcance máximo válido
    S.lidarMaxTiltRad  = deg2rad(30.0);               % [rad]   meio-cone máximo válido p/ solo

    % --- Optical Flow MicoAir MTF-01P (100 Hz) ---
    S.optflowNoiseStd   = 0.05;                       % [rad/s] ruído nas taxas de fluxo ótico
    S.optflowMinHeight  = 0.08;                       % [m]     altura mínima para leitura válida
    S.optflowMaxHeight  = 8.00;                       % [m]     altura máxima para leitura válida
    S.optflowMaxTiltRad = deg2rad(30.0);              % [rad]   meio-cone máximo válido p/ solo

    % --- Barómetro DPS310 (50 Hz) ---
    S.baroNoiseStd     = 0.15;                        % [m]     desvio padrão de altitude barométrica
    S.baroBias         = 0.0;                         % [m]     desvio inicial de referência
    S.baroGroundEffect = 0.0;                         % [m]     enviesamento opcional por efeito de solo

    % --- Telemetria ESC (100 Hz) ---
    S.erpmNoiseStd     = 10.0;                        % [rad/s] ruído de medição de rotação
    S.vbatNoiseStd     = 0.05;                        % [V]     ruído do sensor de tensão

    % --- Sementes Aleatórias (determinísticas por omissão) ---
    S.seedAccel        = [101; 102; 103];
    S.seedGyro         = [201; 202; 203];
    S.seedLidar        = 301;
    S.seedOptFlow      = [401; 402];
    S.seedBaro         = 501;
end
