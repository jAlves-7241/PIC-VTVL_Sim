function FSW = params_fsw(P_nom)
%PARAMS_FSW Parâmetros do Software de Bordo (Taxas, Modelo Nominal, Nav, Guid, Ctrl).
%   P_nom é copiado para FSW.Nom no arranque para que o software de bordo
%   mantenha o seu modelo nominal fixo mesmo quando a planta real P é perturbada.

    if nargin < 1
        P_nom = params_vehicle();
    end

    % =========================================================================
    % 1. PERÍODOS DE AMOSTRAGEM MULTI-TAXA DA CONTROLADORA DE VOO
    % =========================================================================
    FSW.Rates.Ts_fast = 0.0025; % [s] 400 Hz: IMU, Pré-filtros, Mahony, Atitude/Taxas, Mixer
    FSW.Rates.Ts_med  = 0.0100; % [s] 100 Hz: LiDAR/Optical Flow, updates KF, Posição/Velocidade
    FSW.Rates.Ts_slow = 0.0200; % [s]  50 Hz: Barómetro, Stateflow Guidance, Failsafes

    % =========================================================================
    % 2. MODELO NOMINAL CONHECIDO PELO SOFTWARE DE BORDO (independente de P)
    % =========================================================================
    FSW.Nom.g              = P_nom.g;
    FSW.Nom.mass           = P_nom.mass;
    FSW.Nom.weight         = P_nom.weight;
    FSW.Nom.yCG            = P_nom.yCG;
    FSW.Nom.leverTVC       = P_nom.leverTVC;
    FSW.Nom.inertia        = P_nom.inertia;
    FSW.Nom.thrustMax      = P_nom.thrustMax;
    FSW.Nom.edfTorqueCoeff = P_nom.edfTorqueCoeff;
    FSW.Nom.rollVaneCoeff  = P_nom.rollVaneCoeff;
    FSW.Nom.tvcLimitNom    = P_nom.tvcLimitNom;
    FSW.Nom.rollVaneLimit  = P_nom.rollVaneLimit;
    FSW.Nom.mtfLeverArm    = P_nom.mtfLeverArmBody;
    FSW.Nom.minThrustAlloc = 0.40 * P_nom.weight; % [N] piso seguro para normalização 1/T

    % =========================================================================
    % 3. AFINAÇÃO DA NAVEGAÇÃO / ESTIMADORES (Fase C)
    % =========================================================================
    FSW.Nav.gyroLpfHz   = 50.0;   % [Hz] frequência de corte do LPF Biquad no giroscópio
    FSW.Nav.accelLpfHz  = 25.0;   % [Hz] frequência de corte do LPF Biquad no acelerómetro
    FSW.Nav.mahonyKp    = 1.0;    % [-]  ganho proporcional do filtro de Mahony
    FSW.Nav.mahonyKi    = 0.05;   % [-]  ganho integral de bias do giroscópio
    FSW.Nav.accGateG    = 0.35;   % [g]  ignora correção de gravidade se |a - g| > limiar

    % =========================================================================
    % 4. PARÂMETROS DE GUIAMENTO DE MISSÃO E FAILSAFES (Fase D)
    % =========================================================================
    FSW.Guid.abortTiltRad    = deg2rad(35.0); % [rad] limiar autónomo de abortagem
    FSW.Guid.vbatMinCrit     = 19.8;          % [V]   corte crítico (3.3 V/célula em 6S)
    FSW.Guid.gcsTimeoutS     = 2.0;           % [s]   timeout de perda de telemetria
    FSW.Guid.hoverAltAgl     = 3.0;           % [m]   altitude alvo de hover (AGL)
    FSW.Guid.hoverHoldTimeS  = 5.0;           % [s]   duração padrão de hover
    FSW.Guid.climbSpeedMax   = 1.2;           % [m/s] velocidade máxima de subida
    FSW.Guid.descentSpeedMax = 1.0;           % [m/s] velocidade máxima de descida
    FSW.Guid.flareAltAgl     = 1.2;           % [m]   altura AGL de início do flare
    FSW.Guid.touchdownSpeed  = 0.20;          % [m/s] velocidade vertical alvo no toque
    FSW.Guid.flarePower      = 1.5;           % [-]   expoente da curva suave de flare

    % =========================================================================
    % 5. CONTROLADOR PID EM CASCATA (Posição -> Velocidade -> Atitude -> Taxas)
    % =========================================================================
    Ixx = P_nom.inertia(1, 1);
    Izz = P_nom.inertia(3, 3);

    % --- Canal Vertical (100 Hz): erro_h -> vh_ref -> az_des [m/s^2] ---
    FSW.Ctrl.PID.posAltP     = 1.4;           % [1/s]   ganho P externo de altitude
    FSW.Ctrl.PID.maxClimbVel = 2.0;           % [m/s]   velocidade máx. comandada a subir
    FSW.Ctrl.PID.maxDescVel  = 1.5;           % [m/s]   velocidade máx. comandada a descer
    FSW.Ctrl.PID.velAltP     = 2.8;           % [1/s]   ganho P interno de velocidade vertical
    FSW.Ctrl.PID.velAltI     = 0.9;           % [1/s^2] ganho I interno de velocidade vertical
    FSW.Ctrl.PID.velAltD     = 0.15;          % [-]     amortecimento leve de velocidade vertical
    FSW.Ctrl.PID.velAltN     = 20.0;          % [rad/s] filtro da derivada
    FSW.Ctrl.PID.maxAccelUp  = 6.0;           % [m/s^2] aceleração máx. comandada p/ cima
    FSW.Ctrl.PID.maxAccelDn  = -5.0;          % [m/s^2] aceleração máx. comandada p/ baixo
    FSW.Ctrl.PID.minCosTilt  = cos(deg2rad(35.0)); % piso de segurança p/ 1/(cos phi cos theta)

    % --- Canal Horizontal (100 Hz): erro_xy -> vxy_ref -> axy_des [m/s^2] ---
    FSW.Ctrl.PID.posHorizP   = 1.1;           % [1/s]   ganho P externo de posição XY
    FSW.Ctrl.PID.maxHorizVel = 2.0;           % [m/s]   velocidade horizontal máx. comandada
    FSW.Ctrl.PID.velHorizP   = 1.7;           % [1/s]   ganho P interno de velocidade XY
    FSW.Ctrl.PID.velHorizI   = 0.30;          % [1/s^2] ganho I interno de velocidade XY
    FSW.Ctrl.PID.velHorizD   = 0.0;           % [-]     sem derivada (limpo para Optical Flow)
    FSW.Ctrl.PID.velHorizN   = 10.0;          % [rad/s]
    FSW.Ctrl.PID.maxTiltRad  = deg2rad(12.0); % [rad]   inclinação máxima comandada
    FSW.Ctrl.PID.minVertAcc  = 0.5 * P_nom.g; % [m/s^2] piso p/ conversão m/T -> ângulo

    % --- Malhas de Atitude e Taxas Angulares (400 Hz): erro -> taxa_ref -> [Mx; My; Mz] ---
    FSW.Ctrl.PID.attTiltP      = 5.0;               % [1/s] ganho P externo de atitude (phi, theta)
    FSW.Ctrl.PID.attRollP      = 3.5;               % [1/s] ganho P externo de roll axial (psi)
    FSW.Ctrl.PID.rateLimitTilt = deg2rad(120.0);    % [rad/s]
    FSW.Ctrl.PID.rateLimitRoll = deg2rad(90.0);     % [rad/s]

    FSW.Ctrl.PID.rateTiltP     = 9.0 * Ixx;         % [N*m/(rad/s)]
    FSW.Ctrl.PID.rateTiltI     = 3.0 * Ixx;         % [N*m/rad]
    FSW.Ctrl.PID.rateTiltD     = 0.18 * Ixx;        % [N*m/(rad/s^2)]
    FSW.Ctrl.PID.rateRollP     = 8.5 * Izz;         % [N*m/(rad/s)]
    FSW.Ctrl.PID.rateRollI     = 3.0 * Izz;         % [N*m/rad]
    FSW.Ctrl.PID.rateRollD     = 0.12 * Izz;        % [N*m/(rad/s^2)]
    FSW.Ctrl.PID.rateN         = 50.0;              % [rad/s]
    FSW.Ctrl.PID.maxMomentTilt = 0.50;              % [N*m]
    FSW.Ctrl.PID.maxMomentRoll = 0.10;              % [N*m]

    % =========================================================================
    % 6. RESERVA PARA CONTROLADOR LQI (Sintetizado na Fase D via linearize_hover.m)
    % =========================================================================
    FSW.Ctrl.LQI.Kx = zeros(4, 12);
    FSW.Ctrl.LQI.Ki = zeros(4, 4);
end
