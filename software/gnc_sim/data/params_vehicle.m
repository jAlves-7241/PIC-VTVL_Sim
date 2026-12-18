function P = params_vehicle(overrides)
%PARAMS_VEHICLE Parâmetros físicos reais do protótipo Andorinha VTVL.
%   P = PARAMS_VEHICLE() devolve os parâmetros físicos nominais da planta.
%   P = PARAMS_VEHICLE(overrides) aplica campos de uma struct opcional (ex.:
%   struct("mass", 1.30, "yCG", 0.401)) e recalcula automaticamente todas as
%   grandezas derivadas (weight, leverTVC, vbatVoc0, footPosBody).
%
%   Esta estrutura representa a planta física REAL na simulação (separada de
%   FSW.Nom para permitir ensaios honestos de robustez quando massa/CG variam).
%
%   Referenciais:
%     NED   : +X Norte, +Y Este, +Z Baixo (z = 0 corresponde ao plano do solo)
%     Corpo : Origem no CG, +Z ao longo do eixo longitudinal para o bocal

    % --- Gravidade e Propriedades de Massa ---
    P.g          = 9.80665;             % [m/s^2] gravidade padrão
    P.mass       = 1.20;                % [kg]    massa total à descolagem (teto 1.30 kg)
    P.yCG        = 0.431;               % [m]     altura do CG acima do solo em repouso
    P.cgOffsetXY = [0.0; 0.0];          % [m]     excentricidade lateral do CG [x; y]
    P.yTVC       = 0.240;               % [m]     altura do pivô do gimbal TVC acima do solo

    % Tensor de inércia no CG [kg*m^2] (atualizar diretamente a partir do CAD)
    Ixx = 0.072;
    Iyy = 0.072;
    Izz = 0.0050;
    P.inertia = diag([Ixx, Iyy, Izz]);

    % --- Bateria 6S LiPo (Descarga, Queda de Tensão e Escala de Impulsão) ---
    P.enableBatteryModel  = false;      % [-]     false = tensão fixa vbatNom; true = modelo 6S dinâmico
    P.vbatNom             = 22.8;       % [V]     tensão nominal 6S em carga (3.8 V/célula)
    P.vbatFull            = 25.2;       % [V]     tensão em circuito aberto a 100% SoC (4.2 V/célula)
    P.vbatMin             = 18.0;       % [V]     limite inferior físico de tensão (3.0 V/célula)
    P.vbatCapAh           = 1.50;       % [Ah]    capacidade nominal da bateria 6S (1500 mAh)
    P.vbatSoc0            = 1.00;       % [-]     estado de carga inicial SoC_0 (0..1)
    P.vbatInternalR       = 0.04;       % [Ohm]   resistência interna do pack 6S + cablagem (0.03-0.05)
    P.vbatTau             = 0.02;       % [s]     constante de tempo de polarização da bateria
    P.vbatCurrentMax      = 85.0;       % [A]     corrente de pico da EDF a T_max (calibrar Bancada 1)
    P.vbatCurrentAvionics = 1.5;        % [A]     consumo base de aviónica, FC, sensores e servos
    P.vbatThrustExp       = 2.0;        % [-]     expoente p_v de escala de impulsão (1.8-2.0, Bancada 1)
    P.vbatSocBp           = [0.00, 0.05, 0.10, 0.20, 0.30, 0.40, 0.50, 0.60, 0.70, 0.80, 0.90, 1.00]; % [-] breakpoints SoC
    P.vbatVocTable        = [19.80, 21.18, 21.96, 22.38, 22.62, 22.80, 23.04, 23.34, 23.70, 24.12, 24.66, 25.20]; % [V] curva OCV 6S

    % --- Propulsão Elétrica (EDF 70 mm 6S) ---
    P.airDensityRef  = 1.225;           % [kg/m^3] massa volúmica de referência ISA (rho_0)
    P.thrustMax      = 2.60 * P.g * 0.85 * (P.vbatNom / 25.0)^2; % [N] (~18.02 N instalados @ rho_0, vbatNom)
    P.edfTau         = 0.10;            % [s]     constante de tempo 1.ª ordem EDF + ESC
    P.edfTorqueCoeff = 0.0018;          % [N*m/N] contra-torque residual líquido k_Q
    P.rotorInertia   = 1.2e-5;          % [kg*m^2] inércia polar do rotor da EDF
    P.rotorMaxOmega  = 3800.0;          % [rad/s] velocidade angular máxima do rotor (~36k RPM)
    P.rotorSpinDir   = 1.0;             % [+1/-1] sentido de rotação do rotor (confirmar Bancada 1)
    P.escDelay       = 0.005;           % [s]     atraso de transporte ESC + saída da FC

    % --- Gimbal TVC (2 eixos) e Aletas Internas Diferenciais de Roll ---
    P.tvcLimitNom    = deg2rad(5.0);    % [rad]   limite nominal de controlo em software (+/-5 deg)
    P.tvcLimitMech   = deg2rad(10.0);   % [rad]   batente mecânico físico (+/-10 deg)
    P.tvcMisalignXY  = [0.0; 0.0];      % [rad]   desalinhamento estático de montagem (Monte Carlo)
    P.rollVaneLimit  = deg2rad(20.0);   % [rad]   limite de deflexão das aletas de roll (+/-20 deg)
    P.rollVaneCoeff  = 0.012;           % [N*m/(N*rad)] eficácia de binário das 2 aletas
    P.rollVaneDrag0  = 0.0;             % [-]     perda estática a delta_r=0 (0 se já no fator 0.85)
    P.rollVaneDrag2  = 0.35;            % [-]     perda de impulsão induzida (k_D2 * sin^2(delta_r))
    P.servoWn        = 35.0;            % [rad/s] frequência natural de 2.ª ordem dos servos
    P.servoZeta      = 0.70;            % [-]     coeficiente de amortecimento dos servos
    P.servoRateLimit = deg2rad(600.0);  % [rad/s] velocidade angular máxima (~0.10 s/60 deg)
    P.servoDelay     = 0.005;           % [s]     atraso de transporte dos servos

    % --- Aerodinâmica (Corpo Esbelto H/D ~ 9.1) ---
    P.dragLinear   = [0.22; 0.22; 0.10];      % [N/(m/s)]     arrasto linear a baixa velocidade
    P.dragQuadArea = [0.06; 0.06; 0.015];     % [m^2]         C_D * A_ref (eixos corpo X, Y, Z)
    P.cpOffsetZ    = -0.05;                   % [m]           cota Z do CP no corpo (-Z = acima do CG)
    P.rotDamping   = [0.008; 0.008; 0.0015];  % [N*m/(rad/s)] amortecimento aerodinâmico rotacional

    % --- Geometria do Trem de Aterragem (3 Pernas — ICD) ---
    P.footRadius   = 0.235;             % [m]   raio horizontal dos pés face ao eixo central
    P.legAnglesDeg = [30; 150; 270];    % [deg] 3 pernas a 120 deg (setor de 90 deg livre p/ MTF-01P)

    % --- Braços de Posição (Lever Arms) dos Sensores no Corpo (ICD) ---
    P.mtfLeverArmBody = [0.000; 0.082; 0.081]; % [m] posição do MicoAir MTF-01P relativa ao CG
    P.imuLeverArmBody = [0.000; 0.000; 0.000]; % [m] posição da IMU da FC relativa ao CG

    % Aplicar eventuais sobreposições de parâmetros antes de calcular derivados
    if nargin >= 1 && isstruct(overrides) && ~isempty(fieldnames(overrides))
        flds = fieldnames(overrides);
        for k = 1:numel(flds)
            P.(flds{k}) = overrides.(flds{k});
        end
    end

    % --- Grandezas Derivadas (sempre coerentes com mass, yCG, yTVC, footRadius, vbatSoc0) ---
    P.weight   = P.mass * P.g;
    P.leverTVC = P.yCG - P.yTVC;
    P.vbatVoc0 = interp1(P.vbatSocBp, P.vbatVocTable, min(max(P.vbatSoc0, 0.0), 1.0), "linear");
    ang = deg2rad(P.legAnglesDeg(:).');
    P.footPosBody = [ ...
        P.footRadius * cos(ang); ...
        P.footRadius * sin(ang); ...
        repmat(P.yCG, 1, numel(ang)) ...
    ];
end
