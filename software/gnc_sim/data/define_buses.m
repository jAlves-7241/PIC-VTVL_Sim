function define_buses(dictPath)
%DEFINE_BUSES Cria os 12 contratos congelados Simulink.Bus em andorinha_dict.sldd.
%   Corre este script sempre que um sinal de Bus for adicionado ou alterado.
%   Manter as definições em código MATLAB simples facilita a leitura e revisão em Git.
%
%   Buses criados (ver software/README.md Secção 5):
%     1.  PlantStateBus     - Estado físico real 6-DoF, força específica, atuadores e vento
%     2.  SensorBus         - Medições dos sensores multi-taxa
%     3.  NavStateBus       - Estado estimado (Ground Truth ou Mahony + KFs)
%     4.  MissionCmdBus     - Comandos do operador / GCS e referências externas
%     5.  GuidanceCmdBus    - Modo de voo, arming e setpoints de posição/velocidade/aceleração
%     6.  WrenchCmdBus      - Impulsão e momentos desejados no corpo (T, Mx, My, Mz)
%     7.  ActuatorCmdBus    - Comandos finais para EDF e servos TVC/Roll
%     8.  EnvBus            - Ambiente externo: vento NED e massa volúmica do ar
%     9.  PropulsionBus     - Forças/momentos TVC+Roll e estados dos atuadores/bateria
%     10. AeroLoadsBus      - Arrasto aerodinâmico, momento CP e acoplamento giroscópico
%     11. GroundLoadsBus    - Forças e momentos de contacto das 3 pernas no solo
%     12. RigidBodyStateBus - Estados integrados 6-DoF (realimentação sem loop algébrico)

    if nargin < 1 || strlength(string(dictPath)) == 0
        dataDir = fileparts(mfilename("fullpath"));
        dictPath = fullfile(dataDir, "andorinha_dict.sldd");
    end

    % -------------------------------------------------------------------------
    % 1. PlantStateBus (env_and_plant.slx -> sensors_suite.slx e visualização)
    % -------------------------------------------------------------------------
    PlantStateBus = make_bus({ ...
        make_elem("Xe",           [3 1], "double"), ... % [m]       Posição do CG em NED (z=0 solo)
        make_elem("Ve",           [3 1], "double"), ... % [m/s]     Velocidade do CG em NED
        make_elem("Vb",           [3 1], "double"), ... % [m/s]     Velocidade do CG no corpo
        make_elem("Ab_spec",      [3 1], "double"), ... % [m/s^2]   Força específica no corpo (verdade IMU)
        make_elem("q",            [4 1], "double"), ... % [-]       Quaternião NED -> Corpo
        make_elem("euler",        [3 1], "double"), ... % [rad]     Ângulos Euler ZYX [phi; theta; psi]
        make_elem("DCM",          [3 3], "double"), ... % [-]       Matriz de rotação NED -> Corpo
        make_elem("omega",        [3 1], "double"), ... % [rad/s]   Taxas angulares no corpo [p; q; r]
        make_elem("omega_dot",    [3 1], "double"), ... % [rad/s^2] Aceleração angular no corpo
        make_elem("T_real",       1,     "double"), ... % [N]       Impulsão real da EDF
        make_elem("deltas_real",  [3 1], "double"), ... % [rad]     Posição real [dx; dy; dr]
        make_elem("rotor_omega",  1,     "double"), ... % [rad/s]   Velocidade angular real do rotor EDF
        make_elem("vbat_real",    1,     "double"), ... % [V]       Tensão real da bateria
        make_elem("leg_forces_z", [3 1], "double"), ... % [N]       Força normal em cada uma das 3 pernas
        make_elem("wind_ned",     [3 1], "double")  ... % [m/s]     Vento ambiente real em NED
    });

    % -------------------------------------------------------------------------
    % 2. SensorBus (sensors_suite.slx -> navigation.slx)
    % -------------------------------------------------------------------------
    SensorBus = make_bus({ ...
        make_elem("imu_accel",    [3 1], "double"),  ... % [m/s^2] Acelerómetro a 400 Hz
        make_elem("imu_gyro",     [3 1], "double"),  ... % [rad/s] Giroscópio a 400 Hz
        make_elem("lidar_range",  1,     "double"),  ... % [m]     Distância inclinada LiDAR MTF-01P (100 Hz)
        make_elem("lidar_valid",  1,     "boolean"), ... % [-]     Flag de validade do LiDAR (100 Hz)
        make_elem("optflow_rate", [2 1], "double"),  ... % [rad/s] Taxas de Optical Flow MTF-01P (100 Hz)
        make_elem("optflow_qual", 1,     "uint8"),   ... % [0-255] Qualidade do Optical Flow (100 Hz)
        make_elem("baro_alt",     1,     "double"),  ... % [m]     Altitude barométrica (50 Hz)
        make_elem("esc_erpm",     1,     "double"),  ... % [rad/s] Telemetria eRPM do ESC (100 Hz)
        make_elem("vbat_meas",    1,     "double")   ... % [V]     Leitura de tensão da bateria (100 Hz)
    });

    % -------------------------------------------------------------------------
    % 3. NavStateBus (navigation.slx -> guidance.slx e control.slx)
    % -------------------------------------------------------------------------
    NavStateBus = make_bus({ ...
        make_elem("pos_ned",      [3 1], "double"),  ... % [m]     Posição estimada do CG em NED
        make_elem("vel_ned",      [3 1], "double"),  ... % [m/s]   Velocidade estimada do CG em NED
        make_elem("alt_agl",      1,     "double"),  ... % [m]     Altura estimada dos pés acima do solo (AGL)
        make_elem("q",            [4 1], "double"),  ... % [-]     Quaternião estimado NED -> Corpo
        make_elem("euler",        [3 1], "double"),  ... % [rad]   Ângulos Euler estimados [phi; theta; psi]
        make_elem("omega_filt",   [3 1], "double"),  ... % [rad/s] Taxas angulares pré-filtradas [p; q; r]
        make_elem("gyro_bias",    [3 1], "double"),  ... % [rad/s] Bias estimado do giroscópio
        make_elem("nav_healthy",  1,     "boolean")  ... % [-]     Estado de saúde do estimador
    });

    % -------------------------------------------------------------------------
    % 4. MissionCmdBus (Cenário externo / GCS -> guidance.slx)
    % -------------------------------------------------------------------------
    MissionCmdBus = make_bus({ ...
        make_elem("arm_cmd",      1,     "boolean"), ... % [-]     Comando de arming do operador
        make_elem("launch_cmd",   1,     "boolean"), ... % [-]     Gatilho de descolagem / início de missão
        make_elem("abort_cmd",    1,     "boolean"), ... % [-]     Comando de abortagem de emergência
        make_elem("gcs_link_ok",  1,     "boolean"), ... % [-]     Estado da ligação de telemetria (GCS)
        make_elem("ext_pos_ref",  [3 1], "double"),  ... % [m]     Referência externa [x; y; z_cg_ref] NED
        make_elem("ext_vel_ref",  [3 1], "double"),  ... % [m/s]   Feedforward de velocidade em NED
        make_elem("ext_acc_ref",  [3 1], "double"),  ... % [m/s^2] Feedforward de aceleração em NED
        make_elem("ext_psi_ref",  1,     "double")   ... % [rad]   Referência de roll axial psi
    });

    % -------------------------------------------------------------------------
    % 5. GuidanceCmdBus (guidance.slx -> control.slx)
    % -------------------------------------------------------------------------
    GuidanceCmdBus = make_bus({ ...
        make_elem("flight_mode",       1,     "Enum: FlightMode"), ... % Estado atual da missão
        make_elem("armed",             1,     "boolean"),          ... % Autorização mestre de atuação
        make_elem("reset_integrators", 1,     "boolean"),          ... % Reset dos integradores (solo/desarmado)
        make_elem("ctrl_mode",         1,     "uint8"),            ... % 0:PosVel 1:Vel 2:Acc 3:Att
        make_elem("pos_ref_ned",       [3 1], "double"),           ... % [m]     Setpoint de posição CG em NED
        make_elem("vel_ref_ned",       [3 1], "double"),           ... % [m/s]   Setpoint / FF de velocidade NED
        make_elem("accel_ff_ned",      [3 1], "double"),           ... % [m/s^2] Feedforward de aceleração NED
        make_elem("psi_ref",           1,     "double")            ... % [rad]   Setpoint de roll axial
    });

    % -------------------------------------------------------------------------
    % 6. WrenchCmdBus (control.slx -> mixer_tvc_roll.slx)
    % -------------------------------------------------------------------------
    WrenchCmdBus = make_bus({ ...
        make_elem("T_cmd", 1,     "double"),  ... % [N]   Impulsão total desejada
        make_elem("M_cmd", [3 1], "double"),  ... % [N*m] Momentos desejados no corpo [Mx; My; Mz]
        make_elem("armed", 1,     "boolean")  ... % [-]   Sinal mestre de arming
    });

    % -------------------------------------------------------------------------
    % 7. ActuatorCmdBus (mixer_tvc_roll.slx -> vehicle_plant.slx)
    % -------------------------------------------------------------------------
    ActuatorCmdBus = make_bus({ ...
        make_elem("T_cmd",  1, "double"),  ... % [N]   Comando de impulsão da EDF
        make_elem("dx_cmd", 1, "double"),  ... % [rad] Comando do gimbal eixo X
        make_elem("dy_cmd", 1, "double"),  ... % [rad] Comando do gimbal eixo Y
        make_elem("dr_cmd", 1, "double"),  ... % [rad] Comando das aletas diferenciais de roll
        make_elem("armed",  1, "boolean")  ... % [-]   Sinal mestre de arming
    });

    % -------------------------------------------------------------------------
    % 8. EnvBus (environment.slx -> vehicle_plant.slx)
    % -------------------------------------------------------------------------
    EnvBus = make_bus({ ...
        make_elem("wind_ned",    [3 1], "double"), ... % [m/s]    Vento ambiente real em NED
        make_elem("air_density", 1,     "double")  ... % [kg/m^3] Massa volúmica do ar (rho)
    });

    % -------------------------------------------------------------------------
    % 9. PropulsionBus (actuators_propulsion.slx -> aerodynamics & rigid_body_6dof)
    % -------------------------------------------------------------------------
    PropulsionBus = make_bus({ ...
        make_elem("F_TVC",       [3 1], "double"), ... % [N]     Força de impulsão TVC no corpo
        make_elem("M_TVC",       [3 1], "double"), ... % [N*m]   Momento TVC + aletas + reação rotor
        make_elem("T_real",      1,     "double"), ... % [N]     Impulsão real da EDF
        make_elem("deltas_real", [3 1], "double"), ... % [rad]   Posição real [dx; dy; dr]
        make_elem("rotor_omega", 1,     "double"), ... % [rad/s] Velocidade angular real do rotor
        make_elem("vbat_real",   1,     "double")  ... % [V]     Tensão real da bateria
    });

    % -------------------------------------------------------------------------
    % 10. AeroLoadsBus (aerodynamics.slx -> rigid_body_6dof.slx)
    % -------------------------------------------------------------------------
    AeroLoadsBus = make_bus({ ...
        make_elem("F_aero", [3 1], "double"), ... % [N]   Arrasto linear + quadrático no corpo
        make_elem("M_aero", [3 1], "double"), ... % [N*m] Momento CP + amortecimento rotacional
        make_elem("M_gyro", [3 1], "double")  ... % [N*m] Momento giroscópico do rotor EDF
    });

    % -------------------------------------------------------------------------
    % 11. GroundLoadsBus (landing_gear.slx -> rigid_body_6dof.slx)
    % -------------------------------------------------------------------------
    GroundLoadsBus = make_bus({ ...
        make_elem("F_ground",     [3 1], "double"), ... % [N]   Força total de contacto das 3 pernas
        make_elem("M_ground",     [3 1], "double"), ... % [N*m] Momento total de contacto das 3 pernas
        make_elem("leg_forces_z", [3 1], "double")  ... % [N]   Força normal vertical em cada perna
    });

    % -------------------------------------------------------------------------
    % 12. RigidBodyStateBus (rigid_body_6dof.slx -> feedback p/ aero e landing_gear)
    %     Contém apenas estados integrados (sem feedthrough direto -> 0 loops algébricos)
    % -------------------------------------------------------------------------
    RigidBodyStateBus = make_bus({ ...
        make_elem("Xe",    [3 1], "double"), ... % [m]     Posição do CG em NED (z=0 solo)
        make_elem("Ve",    [3 1], "double"), ... % [m/s]   Velocidade do CG em NED
        make_elem("Vb",    [3 1], "double"), ... % [m/s]   Velocidade do CG no corpo
        make_elem("q",     [4 1], "double"), ... % [-]     Quaternião NED -> Corpo
        make_elem("euler", [3 1], "double"), ... % [rad]   Ângulos Euler ZYX [phi; theta; psi]
        make_elem("DCM",   [3 3], "double"), ... % [-]     Matriz de rotação NED -> Corpo
        make_elem("omega", [3 1], "double")  ... % [rad/s] Taxas angulares no corpo [p; q; r]
    });

    % -------------------------------------------------------------------------
    % Guardar todos os Buses no Data Dictionary (andorinha_dict.sldd)
    % -------------------------------------------------------------------------
    if isfile(dictPath)
        dd = Simulink.data.dictionary.open(dictPath);
    else
        dd = Simulink.data.dictionary.create(dictPath);
    end
    dData = getSection(dd, "Design Data");

    busNames = { ...
        "PlantStateBus",     PlantStateBus; ...
        "SensorBus",         SensorBus; ...
        "NavStateBus",       NavStateBus; ...
        "MissionCmdBus",     MissionCmdBus; ...
        "GuidanceCmdBus",    GuidanceCmdBus; ...
        "WrenchCmdBus",      WrenchCmdBus; ...
        "ActuatorCmdBus",    ActuatorCmdBus; ...
        "EnvBus",            EnvBus; ...
        "PropulsionBus",     PropulsionBus; ...
        "AeroLoadsBus",      AeroLoadsBus; ...
        "GroundLoadsBus",    GroundLoadsBus; ...
        "RigidBodyStateBus", RigidBodyStateBus ...
    };

    for k = 1:size(busNames, 1)
        assignin(dData, busNames{k, 1}, busNames{k, 2});
    end

    saveChanges(dd);
    close(dd);
end

% =========================================================================
% Funções auxiliares simples
% =========================================================================
function busObj = make_bus(elemCell)
    busObj = Simulink.Bus;
    elems(numel(elemCell), 1) = Simulink.BusElement;
    for k = 1:numel(elemCell)
        elems(k) = elemCell{k};
    end
    busObj.Elements = elems;
end

function elem = make_elem(name, dims, dataType)
    elem = Simulink.BusElement;
    elem.Name = char(name);
    elem.Dimensions = dims;
    elem.DataType = char(dataType);
    elem.Complexity = "real";
    elem.SampleTime = -1;
end
