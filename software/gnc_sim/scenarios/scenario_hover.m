function [cfg, refInput, meta] = scenario_hover(options)
%SCENARIO_HOVER Define um cenário calmo de descolagem vertical e hover (+ degrau opcional).
%   [cfg, refInput, meta] = SCENARIO_HOVER() configura atmosfera ISA calma (sem
%   vento/rajadas), descolagem a 0.5 s e estabilização a 3.0 m AGL durante 12 s.
%
%   Opções Name=Value:
%     StopTime         (double) : duração da simulação [s] (omissão = 12.0)
%     TakeoffTime      (double) : instante de arming/descolagem [s] (omissão = 0.5)
%     HoverAltAgl      (double) : altura alvo AGL [m] (omissão = 3.0)
%     TargetStepTime   (double) : instante de degrau lateral/psi [s] (omissão = 4.0)
%     TargetX          (double) : alvo Norte X [m] (omissão = 0.0)
%     TargetY          (double) : alvo Este Y [m] (omissão = 0.0)
%     TargetPsiDeg     (double) : alvo de roll axial psi [deg] (omissão = 0.0)
%     HorizSpeedMax    (double) : velocidade máx. do degrau XY [m/s] (omissão = 0.5)
%     InitEulerDeg     (3x1)    : inclinação inicial [phi; theta; psi] [deg]
%     VehicleOverrides (struct) : perturbações opcionais na planta física P
%     EnvOverrides     (struct) : sobreposições opcionais no ambiente E (ex.: airDensity)
%     SimOverrides     (struct) : sobreposições opcionais em SimCfg

    arguments
        options.StopTime         (1,1) double {mustBePositive} = 12.0
        options.TakeoffTime      (1,1) double {mustBeNonnegative} = 0.5
        options.HoverAltAgl      (1,1) double {mustBeNonnegative} = 3.0
        options.TargetStepTime   (1,1) double {mustBeNonnegative} = 4.0
        options.TargetX          (1,1) double {mustBeFinite} = 0.0
        options.TargetY          (1,1) double {mustBeFinite} = 0.0
        options.TargetPsiDeg     (1,1) double {mustBeFinite} = 0.0
        options.HorizSpeedMax    (1,1) double {mustBePositive} = 0.5
        options.InitEulerDeg     (3,1) double {mustBeFinite} = [0.0; 0.0; 0.0]
        options.VehicleOverrides (1,1) struct = struct()
        options.EnvOverrides     (1,1) struct = struct()
        options.SimOverrides     (1,1) struct = struct()
    end

    simSpec = struct( ...
        "stopTime",     options.StopTime, ...
        "initEulerRad", deg2rad(options.InitEulerDeg) ...
    );
    flds = fieldnames(options.SimOverrides);
    for k = 1:numel(flds)
        simSpec.(flds{k}) = options.SimOverrides.(flds{k});
    end

    % Ambiente calmo por omissão (params_env já define vento/rajadas a zero)
    cfg = load_defaults( ...
        VehicleOverrides=options.VehicleOverrides, ...
        EnvOverrides=options.EnvOverrides, ...
        SimOverrides=simSpec);

    % Trajetória suave na grelha de 50 Hz do Guidance
    dt = cfg.FSW.Rates.Ts_slow;
    t  = (0:dt:cfg.SimCfg.stopTime).';

    hAgl0   = max(0.0, -cfg.SimCfg.initPosNed(3) - cfg.P.yCG);
    hAglRef = traj_smooth_step(t, hAgl0, options.HoverAltAgl, options.TakeoffTime, 1.2, 0.60);
    xRef    = traj_smooth_step(t, 0.0, options.TargetX, options.TargetStepTime, options.HorizSpeedMax, 0.0);
    yRef    = traj_smooth_step(t, 0.0, options.TargetY, options.TargetStepTime, options.HorizSpeedMax, 0.0);
    psiRef  = deg2rad(options.TargetPsiDeg) * double(t >= options.TargetStepTime);

    refInput = make_mission_ref(t, hAglRef, xRef, yRef, psiRef, cfg.P, ArmTime=options.TakeoffTime);

    meta = struct( ...
        "name",        "hover", ...
        "title",       sprintf("Andorinha VTVL — Ensaio Hover Calmo (%.1f m AGL)", options.HoverAltAgl), ...
        "takeoffTime", options.TakeoffTime, ...
        "hoverAltAgl", options.HoverAltAgl, ...
        "trajWindow",  [0.0, cfg.SimCfg.stopTime], ...
        "stages",      struct("finalRecov", [max(0.0, cfg.SimCfg.stopTime - 1.5), cfg.SimCfg.stopTime]) ...
    );
end
