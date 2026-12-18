function cfg = load_defaults(options)
%LOAD_DEFAULTS Carrega em memória a configuração base (P, S, FSW, E, SimCfg).
%   cfg = LOAD_DEFAULTS() devolve uma estrutura pura em memória sem tocar no
%   Data Dictionary (andorinha_dict.sldd) nem no Base Workspace.
%
%   Nota de robustez: FSW.Nom é construído a partir do veículo NOMINAL, mesmo
%   quando VehicleOverrides perturba a planta física real cfg.P!
%
%   Opções Name=Value:
%     VehicleOverrides (struct) : sobreposições aplicadas à planta física P
%     SensorOverrides  (struct) : sobreposições aplicadas aos sensores S
%     EnvOverrides     (struct) : sobreposições aplicadas ao ambiente E
%     SimOverrides     (struct) : sobreposições aplicadas a SimCfg

    arguments
        options.VehicleOverrides (1,1) struct = struct()
        options.SensorOverrides  (1,1) struct = struct()
        options.EnvOverrides     (1,1) struct = struct()
        options.SimOverrides     (1,1) struct = struct()
    end

    % Modelo nominal fixo para FSW.Nom (independente de perturbações em P)
    P_nom = params_vehicle();
    FSW   = params_fsw(P_nom);

    % Planta física real (com eventuais perturbações e derivados recalculados)
    P = params_vehicle(options.VehicleOverrides);

    % Sensores
    S = params_sensors();
    if ~isempty(fieldnames(options.SensorOverrides))
        flds = fieldnames(options.SensorOverrides);
        for k = 1:numel(flds)
            S.(flds{k}) = options.SensorOverrides.(flds{k});
        end
    end

    % Ambiente (calmo por omissão) e configuração Simulink (alinhada com P.yCG)
    E      = params_env(options.EnvOverrides);
    SimCfg = params_sim(P, options.SimOverrides);

    cfg = struct("P", P, "S", S, "FSW", FSW, "E", E, "SimCfg", SimCfg);
end
