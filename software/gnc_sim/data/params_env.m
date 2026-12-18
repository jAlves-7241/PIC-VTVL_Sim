function E = params_env(overrides)
%PARAMS_ENV Parâmetros físicos de ambiente por omissão (atmosfera ISA calma e solo 3 pernas).
%   E = PARAMS_ENV() devolve um ambiente calmo (sem vento/rajadas/turbulência).
%   E = PARAMS_ENV(overrides) aplica sobreposições de cenário (ex.: rajadas,
%   turbulência ou variação de densidade do ar).
%
%   Nota: Perfis de vento específicos de cada ensaio devem ser definidos no
%   respetivo ficheiro em scenarios/ (ex.: scenario_flight_test.m).

    % --- Atmosfera (ISA ao nível do mar) ---
    E.airDensity = 1.225;                  % [kg/m^3] massa volúmica do ar (rho)

    % --- Perfil de Vento e Perturbações (NED — calmo por omissão) ---
    E.windBaseNed   = [0.0; 0.0; 0.0];     % [m/s] vento médio constante [N; E; D]
    E.gustStart     = 0.0;                 % [s]   início da rajada isolada
    E.gustEnd       = 0.0;                 % [s]   fim da rajada isolada
    E.gustTau       = 0.25;                % [s]   constante de tempo de suavização (>0)
    E.gustVecNed    = [0.0; 0.0; 0.0];     % [m/s] vetor de rajada (0 = desligada)
    E.windTurbStart = 0.0;                 % [s]   início da janela de turbulência
    E.windTurbStd   = [0.0; 0.0; 0.0];     % [m/s] desvio padrão da turbulência (0 = desligada)
    E.windTurbTs    = 0.35;                % [s]   período de correlação da turbulência (>0)
    E.windTurbSeed  = [23341; 23342; 23343];

    % --- Modelo de Contacto com o Solo (por perna) ---
    % 3 pernas x 600 N/m = 1800 N/m rigidez total -> ~6.5 mm compressão estática na rampa
    % 3 pernas x 50 N*s/m = 150 N*s/m amortecimento total -> aterragem bem amortecida
    E.legK          = 600.0;               % [N/m]   rigidez vertical por pé
    E.legC          = 50.0;                % [N*s/m] amortecimento vertical por pé
    E.legLatC       = 30.0;                % [N*s/m] coeficiente viscoso lateral por pé
    E.legFrictionMu = 0.70;                % [-]     limite de atrito de Coulomb (|F_lat| <= mu*F_N)

    if nargin >= 1 && isstruct(overrides) && ~isempty(fieldnames(overrides))
        flds = fieldnames(overrides);
        for k = 1:numel(flds)
            E.(flds{k}) = overrides.(flds{k});
        end
    end
end
