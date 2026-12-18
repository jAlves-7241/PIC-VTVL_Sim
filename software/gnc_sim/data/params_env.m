function E = params_env()
%PARAMS_ENV Parâmetros de ambiente: ar, vento, rajadas, turbulência e solo (3 pernas).

    % --- Atmosfera ---
    E.airDensity = 1.225;                  % [kg/m^3] massa volúmica do ar ao nível do mar (ISA)

    % --- Perfil de Vento e Rajadas (NED) ---
    E.windBaseNed   = [0.0; 0.0; 0.0];     % [m/s] vento médio constante [N; E; D]
    E.gustStart     = 6.0;                 % [s]   início da rajada oblíqua isolada
    E.gustEnd       = 7.7;                 % [s]   fim da rajada oblíqua isolada
    E.gustTau       = 0.25;                % [s]   suavização de 1.ª ordem da rajada
    E.gustVecNed    = [2.0; 2.5; 0.0];     % [m/s] vetor de rajada (~3.2 m/s)
    E.windTurbStart = 15.5;                % [s]   início da janela de turbulência aleatória
    E.windTurbStd   = [1.1; 1.1; 0.20];    % [m/s] desvio padrão da turbulência (0 = desligado)
    E.windTurbTs    = 0.35;                % [s]   período de correlação das rajadas aleatórias
    E.windTurbSeed  = [23341; 23342; 23343];

    % --- Modelo de Contacto com o Solo (por perna) ---
    % 3 pernas x 600 N/m = 1800 N/m rigidez total -> ~6.5 mm compressão estática na rampa
    % 3 pernas x 50 N*s/m = 150 N*s/m amortecimento total -> aterragem bem amortecida, sem ressalto
    E.legK          = 600.0;               % [N/m]   rigidez vertical por pé
    E.legC          = 50.0;                % [N*s/m] amortecimento vertical por pé
    E.legLatC       = 30.0;                % [N*s/m] coeficiente viscoso lateral por pé
    E.legFrictionMu = 0.70;                % [-]     limite de atrito de Coulomb (|F_lat| <= mu*F_N)
end
