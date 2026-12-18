# Inicialização de Parâmetros e *Data Dictionary* (`gnc_sim/data/`)

Esta pasta centraliza **exclusivamente contratos congelados e valores físicos/técnicos por omissão** (sem lógica de cenários nem perfis de vento específicos de ensaio):

- `FlightMode.m` — Enumeração dos estados de missão (`IDLE` até `ABORT`).
- `define_buses.m` — Definição em código dos 12 contratos congelados `Simulink.Bus`, guardados em `andorinha_dict.sldd`.
- `params_vehicle.m` — Parâmetros físicos reais do veículo (`P`). Aceita sobreposições (`params_vehicle(overrides)`) e recalcula automaticamente grandezas derivadas (`weight`, `leverTVC`, `footPosBody`).
- `params_sensors.m` — Parâmetros multi-taxa de ruído, *bias* e limites dos sensores (`S`).
- `params_fsw.m` — Parâmetros do software de bordo (`FSW`: taxas, modelo nominal `FSW.Nom`, Navegação, *Guidance*, PID/LQI).
- `params_env.m` — Ambiente físico base (`E`): atmosfera ISA calma (vento/rajadas/turbulência a zero por omissão) e propriedades de contacto das 3 pernas.
- `params_sim.m` — Configuração mínima consumida pelo Simulink (`SimCfg`: passo `Ts_sim`, `stopTime`, condições iniciais na rampa e seletores de variante `navMode`/`guidMode`/`ctrlMode`).
- `load_defaults.m` — Carregador puro em memória (`cfg = load_defaults(...)`) sem efeitos laterais em disco/workspace; mantém `FSW.Nom` fixo no veículo nominal mesmo quando `VehicleOverrides` perturba `cfg.P`.
- `init_andorinha.m` — Script leve de arranque do projeto `AndorinhaGNC.prj` (chama `setup_paths`, carrega o cenário por omissão `"flight_test"` ou `"hover"`, sincroniza `andorinha_dict.sldd` apenas se alterado e prepara `refInput` para clicar em "Run" no Simulink).
