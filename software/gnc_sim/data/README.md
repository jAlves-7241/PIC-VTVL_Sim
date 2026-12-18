# Inicialização de Parâmetros e *Data Dictionary* (`gnc_sim/data/`)

Esta pasta centraliza todas as interfaces congeladas do Simulink e os parâmetros modulares do projeto:

- `FlightMode.m` — Enumeração dos estados de missão (`IDLE` até `ABORT`).
- `define_buses.m` — Definição em código dos 12 contratos congelados `Simulink.Bus`, guardados em `andorinha_dict.sldd`.
- `params_vehicle.m` — Parâmetros físicos reais do veículo (`P`), sincronizados com o ICD de Hardware/CAD.
- `params_sensors.m` — Parâmetros multi-taxa de ruído, *bias* e vibração dos sensores (`S`).
- `params_fsw.m` — Parâmetros do software de bordo (`FSW`: taxas, modelo nominal, Navegação, *Guidance*, PID/LQI).
- `params_env.m` — Parâmetros de ambiente: ar, vento, rajadas, turbulência e contacto das 3 pernas (`E`).
- `init_andorinha.m` — Script único de arranque, executado automaticamente ao abrir `AndorinhaGNC.prj`.
