# Cenários de Voo (`gnc_sim/scenarios/`)

Cada cenário configura parâmetros/ambiente, constrói a referência `MissionCmdBus` (ou ativa *Guidance* em malha fechada), executa `tools/run_sim.m`, imprime KPIs físicos e gera gráficos estilizados:

- `run_flight_test.m` — Ensaio unificado de 4 fases: repouso nas 3 pernas $\to$ descolagem e *hover* a 3 m AGL $\to$ rajada oblíqua com momento aerodinâmico de CP $\to$ *zigzag* limpo $\to$ *zigzag* com turbulência.
- *(Próximas fases)* `run_vtvl_mission.m` — Missão autónoma `TAKEOFF → HOVER → DESCENT → FLARE → TOUCHDOWN`.
- *(Próximas fases)* `run_montecarlo.m` — Análise de robustez ($\ge 100$ corridas) com dispersões de massa, CG, inércias, desalinhamento TVC e vento.
