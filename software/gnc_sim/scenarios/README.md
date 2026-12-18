# Cenários de Voo (`gnc_sim/scenarios/`)

Cada cenário é **autocontido**: define explicitamente a sua duração, perfil de vento/rajadas/turbulência, condições iniciais, trajetória de referência (`MissionCmdBus`) e janelas de avaliação (`meta.stages`) a partir dos *defaults* calmos em `data/load_defaults.m`.

### Ficheiros
- `scenario_flight_test.m` — Construtor do ensaio unificado de 4 fases (22,5 s): repouso nas 3 pernas $\to$ descolagem e *hover* a 3 m AGL $\to$ rajada oblíqua (6,0–7,7 s) $\to$ *zigzag* limpo (10,5–15,5 s) $\to$ *zigzag* com turbulência (15,5–20,5 s).
- `scenario_hover.m` — Construtor de ensaio calmo de descolagem e *hover* (12 s por omissão), com degrau lateral `(X, Y)`, rotação axial `psi` e inclinação inicial configuráveis.
- `run_scenario.m` — Executor unificado para qualquer cenário (`run_scenario("flight_test")`, `run_scenario("hover", Enable3D=false)`), integrando `run_sim`, `compute_flight_kpis` e `plot_flight_dashboard`.
- `run_flight_test.m` — Atalho rápido retrocompatível para `run_scenario("flight_test" | "hover", ...)`.

### Exemplos de Utilização
```matlab
run_scenario("flight_test")                              % gráficos + 3D + KPIs
run_scenario("hover", Enable3D=false)                    % hover calmo sem janela 3D
run_scenario("flight_test", WindSeed=42, PlotResults=false, Enable3D=false)
```
