# Ferramentas de Simulação e Pós-Processamento (`gnc_sim/tools/`)

Utilitários puros e reutilizáveis (**sem parâmetros nem trajetórias de cenários hardcoded**):

| Ficheiro | Inputs Principais | Outputs Principais | Função |
| :--- | :--- | :--- | :--- |
| `setup_paths.m` | *(nenhum)* | `gncRoot` | Fonte única de verdade para adicionar subpastas de `gnc_sim` ao path e apontar cache/codegen para `work/` |
| `run_sim.m` | `cfg, refInput, Enable3D` | `simOut, data` | Executa `andorinha_sim_top.slx` via `SimulationInput` em memória e extrai os sinais dos 4 *Buses* de saída |
| `traj_smooth_step.m` | `t, y0, yTarget, tStart, rateMax, smoothTau` | `y` | Primitiva genérica de perfil suave (degrau $\to$ limitador de velocidade $\to$ filtro exponencial 1.ª ordem) |
| `traj_waypoints_xy.m` | `t, waypoints, tStart, tEnd, smoothWindowS` | `xRef, yRef` | Primitiva genérica de seguimento horizontal suave por *waypoints* com suavização gaussiana nos cantos |
| `make_mission_ref.m` | `t, hAglRef, xRef, yRef, psiRef, P, ArmTime` | `refInput` (`Dataset`) | Converte perfis AGL/XY/$\psi$ em `MissionCmdBus` (cota CG NED, *feedforward* de velocidade via `gradient` e *arming*) |
| `make_ref_input.m` | `t, posRefNed, velRefNed, accRefNed, psiRef, ...` | `refInput` (`Dataset`) | Empacota vetores temporais num `Simulink.SimulationData.Dataset` compatível com `MissionCmdBus` |
| `compute_flight_kpis.m` | `data, cfg, meta, Print` | `metrics` | Cálculo centralizado de KPIs físicos e por fase (partilhado entre `run_scenario` e `test_andorinha`) |
| `plot_flight_dashboard.m` | `data, cfg, meta` | `fig` | Gera o painel gráfico 2×2 estilizado para qualquer cenário |
| `style_dashboard.m` | `fig, axesList, options` | *(formata figura)* | Dimensiona a janela ao ecrã, adiciona folga nos eixos e adapta cores automaticamente entre modo Claro e Escuro |

---

## Convenções Matemáticas Relevantes

1. **Conversão Altura AGL $\leftrightarrow$ Cota NED do CG (`make_mission_ref.m` e `run_sim.m`):**
   $$z_{\text{CG,ref}} = -(h_{\text{AGL,ref}} + y_{\text{CG}}), \qquad h_{\text{AGL}} = -X_{e,z} - y_{\text{CG}}$$

2. **Alinhamento Temporal de Sinais Multi-Taxa (`run_sim.m`):**
   Os sinais discretos de `out_guid` (50 Hz) e `out_act` (400 Hz) são projetados sobre o vetor de tempo da planta (2000 Hz) por interpolação em patamar (*Zero-Order Hold*, `"previous"`), preservando exatamente o valor mantido pela controladora entre amostras.
