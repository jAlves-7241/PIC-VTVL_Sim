# Ferramentas de Simulação e Pós-Processamento (`gnc_sim/tools/`)

## Resumo dos Utilitários

| Ficheiro | Inputs Principais | Outputs Principais | Função |
| :--- | :--- | :--- | :--- |
| `run_sim.m` | `P, S, FSW, E, SimCfg, refInput, enable3D` | `simOut, data` | Executa `andorinha_sim_top.slx` via `SimulationInput` (sem alterar ficheiros em disco) e extrai todos os sinais dos 4 *Buses* de saída |
| `build_flight_reference.m` | `SimCfg, P, FSW, mode` | `refInput, stages` | Gera trajetória suave 3D (`"mission"` 4 fases ou `"hover"`), *feedforward* de velocidade e sinais de *arming* a 50 Hz |
| `make_ref_input.m` | `t, posRefNed, velRefNed, accRefNed, psiRef, ...` | `refInput` (`Dataset`) | Empacota vetores num `Simulink.SimulationData.Dataset` compatível com o contrato `MissionCmdBus` |
| `style_dashboard.m` | `fig, axesList, options` | *(formata figura)* | Dimensiona a janela ao ecrã, adiciona folga nos eixos e adapta cores automaticamente entre tema Claro e Escuro do MATLAB |

---

## Equações e Convenções Relevantes

1. **Conversão Altura AGL $\leftrightarrow$ Cota NED do CG (`build_flight_reference.m` e `run_sim.m`):**
   - Com o solo físico em $z_n = 0$ e a altura do CG em repouso $y_{\text{CG}}$:
     $$z_{\text{CG,ref}} = -(h_{\text{AGL,ref}} + y_{\text{CG}}), \qquad h_{\text{AGL}} = -X_{e,z} - y_{\text{CG}}$$

2. **Suavização de Referência Vertical (`build_flight_reference.m`):**
   - Limitador de taxa seguido de filtro exponencial discreto de 1.ª ordem com período $\Delta t = T_{s,\text{slow}} = 0{,}02\text{ s}$:
     $$\alpha = e^{-\Delta t / \tau_{\text{ref}}}, \qquad \Delta h[k] = \alpha\,\Delta h[k-1] + (1 - \alpha)\,\Delta h_{\text{rate}}[k-1]$$
   - *Feedforward* de velocidade obtido por diferenciação centrada (`gradient`) da posição suavizada.

3. **Alinhamento Temporal de Sinais Multi-Taxa (`run_sim.m`):**
   - Os sinais discretos de `out_guid` (50 Hz) e `out_act` (400 Hz) são projetados sobre o vetor de tempo da planta (2000 Hz) por interpolação em patamar (*Zero-Order Hold*, `"previous"`), preservando exatamente o valor mantido pela controladora entre amostras.
