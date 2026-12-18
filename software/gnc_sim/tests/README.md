# Testes Automatizados (`gnc_sim/tests/`)

Esta pasta contém a suíte de verificação automatizada (`matlab.unittest`) sobre a arquitetura modular (`andorinha_sim_top.slx`), reutilizando diretamente `scenarios/` e `tools/compute_flight_kpis.m` sem duplicar configuração nem lógica de KPIs:

- [`test_andorinha.m`](./test_andorinha.m):
  1. **`testAllModelsConnectivity`** — Verifica **0 linhas desligadas** e **0 portas desligadas** em todos os 17 modelos `.slx` do projeto (incluindo variantes ativas e inativas).
  2. **`testStandaloneModulesCompile`** — Confirma que os 9 submodelos de planta e sensores compilam isoladamente.
  3. **`testFlightTestNominal`** — Executa `run_scenario("flight_test", WindSeed=42)` silenciosamente e valida todos os KPIs físicos e de seguimento.
  4. **`testPerturbedPlantRobustness`** — Valida robustez real com `VehicleOverrides` ($m = 1{,}30\text{ kg}$, CG $-30\text{ mm}$, excentricidade XY) confirmando que `FSW.Nom` permanece fixo no modelo nominal.
  5. **`testAirDensityAndRollVaneDrag`** — Executa `scenario_hover` calmo com $\rho = 1{,}10\text{ kg/m}^3$ e verifica a razão física $T_{\text{real}}/T_{\text{cmd}} = (\rho/\rho_0)(1 - k_{D0} - k_{D2}\sin^2\delta_r)$.
  6. **`testHoverLateralStepAndHeading`** — Verifica seguimento calmo de degrau lateral `(X, Y)` combinado com rotação axial $\psi = 90^\circ$.

### Execução
```matlab
results = runtests("test_andorinha.m");
```
