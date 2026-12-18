# Testes Automatizados (`gnc_sim/tests/`)

Esta pasta contém a suíte de testes automatizados (`matlab.unittest`) para a arquitetura modular (`andorinha_sim_top.slx`):

- [`test_andorinha.m`](./test_andorinha.m):
  1. **`testAllModelsConnectivity`** — Verifica **0 linhas desligadas** e **0 portas desligadas** em todos os 17 modelos `.slx` do projeto (incluindo variantes ativas e inativas).
  2. **`testUnifiedMissionNominal`** — Executa o ensaio completo de 4 fases (`WindSeed = 42`) e valida equilíbrio na rampa (3 pernas), hover, recuperação pós-rajada, seguimento zigzag limpo/turbulento e limites físicos de atitude/atuadores.
  3. **`testPerturbedPlantRobustness`** — Valida robustez real com planta `P` perturbada ($m = 1{,}30\text{ kg}$, CG $-30\text{ mm}$, excentricidade lateral) face ao modelo nominal `FSW.Nom` fixo.
  4. **`testStandaloneModulesCompile`** — Confirma que os módulos da planta (`environment`, `actuators_propulsion`, `landing_gear`, `vehicle_plant`) e os sensores modulares (`sensor_imu`, `sensor_mtf01p`, `sensor_baro`, `sensor_esc_telemetry`, `sensors_suite`) compilam isoladamente para ensaios de bancada e queda.
  5. **`testAirDensityAndRollVaneDrag`** — Valida fisicamente a escala de impulsão por densidade do ar ($\rho/\rho_0$) e a perda de impulsão induzida pelas aletas de *roll* ($1 - k_{D0} - k_{D2}\sin^2\delta_r$).

### Execução
```matlab
results = runtests("test_andorinha.m");
```
