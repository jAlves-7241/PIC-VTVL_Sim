# Modelos Simulink Modulares (`gnc_sim/models/`)

O simulador está dividido em modelos `.slx` referenciados independentes, ligados por contratos congelados `Simulink.Bus` (`data/andorinha_dict.sldd`), permitindo trabalho paralelo sem conflitos de Git em ficheiros `.slx`:

- `andorinha_sim_top.slx` — *Harness* principal em malha fechada (integrador `ode4` a 2000 Hz, atraso explícito de 1 ciclo MCU e subsistema desacoplado `Viz_and_Logging` com animação 3D).
- `plant/env_and_plant.slx` — Vento, atuadores não-lineares de 2.ª ordem com atrasos, forças/momentos TVC e *roll*, arrasto com momento de CP, efeito giroscópico escalado, contacto das 3 pernas e dinâmica 6-DoF em quaterniões.
- `sensors/sensors_suite.slx` — Sensores multi-taxa (IMU 400 Hz, LiDAR e *Optical Flow* MTF-01P 100 Hz, Barómetro 50 Hz, telemetria ESC 100 Hz).
- `fsw/` — Fronteira 100% discreta do Software de Bordo:
  - `fsw_gnc.slx` — Contentor que liga Navegação $\to$ Guiamento $\to$ Controlo $\to$ *Mixer*.
  - `navigation.slx` — *Variant Subsystem*: `Ideal_GroundTruth` | `PreFilter_Mahony_LinearKF`.
  - `guidance.slx` — *Variant Subsystem*: `External_Ref` | `Stateflow_FSM_Flare`.
  - `control.slx` — *Variant Subsystem*: `Cascaded_PID_Vel` | `LQI_Multivariable`.
  - `mixer_tvc_roll.slx` — Espelho 1-para-1 do *mixer* ArduPilot `FRAME_CLASS = 15`.
