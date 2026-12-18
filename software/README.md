# Andorinha VTVL — Arquitetura de Software e GNC

> **Autoridade deste Documento:** Este ficheiro é a **especificação técnica de referência** para o software, simulador 6-DoF e arquitetura de Guiamento, Navegação e Controlo (*GNC*) do projeto Andorinha VTVL a partir da branch `revamp`.
>
> **Organização da Documentação no Repositório:**
> - Raiz [`docs/`](../docs/) — Bibliografia formal externa (FROG, CALLISTO, ME_S2024, manual de estabilidade) e resumos oficiais da equipa.
> - **`software/README.md` (este documento)** — Arquitetura alvo de Software & GNC, convenções de referenciais, contratos congelados de *Bus*, especificações físicas/algorítmicas de cada subsistema, fronteira com o ArduPilot HAL e estado do plano de refatoração.
> - [`software/docs/working_specs/`](./docs/working_specs/) — Contratos técnicos vivos ([ICD](./docs/working_specs/icd_gnc_cad_hw.md) e [Roadmap](./docs/working_specs/roadmap_andorinha_vtvl.txt)) atualizados à medida que o CAD, os ensaios em bancada e o GNC evoluem.
> - [`software/docs/preliminary_drafts/`](./docs/preliminary_drafts/) — Rascunhos **não vinculativos** (estimativas pessoais iniciais, descrições conceptuais, folha preliminar de hardware e notas anteriores), mantidos apenas para contexto histórico.

---

## 1. Ferramentas, Versão Padrão e Fluxo de Trabalho

### 1.1 Versões Padronizadas
- **Versão Padrão MATLAB / Simulink:** **MATLAB R2026b** (`26.2.0`, instalado em `C:\Program Files\MATLAB\R2026b`). Todos os modelos `.slx`, o *Data Dictionary* `.sldd` e o *MATLAB Project* nesta branch seguem **R2026b** para garantir compatibilidade total entre todos os elementos da equipa.
- **Toolboxes Utilizadas (verificadas em R2026b):**
  - MATLAB & Simulink (R2026b)
  - Aerospace Blockset (`EOM6DOFBodyQuat`, `6DoF Animation`, transformações de coordenadas)
  - Aerospace Toolbox
  - Control System Toolbox (linearização em *hover*, síntese `lqi`, análise de margens)
  - Stateflow (Fase 3: máquina de estados autónoma de missão VTVL e *failsafes*)
- **Camada de Execução a Bordo (Alvo HAL):** **ArduPilot** na controladora **Matek H743-SLIM V3** (STM32H743), utilizando **`FRAME_CLASS = 15`** (*Scripted Matrix* em Lua ou módulo C++) para o *mixer*/controlo dedicado do gimbal TVC de 2 eixos + 2 aletas internas diferenciais de *roll*.

### 1.2 Regras de Git e Colaboração em Ficheiros `.slx`
- **Nunca trabalhar diretamente na `main`.** Toda a reestruturação arquitetural decorre na branch `revamp` (e eventuais sub-branches criadas a partir da `revamp` por sub-equipa).
- **Uma sub-equipa por ficheiro `.slx`:** Como os ficheiros `.slx` são arquivos binários que o Git não consegue fundir automaticamente, o simulador monolítico anterior foi dividido em **modelos referenciados (*Model References*) independentes**, ligados por contratos congelados de `Simulink.Bus`.
- **Papel dos Testes durante a Refatoração:** A validação nesta fase assenta no rigor físico, na integridade das interfaces (0 linhas/portas desligadas) e nos cenários de voo 6-DoF. A nova suíte de testes automatizados será construída em `gnc_sim/tests/` assim que as fases seguintes consolidem.

---

## 2. Visão Geral da Arquitetura Alvo (Porquê Refatorar Agora)

### 2.1 Limitações da Versão Inicial (Fase 1 Monolítica)
O protótipo inicial (o antigo `andorinha_6dof.slx`) provou o voo 6-DoF em malha fechada, mas concentrava toda a simulação num único ficheiro, criando bloqueios estruturais antes das Fases 2–5:
1. **Ficheiro `.slx` monolítico** impedia o trabalho paralelo das 4 frentes de GNC (Planta/SysID, Sensores/Estimação, Controlo, Guiamento/ArduPilot).
2. **Sem fronteira explícita entre o Mundo Físico e o Software de Voo (*FSW*)**, dificultando a execução multi-taxa, a portabilidade para o ArduPilot e o *replay* de *logs* reais.
3. **Mais de 30 sinais soltos `Goto`/`From`** em vez de *Buses* tipados, enquanto estados essenciais (`Ve`, `q`, `Vb`, `DCM` e a força específica `Ab_spec` da IMU) eram terminados ou inexistentes.
4. **Referências externas em malha aberta** não suportam *Guidance* VTVL em malha fechada (transições Stateflow por altitude/toque/abortagem, perfil de *flare* $v_z(h)$ ou guiamento analítico ZEM/ZEV).
5. **Taxa única de 400 Hz** acoplada entre física e controlo, e simplificações físicas (contacto de 1 ponto sem momento de tombamento, momento giroscópico constante mesmo com motor desligado, arrasto no CG sem momento aerodinâmico de CP, derivada direta de erro de posição em vez de cascata de velocidade).

### 2.2 Princípios Arquiteturais Fundamentais
1. **Separação Estrita Mundo Físico vs. Software de Bordo (`FSW`):** Tudo o que corre no microcontrolador vive dentro de uma fronteira 100% discreta (`fsw_gnc.slx`). Tudo o que simula a realidade física (vento, atuadores, dinâmica 6-DoF, contacto das 3 pernas, sensores multi-taxa e visualização 3D) fica estritamente fora do `fsw_gnc.slx`.
2. **Modelos Referenciados Modulares + *Buses* Congelados:** A comunicação entre subsistemas ocorre exclusivamente através de **12 contratos `Simulink.Bus`** gerados por script (`define_buses.m`) e guardados num único *Data Dictionary* (`andorinha_dict.sldd`).
3. ***Variant Subsystems* para Comparação de Algoritmos:** Alternar entre *Ground Truth* vs. Estimadores, PID em Cascata vs. LQI, ou Referência Externa vs. *Flare* vs. ZEM/ZEV exige apenas mudar uma variável de configuração (`NAV_MODE`, `GUID_MODE`, `CTRL_MODE`) sem mexer nas ligações do diagrama.
4. **Execução Multi-Taxa Desacoplada:** O integrador físico contínuo (`ode4` a **2000 Hz**, `Ts_sim = 0.0005 s`) corre desacoplado das tarefas discretas da controladora (**400 Hz / 100 Hz / 50 Hz** — múltiplos inteiros exatos $5\times, 20\times, 40\times$), com atrasos de computação e atuação modelados explicitamente.
5. **Blocos Nativos e Código Simples/Legível:** Privilegiar blocos nativos do Simulink / Aerospace Blockset e código MATLAB direto e fácil de ler para todos os elementos da equipa.

---

## 3. Convenção de Referenciais, Sinais e Cinemática

Esta secção define a **convenção matemática oficial** entre o simulador GNC e a equipa de Hardware/CAD.

### 3.1 Referenciais
- **Referencial Inercial $\mathcal{F}_n$ (*NED — North-East-Down*):**
  - A origem $O_n$ está **no plano físico do solo** ($z_n = 0$ é o chão da rampa/plataforma de aterragem).
  - $+X_n$: Norte | $+Y_n$: Este | $+Z_n$: Para baixo.
  - **Altitude do CG acima do solo:** $h_{\text{CG}} = -z_n$.
  - **Altura dos pés acima do solo (*AGL*):** Em repouso na vertical sobre o solo plano, o CG encontra-se em $z_{n,0} = -y_{\text{CG}} \approx -0{,}431\text{ m}$, pelo que $h_{\text{AGL}} = -z_n - y_{\text{CG}} = 0\text{ m}$.
- **Referencial do Corpo $\mathcal{F}_b$ (origem no CG real):**
  - $+Z_b$: Ao longo do eixo longitudinal do foguete, **apontando para baixo (para o bocal)** em voo vertical.
  - $+X_b$: Eixo transversal 1 (alinhado com $+X_n$ quando vertical com $\psi = 0$).
  - $+Y_b$: Eixo transversal 2 pela regra da mão direita ($\hat{\mathbf{x}}_b \times \hat{\mathbf{y}}_b = \hat{\mathbf{z}}_b$).
- **Representação de Atitude:**
  - Quaternião unitário $\mathbf{q}_{nb} = [q_0, q_1, q_2, q_3]^T$ (rotação de $\mathcal{F}_n \to \mathcal{F}_b$, compatível com `EOM6DOFBodyQuat`) e matriz de cossenos diretores $\mathbf{R}_{bn}$ ($\mathbf{v}_b = \mathbf{R}_{bn}\mathbf{v}_n$).
  - Ângulos de Euler ZYX $(\psi, \theta, \phi)$ para telemetria e análise de pequenas inclinações:
    - $\phi$ (em torno de $X_b$, taxa $p$): Inclinação transversal X (*Tilt X*).
    - $\theta$ (em torno de $Y_b$, taxa $q$): Inclinação transversal Y (*Tilt Y*).
    - $\psi$ (em torno de $Z_b$, taxa $r$): **Roll Axial** do foguete.

> **Nota Crítica para ArduPilot / Hardware:** Como o ArduPilot usa convenção multicóptero NED/Body Z-down, o **Roll Axial ($\psi$, em torno de $Z_b$)** do foguete corresponde ao eixo **Yaw** do ArduPilot, enquanto os dois eixos transversais do TVC $(\phi, \theta)$ correspondem ao **Roll** e **Pitch** do ArduPilot.

### 3.2 Cinemática do TVC e das Aletas de *Roll* (Convenção Oficial de Sinais)
Sejam $\delta_x$ (Servo 1, eixo $X_b$) e $\delta_y$ (Servo 2, eixo $Y_b$) as deflexões ortogonais da gimbal, e $\delta_r$ a deflexão diferencial das duas aletas internas de *roll* no jato da EDF.

- **Vetor unitário da força de impulsão em $\mathcal{F}_b$** (força de reação exercida *pelo jato sobre o foguete*):
  $$\mathbf{u}_{\text{TVC}}(\delta_x, \delta_y) = \begin{bmatrix} \sin\delta_y \cos\delta_x \\ -\sin\delta_x \\ -\cos\delta_y \cos\delta_x \end{bmatrix}, \qquad \mathbf{F}_{\text{TVC}} = T\,\mathbf{u}_{\text{TVC}}$$
- **Braço de momento do CG até ao pivô do gimbal em $\mathcal{F}_b$:**
  $$\mathbf{r}_{\text{TVC}} = \begin{bmatrix} -x_{\text{CG,off}} \\ -y_{\text{CG,off}} \\ +L_{\text{TVC}} \end{bmatrix}, \qquad L_{\text{TVC}} = y_{\text{CG}} - y_{\text{TVC}} > 0$$
- **Momentos de controlo em $\mathcal{F}_b$:**
  $$\mathbf{M}_{\text{TVC}} = \mathbf{r}_{\text{TVC}} \times \mathbf{F}_{\text{TVC}} + \begin{bmatrix} 0 \\ 0 \\ M_{z,\text{roll}} \end{bmatrix}$$
  Para CG centrado ($x_{\text{CG,off}} = y_{\text{CG,off}} = 0$):
  $$M_x = +T L_{\text{TVC}} \sin\delta_x, \qquad M_y = +T L_{\text{TVC}} \sin\delta_y \cos\delta_x$$
  $$M_{z,\text{roll}} = T\,(k_{\text{vane}}\,\delta_r - k_Q) - s_{\text{spin}}\,I_{\text{rotor}}\,\dot{\omega}_{\text{rotor}}$$

#### ⚠️ Esclarecimento Importante de Sinais (Sentido do Bocal vs. Força de Reação)
Para evitar ligações invertidas dos servos na bancada:

| Eixo do Corpo | Ângulo / Taxa | Atuador | Física da Deflexão Positiva | Movimento Resultante |
| :--- | :--- | :--- | :--- | :--- |
| **$X_b$** | $\phi,\; p$ | Gimbal Servo 1 ($\delta_x > 0$) | **Bocal aponta para $+Y_b$** (jato sai para $+Y_b$) $\implies$ força de reação $F_y = -T\sin\delta_x < 0$ empurra a cauda para $-Y_b$ | Gera **$M_x > 0$** $\implies$ inclina o nariz para $+Y_b$ ($\phi > 0$) $\implies$ acelera para **$+Y_n$ (Este)** |
| **$Y_b$** | $\theta,\; q$ | Gimbal Servo 2 ($\delta_y > 0$) | **Bocal aponta para $-X_b$** (jato sai para $-X_b$) $\implies$ força de reação $F_x = +T\sin\delta_y > 0$ empurra a cauda para $+X_b$ | Gera **$M_y > 0$** $\implies$ inclina o nariz para $-X_b$ ($\theta > 0$) $\implies$ acelera para **$-X_n$ (Sul)** |
| **$Z_b$** | $\psi,\; r$ | Aletas Internas ($\delta_r > 0$) | Deflexão diferencial das aletas no escoamento de saída | Gera **$M_z > 0$** (contraria o contra-torque residual $-k_Q T$ da EDF) |

---

## 4. Arquitetura Global do Sistema

### 4.1 Diagrama de Topo (`andorinha_sim_top.slx`)

```text
====================================================================================================
                      andorinha_sim_top.slx  (Harness de Simulação 2000 Hz)
====================================================================================================

  +---------------------------+                                   +-----------------------------+
  |  Entrada de Missão / GCS  | MissionCmdBus                     |      Viz_and_Logging        |
  | (Ref Externa / Comandos)  |------------------+                | (Animação 3D 6DoF, Scopes,  |
  +---------------------------+                  |                |  Registo de Buses Outport)  |
                                                 v                +-----------------------------+
  =======================================================================        ^
  |               fsw_gnc.slx  (SOFTWARE DE BORDO - FSW)                |        |
  |        100% Discreto | Multi-Taxa (400 / 100 / 50 Hz)               |        |
  |   Fronteira Limpa para SIL, Replay de Logs e Portabilidade Lua/C++  |        |
  |                                                                     |        |
  |  +-------------------+   GuidanceCmdBus   +----------------------+  |        |
  |  |   guidance.slx    |------------------->|     control.slx      |  |        |
  |  |  [Variant:]       | (mode, armed,      |  [Variant:]          |  |        |
  |  |  - External_Ref   |  reset_int,        |  - Cascaded_PID_Vel  |  |        |
  |  |  - FSM_Flare      |  pos/vel/acc_ref,  |  - LQI_Multivariable |  |        |
  |  |  - FSM_ZEM_ZEV    |  psi_ref)          |  - MPC_SimOnly       |  |        |
  |  +---------+---------+                    +----------+-----------+  |        |
  |            ^                                         | WrenchCmdBus |        |
  |            | NavStateBus                             | (T,Mx,My,Mz) |        |
  |            | (pos,vel,q,eul,w_filt,healthy)          v              |        |
  |  +---------+---------+                    +----------------------+  |        |
  |  |  navigation.slx   |                    |  mixer_tvc_roll.slx  |  |        |
  |  |  [Variant:]       |                    | (Espelho 1-para-1 do |  |        |
  |  |  - GroundTruth    |                    |  ArduPilot FRAME=15) |  |        |
  |  |  - PreFilt_Mahony |                    +----------+-----------+  |        |
  |  |    _LinearKF      |                               |              |        |
  |  +---------+---------+                               |              |        |
  =============^=========================================|===============        |
               | SensorBus                               v                       |
               | (IMU 400Hz, LiDAR/OF 100Hz,    [ FSW_Loop_Delay ]               |
               |  Baro 50Hz, eRPM/Vbat 100Hz)    (1 ciclo = 2.5 ms)              |
               |                                         | ActuatorCmdBus        |
  +------------+------------+                            v                       |
  |   sensors_suite.slx     |<--PlantStateBus---+-------------------------+      |
  | (ZOH multi-taxa, slant  |                   |   vehicle_plant.slx     |------+
  |  range MTF-01P, optflow |                   | - actuators_propulsion  | PlantStateBus
  |  e ruído/vibração EDF)  |                   | - aerodynamics (+gyro)  | (Xe,Ve,Vb,Ab_spec,
  +-------------------------+                   | - landing_gear (3 legs) |  q,eul,DCM,omega,
                                                | - rigid_body_6dof       |  T,deltas,w_rotor,
                             +---------------+  |  [plant_components_lib] |  leg_forces,wind)
                             |environment.slx|->+-------------------------+
                             | (Vento + rho) |  EnvBus
                             +---------------+
```

### 4.2 Arquitetura Multi-Taxa e Tempos de Amostragem
| Domínio de Execução | Passo | Frequência | Tarefas / Blocos |
| :--- | :--- | :--- | :--- |
| **Integrador Físico (`ode4`)** | `Ts_sim = 0.0005 s` | **2000 Hz** | `environment.slx` e `vehicle_plant.slx` (EOM 6-DoF, contacto rígido das 3 pernas, atuadores contínuos, vento; divisor inteiro exato de 400 / 100 / 50 Hz) |
| **Malha Rápida FSW** | `Ts_fast = 0.0025 s` | **400 Hz** | Amostragem IMU, pré-filtros Biquad/Notch, Mahony, predição KF, controlo Atitude/Taxas, *Mixer* TVC/Roll |
| **Malha Média FSW** | `Ts_med = 0.0100 s` | **100 Hz** | Amostragem LiDAR & Optical Flow MTF-01P, telemetria ESC eRPM/$V_{\text{bat}}$, atualização KF, controlo Posição/Velocidade |
| **Malha Lenta FSW** | `Ts_slow = 0.0200 s` | **50 Hz** | Barómetro DPS310, Máquina de Estados Stateflow (*Guidance*), *Flare*/ZEM-ZEV, monitorização *failsafe* |
| **Atraso Explícito** | `2.5 ms` + `5 ms` | ~7,5–12,5 ms | `FSW_Loop_Delay` (1 ciclo MCU no topo) + atraso de transporte ESC/Servos em `Atuadores` |

### 4.3 Divisão por Sub-Equipas (Zero Conflitos de Merge em `.slx`)
| Frente GNC | Ficheiros sob Responsabilidade | Contrato de Interface |
| :--- | :--- | :--- |
| **Frente 1 — Planta & SysID** | `models/env/environment.slx`, `models/plant/*`, `data/params_vehicle.m` | Recebe `ActuatorCmdBus` + `EnvBus` $\to$ produz `PlantStateBus` |
| **Frente 2 — Sensores & Navegação** | `models/sensors/*` (`sensors_suite`, `sensor_imu`, `sensor_mtf01p`, `sensor_baro`, `sensor_esc_telemetry`), `models/fsw/navigation.slx`, `data/params_sensors.m` | Recebe `PlantStateBus` $\to$ `SensorBus` $\to$ `NavStateBus` |
| **Frente 3 — Controlo & Robustez** | `models/fsw/control.slx`, `models/fsw/mixer_tvc_roll.slx`, `tools/linearize_hover.m`, `scenarios/run_montecarlo.m` | Recebe `NavStateBus` + `GuidanceCmdBus` $\to$ `ActuatorCmdBus` |
| **Frente 4 — Guidance & ArduPilot HAL** | `models/fsw/guidance.slx`, `flight_software/ardupilot/*`, `gcs/*` | Recebe `NavStateBus` + `MissionCmdBus` $\to$ `GuidanceCmdBus` |

---

## 5. Contratos Congelados de *Bus* (`andorinha_dict.sldd`)

Todos os 12 *Buses* são gerados por [`gnc_sim/data/define_buses.m`](./gnc_sim/data/define_buses.m) e guardados em `gnc_sim/data/andorinha_dict.sldd`:

### 5.1 `PlantStateBus` (Saída de `vehicle_plant.slx`)
| Campo | Dim | Tipo | Unidades / Ref. | Descrição |
| :--- | :--- | :--- | :--- | :--- |
| `Xe` | `3x1` | `double` | m, NED | Posição real do CG ($z_n = 0$ no solo, CG em repouso a $-y_{\text{CG}}$) |
| `Ve` | `3x1` | `double` | m/s, NED | Velocidade real do CG em NED |
| `Vb` | `3x1` | `double` | m/s, Body | Velocidade real do CG no referencial do corpo |
| `Ab_spec` | `3x1` | `double` | m/s², Body | Força específica $(\mathbf{F}_{\text{TVC}} + \mathbf{F}_{\text{aero}} + \mathbf{F}_{\text{ground}})/m$ (verdade física da IMU) |
| `q` | `4x1` | `double` | —, NED$\to$Body | Quaternião unitário real $[q_0, q_1, q_2, q_3]^T$ |
| `euler` | `3x1` | `double` | rad | Ângulos de Euler ZYX $[\phi; \theta; \psi]$ |
| `DCM` | `3x3` | `double` | —, NED$\to$Body | Matriz de rotação $\mathbf{R}_{bn}$ |
| `omega` | `3x1` | `double` | rad/s, Body | Taxas angulares reais $[p; q; r]$ |
| `omega_dot` | `3x1` | `double` | rad/s², Body | Aceleração angular real do corpo |
| `T_real` | `1x1` | `double` | N | Impulsão real da EDF |
| `deltas_real` | `3x1` | `double` | rad | Posição real dos atuadores $[\delta_x; \delta_y; \delta_r]$ |
| `rotor_omega` | `1x1` | `double` | rad/s | Velocidade angular instantânea do rotor da EDF |
| `vbat_real` | `1x1` | `double` | V | Tensão instantânea da bateria |
| `leg_forces_z` | `3x1` | `double` | N | Força normal de contacto em cada uma das 3 pernas ($\ge 0$) |
| `wind_ned` | `3x1` | `double` | m/s, NED | Vetor de vento ambiente real |

### 5.2 `SensorBus` (Saída de `sensors_suite.slx`, transportado a 400 Hz com ZOH reais)
| Campo | Dim | Tipo | Taxa Real | Unidades | Descrição |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `imu_accel` | `3x1` | `double` | 400 Hz | m/s² | Acelerómetro (força específica + ruído/bias/vibração EDF) |
| `imu_gyro` | `3x1` | `double` | 400 Hz | rad/s | Giroscópio (taxas + ruído/bias/vibração EDF) |
| `lidar_range` | `1x1` | `double` | 100 Hz | m | Distância inclinada (*slant range*) do MTF-01P ao longo de $+Z_b$ |
| `lidar_valid` | `1x1` | `boolean` | 100 Hz | — | Flag de validade (alcance e cone de inclinação) |
| `optflow_rate` | `2x1` | `double` | 100 Hz | rad/s | Taxas angulares de *Optical Flow* do MTF-01P |
| `optflow_qual` | `1x1` | `uint8` | 100 Hz | 0–255 | Qualidade do sinal de *Optical Flow* |
| `baro_alt` | `1x1` | `double` | 50 Hz | m | Altitude barométrica (DPS310) |
| `esc_erpm` | `1x1` | `double` | 100 Hz | rad/s | Telemetria de rotação DShot600/AM32 |
| `vbat_meas` | `1x1` | `double` | 100 Hz | V | Leitura de tensão da bateria |

### 5.3 `NavStateBus`, `MissionCmdBus`, `GuidanceCmdBus`, `WrenchCmdBus` e `ActuatorCmdBus`
- **`NavStateBus` (`navigation.slx` $\to$ `guidance.slx` & `control.slx`):** `pos_ned (3x1)`, `vel_ned (3x1)`, `alt_agl (1x1)`, `q (4x1)`, `euler (3x1)`, `omega_filt (3x1)`, `gyro_bias (3x1)`, `nav_healthy (boolean)`.
- **`MissionCmdBus` (Cenário/GCS $\to$ `guidance.slx`):** `arm_cmd`, `launch_cmd`, `abort_cmd`, `gcs_link_ok`, `ext_pos_ref (3x1)`, `ext_vel_ref (3x1)`, `ext_acc_ref (3x1)`, `ext_psi_ref (1x1)`.
- **`GuidanceCmdBus` (`guidance.slx` $\to$ `control.slx`):** `flight_mode (Enum: FlightMode)`, `armed (boolean)`, `reset_integrators (boolean)`, `ctrl_mode (uint8: 0=PosVel, 1=Vel, 2=Accel, 3=Att)`, `pos_ref_ned (3x1)`, `vel_ref_ned (3x1)`, `accel_ff_ned (3x1)`, `psi_ref (1x1)`.
- **`WrenchCmdBus` (`control.slx` $\to$ `mixer_tvc_roll.slx`):** `T_cmd (1x1)`, `M_cmd (3x1)`, `armed (boolean)`.
- **`ActuatorCmdBus` (`mixer_tvc_roll.slx` $\to$ `vehicle_plant.slx`):** `T_cmd (1x1)`, `dx_cmd (1x1)`, `dy_cmd (1x1)`, `dr_cmd (1x1)`, `armed (boolean)`.
- **`EnvBus` (`environment.slx` $\to$ `vehicle_plant.slx`):** `wind_ned (3x1)`, `air_density (1x1)`.
- **`PropulsionBus` (`actuators_propulsion.slx` $\to$ `aerodynamics.slx` & `rigid_body_6dof.slx`):** `F_TVC (3x1)`, `M_TVC (3x1)`, `T_real (1x1)`, `deltas_real (3x1)`, `rotor_omega (1x1)`, `vbat_real (1x1)`.
- **`AeroLoadsBus` (`aerodynamics.slx` $\to$ `rigid_body_6dof.slx`):** `F_aero (3x1)`, `M_aero (3x1)`, `M_gyro (3x1)`.
- **`GroundLoadsBus` (`landing_gear.slx` $\to$ `rigid_body_6dof.slx`):** `F_ground (3x1)`, `M_ground (3x1)`, `leg_forces_z (3x1)`.
- **`RigidBodyStateBus` (`rigid_body_6dof.slx` $\to$ realimentação sem *loop* algébrico para `aerodynamics.slx` e `landing_gear.slx`):** `Xe (3x1)`, `Ve (3x1)`, `Vb (3x1)`, `q (4x1)`, `euler (3x1)`, `DCM (3x3)`, `omega (3x1)`.

---

## 6. Especificação Detalhada de Cada Subsistema

### Subsistema A — Ambiente (`models/env/environment.slx`) e Planta Modular (`models/plant/vehicle_plant.slx`) — **[Implementado]**
- **`environment.slx` (`EnvBus`):** Vento médio constante + rajada oblíqua suavizada (1.ª ordem) + turbulência estocástica temporizada (*Band-Limited White Noise*) + massa volúmica do ar $\rho$ (`E.airDensity`).
- **`plant_components_lib.slx` (Biblioteca Reutilizável):** Blocos mascarados `Servo_2ndOrder` (instanciado $3\times$) e `Landing_Leg_Contact` (instanciado $3\times$), eliminando duplicação de física.
- **`actuators_propulsion.slx` (`PropulsionBus`):** Bloqueio de segurança por `armed`, dinâmica EDF ($\tau = 0{,}10\text{ s}$, atraso ESC `5 ms`, escala por densidade do ar $\rho/\rho_0$, $\omega_{\text{rotor}}(T_{\text{ISA}})$, $\dot{\omega}_{\text{rotor}}$), 3 servos de 2.ª ordem (`Servo_2ndOrder`) com atraso `5 ms` e saturação interna de velocidade, e cinemática `TVC_e_Roll` (perda de impulsão das aletas de *roll* $T_{\text{net}} = T_{\text{gross}}(1 - k_{D0} - k_{D2}\sin^2\delta_r)$, força 3D, $\mathbf{r}_{\text{TVC}}\times\mathbf{F}_{\text{TVC}}$, binário das aletas, contra-torque $k_Q T_{\text{gross}}$ e reação inercial do rotor). Testável isoladamente contra a **Bancada 1/2**. *(Modelo dinâmico de bateria 6S LiPo com SoC e queda de tensão $V_{\text{bat}}$ documentado em [`models/plant/README.md`](./gnc_sim/models/plant/README.md) para implementação futura.)*
- **`aerodynamics.slx` (`AeroLoadsBus`):** Arrasto linear + quadrático com $\rho$ dinâmico (`EnvBus.air_density`) + **momento aerodinâmico de tombamento por desvio do CP** (`P.cpOffsetZ = -0.05 m`) + amortecimento rotacional + momento giroscópico escalado por $\omega_{\text{rotor}}(T)$.
- **`landing_gear.slx` (`GroundLoadsBus`):** Contacto independente das **3 pernas** (`P.footRadius = 0.235 m`, `P.legAnglesDeg = [30, 150, 270]°`) via 3 instâncias de `Landing_Leg_Contact`, somando $\mathbf{F}_{\text{ground}}$ e **momento restaurador/tombamento $\mathbf{M}_{\text{ground}}$**. Testável isoladamente em ensaios de queda.
- **`rigid_body_6dof.slx` (`RigidBodyStateBus`) + `Plant_State_Packer` (`PlantStateBus`):** `rigid_body_6dof.slx` é **estritamente próprio** (integra `EOM6DOFBodyQuat` + gravidade com 0 *feedthrough* direto $\implies$ 0 *loops* algébricos), enquanto `Plant_State_Packer` em `vehicle_plant.slx` calcula `Ab_spec` e `omega_dot` no ramo direto e monta `PlantStateBus`.

### Subsistema B — Conjunto Modular de Sensores Multi-Taxa (`models/sensors/`) — **[Modularizado em 4 Modelos + Geometria/Multi-Taxa Implementadas; Ruído/Bias/Scale Factor/Vibração na Fase C]**
- **`sensors_suite.slx` (Contentor):** Espelha `vehicle_plant.slx` e `fsw_gnc.slx`, ligando `PlantStateBus` aos 4 modelos independentes abaixo e aplicando `Rate Transition` para 400 Hz no `SensorBus`.
- **`sensor_imu.slx` (400 Hz):** Amostra `Ab_spec` (já com braço de posição `P.imuLeverArmBody`: $\dot{\boldsymbol{\omega}}\times\mathbf{r}_{\text{IMU}} + \boldsymbol{\omega}\times(\boldsymbol{\omega}\times\mathbf{r}_{\text{IMU}})$) e `omega`; recebe `rotor_omega` pronto para vibração harmónica da EDF na Fase C.
- **`sensor_mtf01p.slx` (100 Hz):** Agrupa fisicamente o módulo MTF-01P com **2 subsistemas internos totalmente independentes** (`LiDAR_MTF01P` com parâmetros `S.lidar*` e `OptFlow_MTF01P` com parâmetros `S.optflow*`, *lever arm* de velocidade $\mathbf{v}_b + \boldsymbol{\omega}\times\mathbf{r}_{\text{mtf}}$ e qualidade dinâmica `uint8`).
- **`sensor_baro.slx` (50 Hz):** Altitude relativa ao solo do DPS310 com suporte ao termo opcional de efeito de solo (`S.baroGroundEffect`).
- **`sensor_esc_telemetry.slx` (100 Hz):** Telemetria DShot600/AM32 (`esc_erpm` e `vbat_meas`).

### Subsistema C — Navegação e Estimação (`models/fsw/navigation.slx`) — **[Variant Shell + Ground Truth Implementados; Estimadores na Fase C]**
- **Variante 0 (`NAV_MODE == 0`, `Ideal_GroundTruth`) [Implementado]:** Passa o estado verdadeiro amostrado para `NavStateBus`.
- **Variante 1 (`NAV_MODE == 1`, `PreFilter_Mahony_LinearKF`) [Fase C]:** Pré-filtros Biquad LPF + Notch (vibração EDF) + Filtro de Mahony em quaternião (atitude + *bias* do giroscópio) + KF Linear vertical de 3 estados ($[h, v_z, b_{az}]^T$, fundindo IMU + LiDAR compensado + Baro) + KF Linear horizontal de 4 estados ($[x, y, v_x, v_y]^T$, fundindo IMU + *Optical Flow* compensado).
- **Suporte a Replay de Logs Reais (Fase E):** Como recebe apenas `SensorBus`, permitirá injetar *logs* reais `.bin` do cartão microSD da Matek H743 para validar os filtros contra o EKF3 do ArduPilot.

### Subsistema D — Guiamento e *Failsafes* (`models/fsw/guidance.slx`) — **[Variant Shell + External_Ref Implementados; Stateflow FSM/ZEM-ZEV na Fase D]**
- **Variante 0 (`GUID_MODE == 0`, `External_Ref`) [Implementado]:** Encaminha referências externas (`pos_ref`, `vel_ref`, `acc_ff`, `psi_ref`) e gera `armed` e `reset_integrators`.
- **Variante 1 (`GUID_MODE == 1`, `Stateflow_FSM_Flare`) [Fase D]:** Máquina de estados Stateflow (`IDLE → PREFLIGHT → ARMED → TAKEOFF → HOVER → DESCENT → FLARE → TOUCHDOWN` + `ABORT` para inclinação $> 35^\circ$ / perda de bateria / abortagem GCS + `GCS_FAILSAFE`), incluindo rotação de *idle* em `ARMED` (para suavizar o golpe de reação do rotor na descolagem) e perfil suave de *flare* $v_z(h)$.
- **Variante 2 (`GUID_MODE == 2`, `Stateflow_FSM_ZEM_ZEV`) [Fase D]:** Lei analítica ZEM/ZEV de aterragem propulsiva enviando aceleração ótima diretamente em `accel_ff_ned`.

### Subsistema E — Controlo de Voo (`models/fsw/control.slx`) — **[Cascaded_PID_Vel Implementado; LQI na Fase D]**
- **Variante 0 (`CTRL_MODE == 0`, `Cascaded_PID_Vel`) [Implementado]:**
  - **Vertical (100 Hz):** `Posição P → Velocidade PID + accel_ff → Compensação de inclinação 1/(cos φ cos θ) → T_cmd` (evita derivar altitude ruidosa de LiDAR/Baro).
  - **Horizontal (100 Hz):** `Posição P → Velocidade PI + accel_ff → Rot_Psi (NED→Corpo) → Conversão de inclinação escalada por m/T_cmd (atan2) → (φ_ref, θ_ref)`.
  - **Atitude e Taxas (400 Hz):** Erro de $\psi$ normalizado para $[-\pi, \pi]$ (`atan2(sin, cos)`), malha externa P de atitude $\to$ saturação de taxas $\to$ malha interna PID discreta com *anti-windup* (`clamping`) e **reset externo de integradores (`reset_integrators`)** enquanto desarmado no solo.
- **Variante 1 (`CTRL_MODE == 1`, `LQI_Multivariable`) [Fase D]:** Linearização em *hover* (`tools/linearize_hover.m`) + ganho ótimo `lqi` cobrindo pêndulo invertido e acoplamento giroscópico.

### Subsistema F — Alocação / *Mixer* (`models/fsw/mixer_tvc_roll.slx`) — **[Implementado]**
- Inversão exata com `asin` normalizada por $T_{\text{eff}} = \max(T_{\text{cmd}}, 0{,}4\,mg)$, compensação *feedforward* de contra-torque $k_Q T_{\text{eff}}$ nas aletas de *roll*, saturações nominais ($\pm 5^\circ$ TVC, $\pm 20^\circ$ aletas) e corte rígido quando `armed == false`. Espelha linha-a-linha o futuro script Lua `FRAME_CLASS = 15` no ArduPilot.

### Subsistema G — Visualização e Telemetria (`Viz_and_Logging` em `andorinha_sim_top.slx`) — **[Implementado]**
- Totalmente desacoplado da física e do FSW: inclui `Orientacao_Vertical` $\to$ `Animacao_3D_6DoF` (ativável/desativável via `run_sim`) e *Scopes* de altitude, atitude, atuadores e impulsão.

---

## 7. Hardware a Bordo, ArduPilot HAL e Bancadas de Ensaio

Alguns documentos bibliográficos em [`docs/resumos/Resumo_semana_ate_2_10_2026.pdf`](../docs/resumos/Resumo_semana_ate_2_10_2026.pdf) (baseados em foguetões de propulsão sólida) desaconselham controladoras comerciais, LiDAR e gravação direta em microSD. Essas restrições aplicam-se a foguetões químicos balísticos de elevada aceleração e vibração extrema. No **Andorinha VTVL (EDF elétrica)**, a propulsão contínua com baixas cargas G ($\le 1{,}6\,g$) e inclinações reduzidas ($\le 12^\circ$) torna totalmente viável a arquitetura híbrida:
- **ArduPilot na Matek H743-SLIM V3** como camada de *drivers* e segurança (*HAL*: Dual IMU, DPS310, MTF-01P, DShot600/AM32 eRPM, SiK 433 / ELRS MAVLink, Blackbox microSD, *failsafes*).
- **Algoritmos GNC próprios** validados no simulador e portados via `FRAME_CLASS = 15` (Lua/C++), seguindo a progressão **Bancada 0 (Mesa)** $\to$ **Bancada 1 (Célula de Carga / SysID)** $\to$ **Bancada 2a (1-DoF Roll)** $\to$ **Bancada 2b (2-DoF TVC)** $\to$ **Bancada 3 (Tethered Hover)** $\to$ **Voo Livre VTVL**.

---

## 8. Estrutura Atual e Alvo de `software/`

```text
software/
├── README.md                         # ESTE FICHEIRO — Arquitetura oficial & estado da refatoração
├── .gitignore                        # Exclusões de cache MATLAB/Simulink e temporários
├── cad/                              # Visualizador conceptual 3D / elétrico em HTML (não vinculativo)
├── docs/
│   ├── README.md                     # Índice de autoridade da documentação
│   ├── working_specs/                # Contratos vivos: icd_gnc_cad_hw.md e roadmap_andorinha_vtvl.txt
│   └── preliminary_drafts/           # Rascunhos preliminares não vinculativos
├── gnc_sim/
│   ├── AndorinhaGNC.prj              # Projeto MATLAB R2026b (arranque automático com init_andorinha)
│   ├── data/
│   │   ├── andorinha_dict.sldd       # Data Dictionary (12 Buses, FlightMode e parâmetros)
│   │   ├── FlightMode.m              # Enumeração de modos de voo
│   │   ├── define_buses.m            # Gerador em código dos 12 Simulink.Bus
│   │   ├── params_vehicle.m          # Planta física real (P) com derivados automáticos
│   │   ├── params_sensors.m          # Parâmetros de sensores (S)
│   │   ├── params_fsw.m              # Parâmetros do software de bordo (FSW)
│   │   ├── params_env.m              # Ambiente base calmo (ISA + solo 3 pernas, E)
│   │   ├── params_sim.m              # Integrador, condições iniciais e variantes (SimCfg)
│   │   ├── load_defaults.m           # Carregador puro em memória (sem efeitos laterais)
│   │   └── init_andorinha.m          # Arranque do projeto e preparação p/ botão "Run"
│   ├── models/
│   │   ├── andorinha_sim_top.slx     # Harness principal (2000 Hz ode4 + Viz_and_Logging)
│   │   ├── env/
│   │   │   └── environment.slx       # Vento, rajadas, turbulência e densidade do ar (EnvBus)
│   │   ├── plant/
│   │   │   ├── vehicle_plant.slx     # Contentor da planta modular (espelha fsw_gnc.slx)
│   │   │   ├── actuators_propulsion.slx # EDF, 3 servos (via lib), TVC_e_Roll (PropulsionBus)
│   │   │   ├── aerodynamics.slx      # Arrasto CP + giroscópico (AeroLoadsBus)
│   │   │   ├── landing_gear.slx      # 3 pernas via lib (GroundLoadsBus)
│   │   │   ├── rigid_body_6dof.slx   # EOM 6-DoF estritamente próprio (RigidBodyStateBus)
│   │   │   └── plant_components_lib.slx # Biblioteca reutilizável (Servo_2ndOrder, Landing_Leg_Contact)
│   │   ├── sensors/                  # Sensores multi-taxa modulares
│   │   │   ├── sensors_suite.slx     # Contentor multi-taxa (PlantStateBus -> SensorBus)
│   │   │   ├── sensor_imu.slx        # IMU 400 Hz (lever arm + reserva vibração EDF)
│   │   │   ├── sensor_mtf01p.slx     # MTF-01P 100 Hz (LiDAR e Optical Flow independentes)
│   │   │   ├── sensor_baro.slx       # Barómetro DPS310 50 Hz (+ efeito de solo)
│   │   │   └── sensor_esc_telemetry.slx # Telemetria ESC eRPM/Vbat 100 Hz
│   │   └── fsw/                      # Fronteira discreta do Software de Bordo
│   │       ├── fsw_gnc.slx
│   │       ├── navigation.slx        # Variant: GroundTruth | Mahony+KF
│   │       ├── guidance.slx          # Variant: External_Ref | Stateflow_FSM_Flare
│   │       ├── control.slx           # Variant: Cascaded_PID_Vel | LQI
│   │       └── mixer_tvc_roll.slx    # Espelho 1-para-1 do ArduPilot FRAME_CLASS=15
│   ├── scenarios/
│   │   ├── scenario_flight_test.m    # Definição autocontida do ensaio de 4 fases (22.5 s)
│   │   ├── scenario_hover.m          # Definição autocontida de hover calmo (+ degrau opcional)
│   │   ├── run_scenario.m            # Executor unificado (simulação + KPIs + painel 2x2)
│   │   └── run_flight_test.m         # Atalho rápido retrocompatível para run_scenario
│   ├── tools/
│   │   ├── setup_paths.m             # Fonte única de paths e pasta work/
│   │   ├── run_sim.m                 # Executor modular via SimulationInput
│   │   ├── traj_smooth_step.m        # Primitiva de degrau suave (taxa + filtro 1.ª ordem)
│   │   ├── traj_waypoints_xy.m       # Primitiva de trajetória horizontal suave por waypoints
│   │   ├── make_mission_ref.m        # Construtor MissionCmdBus (AGL->NED, FF vel, arming)
│   │   ├── make_ref_input.m          # Empacotador Dataset MissionCmdBus
│   │   ├── compute_flight_kpis.m     # Cálculo e impressão unificada de KPIs
│   │   ├── plot_flight_dashboard.m   # Painel gráfico 2x2 genérico
│   │   └── style_dashboard.m         # Estilização Claro/Escuro dos gráficos
│   ├── tests/
│   │   └── test_andorinha.m          # Suíte automatizada (6 testes reutilizando cenários/KPIs)
│   └── work/                         # Cache/Codegen do Simulink (ignorado no Git)
└── flight_software/                  # Reservado para ArduPilot (.param, Lua) e bancadas (Fase E)
```

---

## 9. Plano de Execução e Progresso na Branch `revamp`

Legenda: `[x]` Concluído | `[~]` Em curso / Parcial | `[ ]` Por fazer

### Fase A — Fundação de Interfaces, Dicionário e Parâmetros (`data/`)
- [x] Padronizar ambiente em **MATLAB/Simulink R2026b** e criar branch `revamp`.
- [x] Separar documentação em `software/docs/working_specs/` vs. `software/docs/preliminary_drafts/` e centralizar arquitetura em `software/README.md`.
- [x] Corrigir convenção textual de sinais do bocal TVC no ICD ([`icd_gnc_cad_hw.md`](./docs/working_specs/icd_gnc_cad_hw.md)).
- [x] Implementar [`FlightMode.m`](./gnc_sim/data/FlightMode.m), [`define_buses.m`](./gnc_sim/data/define_buses.m) e [`andorinha_dict.sldd`](./gnc_sim/data/andorinha_dict.sldd) com os 7 contratos `Simulink.Bus`.
- [x] Dividir inicialização em [`params_vehicle.m`](./gnc_sim/data/params_vehicle.m) (com todos os parâmetros do ICD em falta), [`params_sensors.m`](./gnc_sim/data/params_sensors.m), [`params_fsw.m`](./gnc_sim/data/params_fsw.m), [`params_env.m`](./gnc_sim/data/params_env.m) e [`init_andorinha.m`](./gnc_sim/data/init_andorinha.m).

### Fase B — Modularização do Simulador e Melhoria Física (`models/`, `tools/`, `scenarios/`)
- [x] Dividir a planta física em `environment.slx` (`EnvBus`) + `vehicle_plant.slx` (`actuators_propulsion.slx`, `aerodynamics.slx`, `landing_gear.slx`, `rigid_body_6dof.slx` estritamente próprio sem *loops* algébricos) + biblioteca reutilizável `plant_components_lib.slx` (`Servo_2ndOrder`, `Landing_Leg_Contact`).
- [x] Construir `sensors_suite.slx` com estrutura multi-taxa ZOH (400 / 100 / 50 Hz) e geometria física real do LiDAR/Optical Flow MTF-01P.
- [x] Construir fronteira discreta `fsw_gnc.slx` com `navigation.slx` (*Variant* `Ideal_GroundTruth`), `guidance.slx` (*Variant* `External_Ref`), `control.slx` (*Variant* `Cascaded_PID_Vel` com cascata Pos$\to$Vel, compensação $1/(\cos\phi\cos\theta)$, escalamento $m/T$, normalização de $\psi$ e *reset* de integradores) e `mixer_tvc_roll.slx` (inversão exata `asin` $1/T$).
- [x] Montar `andorinha_sim_top.slx` com atraso explícito de 1 ciclo MCU (`FSW_Loop_Delay` = 2,5 ms) e `Viz_and_Logging` desacoplado.
- [x] Organizar a camada MATLAB em `data/` (defaults calmos + `params_sim.m` + `load_defaults.m`), `scenarios/` (cenários autocontidos `scenario_flight_test.m` / `scenario_hover.m` + `run_scenario.m`), `tools/` (primitivas puras + `setup_paths.m`, `compute_flight_kpis.m`, `plot_flight_dashboard.m`) e `tests/` (`test_andorinha.m` com 6 testes sem duplicação).
- [x] Modularizar `sensors_suite.slx` em 4 modelos independentes (`sensor_imu.slx`, `sensor_mtf01p.slx` com LiDAR/Optical Flow independentes, `sensor_baro.slx`, `sensor_esc_telemetry.slx`) e adicionar à planta a escala de densidade do ar ($\rho/\rho_0$) e a perda de impulsão nas aletas de *roll* ($1 - k_{D0} - k_{D2}\sin^2\delta_r$).
- [x] Verificar 0 linhas/portas desligadas em todos os 17 modelos `.slx`, compilação isolada da planta/sensores e equivalência/fidelidade física no ensaio completo de 4 fases 6-DoF.
- [x] Eliminar ficheiros legados obsoletos (`andorinha_6dof.slx`, `env_and_plant.slx`) após equivalência funcional confirmada.

### Fase C — Sensores Realistas e Estimadores de Estado (Fase 2 do Projeto)
- [ ] Injetar ruído branco, *bias*, *drift* barométrico e vibração harmónica da EDF (12 pás) em `sensors_suite.slx`.
- [ ] Implementar variante `PreFilter_Mahony_LinearKF` em `navigation.slx` (Biquad LPF + Notch + Mahony + KF Vertical 3-estados + KF Horizontal 4-estados).
- [ ] Validar degradação mínima de controlo com `NAV_MODE = 1` face ao `Ideal_GroundTruth` (`NAV_MODE = 0`).

### Fase D — Guiamento Autónomo VTVL, Controlo LQI e Robustez Monte Carlo (Fase 3 do Projeto)
- [ ] Implementar máquina de estados Stateflow (`Stateflow_FSM_Flare`) em `guidance.slx` (`IDLE → PREFLIGHT → ARMED (idle spin) → TAKEOFF → HOVER → DESCENT → FLARE → TOUCHDOWN + ABORT/FAILSAFE`).
- [ ] Implementar lei analítica **ZEM/ZEV** (`Stateflow_FSM_ZEM_ZEV`) em `guidance.slx`.
- [ ] Criar `tools/linearize_hover.m` e implementar a variante `LQI_Multivariable` em `control.slx`.
- [ ] Criar cenários `run_vtvl_mission.m`, `run_abort_scenarios.m` e `run_montecarlo.m` ($\ge 100$ corridas) + reconstruir suíte de testes automatizados em `gnc_sim/tests/`.

### Fase E — Integração em Hardware (ArduPilot HAL) e Validação em Bancada (Fases 4–5)
- [ ] Criar perfis `.param` da Matek H743-SLIM V3 e portar `mixer_tvc_roll.slx` 1-para-1 para Lua (`FRAME_CLASS = 15`) em `software/flight_software/ardupilot/`.
- [ ] Criar `tools/replay_ardupilot_log.m` para validar `navigation.slx` com *logs* reais `.bin` da bancada face ao EKF3.
- [ ] Atualizar `params_vehicle.m` e `params_sensors.m` com medições reais da Bancada 1 e avançar para Bancadas 2a, 2b, 3 (*Tethered*) e voo livre VTVL.
