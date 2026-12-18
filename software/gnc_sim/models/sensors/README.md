# Conjunto Modular de Sensores Multi-Taxa (`models/sensors/`)

## Resumo do Contentor (`sensors_suite.slx`)

**Função:** Espelha a modularidade de `vehicle_plant.slx` e `fsw_gnc.slx`, convertendo o estado físico verdadeiro (`PlantStateBus` a 2000 Hz) nas medições discretas multi-taxa da aviónica (`SensorBus`) através de **4 modelos referenciados independentes** (um por dispositivo físico), facilitando a colaboração sem conflitos de *merge* em `.slx` e a adição futura de modelos de ruído, *bias*, *scale factor* e vibração na Fase C.

| Direção | Porta | Tipo | Taxa | Descrição |
| :--- | :--- | :--- | :--- | :--- |
| **Input** | `plant_state` | `Bus: PlantStateBus` | 2000 Hz | Estado físico verdadeiro vindo de `vehicle_plant.slx` |
| **Output** | `sensors` | `Bus: SensorBus` | 400 Hz (transporte) | Medições de IMU (400 Hz), MTF-01P (100 Hz), Barómetro (50 Hz) e ESC (100 Hz) |

> **Nota sobre o Transporte de *Bus* Multi-Taxa:** Como `SensorBus` é um *nonvirtual bus*, todos os seus sinais são empacotados à cadência base do software de bordo (**400 Hz**, `FSW.Rates.Ts_fast`). Cada sensor efetua internamente a retenção `Zero-Order Hold` à sua taxa real (**400 / 100 / 50 Hz**), e o contentor `sensors_suite.slx` aplica os blocos `Rate Transition` para 400 Hz.

---

## Modelos Referenciados, Equações e Convenções

### 1. `sensor_imu.slx` — IMU: Acelerómetro e Giroscópio (400 Hz)
- **Inputs:** `Ab_spec`, `omega`, `omega_dot`, `rotor_omega` *(reservado para vibração harmónica EDF na Fase C)*.
- **Outputs:** `imu_accel`, `imu_gyro` ($3\times 1$, em $\mathcal{F}_b$, 400 Hz).
- **Convenção:** Em repouso vertical na rampa, a força específica medida é $\mathbf{a}_{\text{spec}} = [0;\; 0;\; -g]^T$ (reação do solo apontada para $-Z_b$).
- **Equações:**
  - *Baseline atual (geometria + braço de posição `P.imuLeverArmBody` = $\mathbf{r}_{\text{IMU}}^b$):*
    $$\mathbf{a}_{\text{IMU,true}} = \mathbf{a}_{\text{spec}} + \dot{\boldsymbol{\omega}} \times \mathbf{r}_{\text{IMU}}^b + \boldsymbol{\omega} \times (\boldsymbol{\omega} \times \mathbf{r}_{\text{IMU}}^b)$$
    $$\mathbf{a}_{\text{IMU}}[k] = \operatorname{ZOH}_{400\text{ Hz}}(\mathbf{a}_{\text{IMU,true}}), \qquad \boldsymbol{\omega}_{\text{IMU}}[k] = \operatorname{ZOH}_{400\text{ Hz}}(\boldsymbol{\omega})$$
  - *Extensão da Fase C (ruído, bias, scale factor e vibração EDF de 12 pás):*
    $$\mathbf{a}_{\text{IMU}} = \mathbf{S}_a \mathbf{a}_{\text{IMU,true}} + \mathbf{b}_a + \mathbf{n}_a + \mathbf{v}_{\text{EDF},a}(\omega_{\text{rotor}}), \qquad \boldsymbol{\omega}_{\text{IMU}} = \mathbf{S}_g \boldsymbol{\omega} + \mathbf{b}_g + \mathbf{n}_g + \mathbf{v}_{\text{EDF},g}(\omega_{\text{rotor}})$$

### 2. `sensor_mtf01p.slx` — Módulo MicoAir MTF-01P (100 Hz)
Agrupa fisicamente o módulo MTF-01P num único ficheiro `.slx`, mas **mantém os dois sensores como subsistemas internos completamente independentes**, cada um com os seus próprios parâmetros (`S.lidar*` vs. `S.optflow*`) e retenções ZOH dedicadas:

- **Inputs:** `Xe`, `DCM`, `Vb`, `omega`.
- **Outputs:** `lidar_range` [m], `lidar_valid` [boolean], `optflow_rate` ($2\times 1$, rad/s), `optflow_qual` (`uint8`, 0–255).

#### 2A. Subsistema `LiDAR_MTF01P` (Parâmetros `S.lidar*`, 100 Hz)
- Posição do sensor e direção do feixe em NED (com $\mathbf{r}_{\text{mtf}}^b = P.\text{mtfLeverArmBody} = [0{,}000;\; 0{,}082;\; 0{,}081]^T\text{ m}$):
  $$\mathbf{p}_{\text{mtf}}^n = \mathbf{X}_e + \mathbf{R}_{bn}^T \mathbf{r}_{\text{mtf}}^b, \qquad \mathbf{d}_{\text{beam}}^n = \mathbf{R}_{bn}^T \begin{bmatrix} 0 \\ 0 \\ 1 \end{bmatrix}$$
- Distância inclinada (*slant range*) até ao solo ($z_n = 0$):
  $$r_{\text{true}} = \frac{-p_{\text{mtf},z}^n}{\max(d_{\text{beam},z}^n,\; 0{,}2)}, \qquad r_{\text{meas}} = \operatorname{sat}_{[r_{\min},\, r_{\max}]}(r_{\text{true}})$$
- Validade independente (cone + limites de alcance):
  $$\text{lidar\_valid} = \big(d_{\text{beam},z}^n \ge \cos(S.\text{lidarMaxTiltRad})\big) \land (r_{\text{true}} \ge S.\text{lidarRangeMin}) \land (r_{\text{true}} \le S.\text{lidarRangeMax})$$

#### 2B. Subsistema `OptFlow_MTF01P` (Parâmetros `S.optflow*`, 100 Hz)
- Cinemática própria do sensor (altura local do sensor e velocidade linear com *lever arm*):
  $$h_{\text{mtf}} = -\big(\mathbf{X}_e + \mathbf{R}_{bn}^T \mathbf{r}_{\text{mtf}}^b\big)_z, \qquad \mathbf{v}_{\text{mtf}}^b = \mathbf{v}_b + \boldsymbol{\omega} \times \mathbf{r}_{\text{mtf}}^b, \qquad h_{\text{safe}} = \max(h_{\text{mtf}},\; S.\text{optflowMinHeight})$$
- Taxas angulares aparentes acopladas às taxas do corpo:
  $$\dot{\theta}_{\text{of},x} = \frac{v_{\text{mtf},x}^b}{h_{\text{safe}}} - \omega_y, \qquad \dot{\theta}_{\text{of},y} = \frac{v_{\text{mtf},y}^b}{h_{\text{safe}}} + \omega_x$$
- Qualidade dinâmica independente (`uint8`):
  $$\text{optflow\_qual} = \begin{cases} 255, & \text{se } h_{\text{mtf}} \in [S.\text{optflowMinHeight},\; S.\text{optflowMaxHeight}] \land d_{\text{beam},z}^n \ge \cos(S.\text{optflowMaxTiltRad}) \\ 0, & \text{caso contrário} \end{cases}$$

### 3. `sensor_baro.slx` — Barómetro DPS310 (50 Hz)
- **Inputs:** `Xe`, `T_real`. **Output:** `baro_alt` [m] (50 Hz).
- **Equação:** Calcula a altitude relativa ao solo com termo opcional de efeito de solo barométrico (`S.baroGroundEffect`, `0.0 m` por omissão no baseline):
  $$h_{\text{AGL}} = -X_{e,z} - P.y_{\text{CG}}, \qquad h_{\text{baro}} = \operatorname{ZOH}_{50\text{ Hz}}\!\left(h_{\text{AGL}} + S.\text{baroGroundEffect}\cdot\exp\!\left(-\frac{\max(h_{\text{AGL}}, 0)}{0{,}5}\right)\cdot\frac{\max(T_{\text{real}}, 0)}{P.T_{\max}}\right)$$

### 4. `sensor_esc_telemetry.slx` — Telemetria ESC DShot600 / AM32 (100 Hz)
- **Inputs:** `rotor_omega`, `vbat_real`. **Outputs:** `esc_erpm` [rad/s], `vbat_meas` [V] (100 Hz).
- Amostra `rotor_omega` e `vbat_real` a 100 Hz (`FSW.Rates.Ts_med`), preparado para ruído e quantização na Fase C.
