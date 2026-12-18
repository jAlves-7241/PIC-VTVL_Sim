# Conjunto de Sensores Multi-Taxa (`models/sensors/`)

## Resumo (`sensors_suite.slx`)

**Função:** Converte o estado físico verdadeiro da planta (`PlantStateBus` a 2000 Hz) nas medições discretas multi-taxa produzidas pela aviónica de bordo (`SensorBus`), respeitando a geometria real de montagem (braços de posição / *lever arms*) e as frequências reais de amostragem (*Zero-Order Hold*) de cada sensor.

| Direção | Porta | Tipo | Taxa | Descrição |
| :--- | :--- | :--- | :--- | :--- |
| **Input** | `plant_state` | `Bus: PlantStateBus` | 2000 Hz | Estado físico verdadeiro vindo de `env_and_plant.slx` |
| **Output** | `sensors` | `Bus: SensorBus` | 400 Hz (transporte) | Medições de IMU (400 Hz), LiDAR/Optical Flow/ESC (100 Hz) e Barómetro (50 Hz) |

> **Nota sobre o Transporte de *Bus* Multi-Taxa:** Como `SensorBus` é um *nonvirtual bus*, todos os seus sinais são empacotados à cadência base do software de bordo (**400 Hz**, `FSW.Rates.Ts_fast`). No entanto, os sensores mais lentos passam primeiro pelos respetivos blocos `Zero-Order Hold` a **100 Hz** ou **50 Hz**, preservando exatamente a sua retenção em patamar antes do `Rate Transition` para 400 Hz.

---

## Subsistemas Internos, Equações e Convenções

### 1. IMU — Acelerómetro e Giroscópio (400 Hz)
- **Inputs:** `Ab_spec`, `omega`. **Outputs:** `imu_accel`, `imu_gyro` ($3\times 1$, em $\mathcal{F}_b$).
- **Convenção:** Em repouso vertical na rampa, a força específica medida pelo acelerómetro é $\mathbf{a}_{\text{spec}} = [0;\; 0;\; -g]^T$ (reação do solo apontada para cima, $-Z_b$).
- **Equações:**
  - *Baseline atual (Fase B, geometria ideal):*
    $$\mathbf{a}_{\text{IMU}}[k] = \mathbf{a}_{\text{spec}}(k T_{s,\text{fast}}), \qquad \boldsymbol{\omega}_{\text{IMU}}[k] = \boldsymbol{\omega}(k T_{s,\text{fast}})$$
  - *Extensão da Fase C (ruído, bias e vibração da EDF de 12 pás):*
    $$\mathbf{a}_{\text{IMU}} = \mathbf{a}_{\text{spec}} + \mathbf{b}_a + \mathbf{n}_a + \mathbf{v}_{\text{EDF},a}(\omega_{\text{rotor}}), \qquad \boldsymbol{\omega}_{\text{IMU}} = \boldsymbol{\omega} + \mathbf{b}_g + \mathbf{n}_g + \mathbf{v}_{\text{EDF},g}(\omega_{\text{rotor}})$$

### 2. `LiDAR_MTF01P` — Telémetro Laser (100 Hz)
- **Inputs:** `Xe`, `DCM`. **Outputs:** `lidar_range` [m], `lidar_valid` [boolean].
- **Função:** Modela a medição real de distância inclinada (*slant range*) do sensor MicoAir MTF-01P montado no ponto $\mathbf{r}_{\text{mtf}}^b = [0{,}000;\; 0{,}082;\; 0{,}081]^T\text{ m}$ (ICD), com feixe laser apontado ao longo de $+Z_b$.
- **Equações:**
  - Posição do sensor e direção do feixe em NED:
    $$\mathbf{p}_{\text{mtf}}^n = \mathbf{X}_e + \mathbf{R}_{bn}^T \mathbf{r}_{\text{mtf}}^b, \qquad \mathbf{d}_{\text{beam}}^n = \mathbf{R}_{bn}^T \begin{bmatrix} 0 \\ 0 \\ 1 \end{bmatrix}$$
  - Distância inclinada até ao plano do solo ($z_n = 0$):
    $$r_{\text{true}} = \frac{-p_{\text{mtf},z}^n}{\max(d_{\text{beam},z}^n,\; 0{,}2)}, \qquad r_{\text{meas}} = \operatorname{sat}_{[r_{\min},\, r_{\max}]}(r_{\text{true}})$$
  - Validade do cone de inclinação: `lidar_valid` $= (d_{\text{beam},z}^n \ge \cos\alpha_{\max})$, com $\alpha_{\max} = 30^\circ$ (`S.lidarMaxTiltRad`).

### 3. `OptFlow_MTF01P` — Fluxo Ótico (100 Hz)
- **Inputs:** `Xe`, `Vb`, `omega`. **Outputs:** `optflow_rate` ($2\times 1$, rad/s), `optflow_qual` (`uint8`, 0–255).
- **Função:** Calcula as taxas angulares aparentes do solo vistas pela câmara inferior, incluindo o acoplamento físico com as taxas angulares de rotação do corpo ($\omega_x, \omega_y$).
- **Equações:** Com altura efetiva $h_{\text{safe}} = \max(-X_{e,z},\; h_{\min})$:

$$\dot{\theta}_{\text{of},x} = \frac{v_{b,x}}{h_{\text{safe}}} - \omega_y, \qquad \dot{\theta}_{\text{of},y} = \frac{v_{b,y}}{h_{\text{safe}}} + \omega_x$$

*(Na Fase C, o estimador de navegação desacopla estas taxas do giroscópio para recuperar a velocidade horizontal real.)*

### 4. Barómetro DPS310 (50 Hz) e Telemetria ESC (100 Hz)
- **Barómetro:** Calcula a altitude relativa ao solo $h_{\text{baro}} = -X_{e,z} - y_{\text{CG}}$ amostrada a 50 Hz (`FSW.Rates.Ts_slow`).
- **ESC (DShot600 / AM32):** Amostra `rotor_omega` (`esc_erpm`) e `vbat_real` (`vbat_meas`) a 100 Hz (`FSW.Rates.Ts_med`).
