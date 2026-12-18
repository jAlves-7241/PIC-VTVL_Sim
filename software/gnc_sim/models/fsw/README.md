# Software de Bordo — Fronteira Discreta GNC (`models/fsw/`)

## Resumo do Contentor (`fsw_gnc.slx`)

**Função:** Define a **fronteira 100% discreta** do código que correrá na controladora de voo (Matek H743-SLIM V3 / ArduPilot HAL). Encadeia sequencialmente os 4 módulos independentes: `Navigation` $\to$ `Guidance` $\to$ `Control` $\to$ `Mixer`.

| Direção | Porta | Tipo | Descrição |
| :--- | :--- | :--- | :--- |
| **Input** | `sensors` | `Bus: SensorBus` | Medições multi-taxa da aviónica (400 Hz transporte) |
| **Input** | `plant_truth` | `Bus: PlantStateBus` | Verdade física *(usada apenas na variante `NAV_MODE == 0`)* |
| **Input** | `mission_cmd` | `Bus: MissionCmdBus` | Comandos do operador/GCS e trajetória externa |
| **Output** | `actuator_cmd` | `Bus: ActuatorCmdBus` | Comandos finais `[T_cmd, dx_cmd, dy_cmd, dr_cmd, armed]` (400 Hz) |
| **Output** | `nav_state` | `Bus: NavStateBus` | Estado estimado (para telemetria e análise) |
| **Output** | `guidance_cmd` | `Bus: GuidanceCmdBus` | Referências e modo de voo ativos |

> **Regra de Separação:** Nenhum modelo dentro de `models/fsw/` acede aos parâmetros verdadeiros da planta `P.*`; todos utilizam exclusivamente o modelo nominal interno `FSW.Nom.*` e os seus próprios ganhos `FSW.*`.

---

## 1. `navigation.slx` (400 Hz — Estimação de Estado)

**Função:** Produz uma estimativa unificada `NavStateBus` a partir de `SensorBus` (ou da verdade física em modo de desenvolvimento), através de um *Variant Subsystem* controlado por `NAV_MODE`.
- **Inputs:** `sensors` (`SensorBus`), `plant_truth` (`PlantStateBus`). **Output:** `nav_state` (`NavStateBus`).

### Variantes e Equações
- **`NAV_MODE == 0` (`Ideal_GroundTruth`) [Ativo]:**
  - Amostra $\mathbf{X}_e, \mathbf{V}_e, \mathbf{q}, \boldsymbol{\eta}, \boldsymbol{\omega}$ a 400 Hz, calcula $h_{\text{AGL}} = -X_{e,z} - y_{\text{CG,nom}}$, fixa $\hat{\mathbf{b}}_g = \mathbf{0}$ e `nav_healthy = true`.
- **`NAV_MODE == 1` (`PreFilter_Mahony_LinearKF`) [Estrutura pronta para Fase C]:**
  - **Pré-filtragem (400 Hz):** Biquad LPF + filtro Notch sintonizado na frequência da EDF.
  - **Atitude (Mahony em quaternião):** $\dot{\hat{\mathbf{q}}} = \frac{1}{2}\hat{\mathbf{q}} \otimes [0,\; \boldsymbol{\omega}_{\text{filt}} - \hat{\mathbf{b}}_g + K_p\mathbf{e}_a]^T$, $\dot{\hat{\mathbf{b}}}_g = -K_i\mathbf{e}_a$.
  - **KF Linear Vertical (3 estados $[h_{\text{CG}}, v_h, b_{az}]^T$):** Predição a 400 Hz com IMU + atualização a 100 Hz com LiDAR compensado $h_{\text{CG,meas}} = r_{\text{lidar}}\cos\hat{\phi}\cos\hat{\theta} - (\hat{\mathbf{R}}_{bn}^T\mathbf{r}_{\text{mtf}}^b)_z$ + Barómetro a 50 Hz.
  - **KF Linear Horizontal (4 estados $[x_n, y_n, v_N, v_E]^T$):** Predição IMU a 400 Hz + atualização a 100 Hz via *Optical Flow* compensado de giroscópio.

---

## 2. `guidance.slx` (50 Hz — Guiamento de Missão e *Failsafes*)

**Função:** Determina o estado da missão (`FlightMode`), autoriza ou corta a propulsão (`armed`, `reset_integrators`) e gera referências de posição, velocidade e aceleração (`GuidanceCmdBus`), através de um *Variant Subsystem* controlado por `GUID_MODE`.
- **Inputs:** `nav_state` (`NavStateBus`), `mission_cmd` (`MissionCmdBus`). **Output:** `guidance_cmd` (`GuidanceCmdBus`).

### Variantes e Equações
- **`GUID_MODE == 0` (`External_Ref`) [Ativo]:**
  - Lógica de segurança: $\text{armed} = \text{arm\_cmd} \land \neg\text{abort\_cmd}$, $\text{reset\_integrators} = \neg\text{armed}$.
  - Modo: `FlightMode.HOVER` se armado, `FlightMode.IDLE` se desarmado; encaminha `ext_pos_ref`, `ext_vel_ref`, `ext_acc_ref` e `ext_psi_ref`.
- **`GUID_MODE == 1` (`Stateflow_FSM_Flare` / `ZEM-ZEV`) [Estrutura pronta para Fase D]:**
  - **Perfil suave de *flare*:** $v_{z,\text{ref}}(h_{\text{AGL}}) = v_{\text{td}} + (v_{\text{desc}} - v_{\text{td}})\,\operatorname{clamp}(h_{\text{AGL}}/h_{\text{flare}}, 0, 1)^p$.
  - **Guiamento analítico ZEM/ZEV:** $\mathbf{a}_{\text{cmd,NED}} = \frac{6}{t_{go}^2}(\mathbf{r}_f - \hat{\mathbf{r}} - \hat{\mathbf{v}} t_{go}) + \frac{2}{t_{go}}(\mathbf{v}_f - \hat{\mathbf{v}}) - \mathbf{g}_{\text{NED}}$.

---

## 3. `control.slx` (100 Hz / 400 Hz — Controlo de Voo)

**Função:** Calcula a impulsão total $T_{\text{cmd}}$ e os momentos no corpo $\mathbf{M}_{\text{cmd}} = [M_x, M_y, M_z]^T$ necessários para seguir `GuidanceCmdBus` dado `NavStateBus`, através de um *Variant Subsystem* controlado por `CTRL_MODE`.
- **Inputs:** `nav_state` (`NavStateBus`), `guidance_cmd` (`GuidanceCmdBus`). **Output:** `wrench_cmd` (`WrenchCmdBus`).

### Variante Ativa: `CTRL_MODE == 0` (`Cascaded_PID_Vel`)

Todos os integradores possuem *anti-windup* (`clamping`) e **reset externo por nível (`reset_integrators`)**, impedindo acumulação de erro enquanto o veículo repousa desarmado na rampa.

#### A. Canal Vertical (`Vertical_PosVel`, 100 Hz)
Converte cotas NED em grandezas positivas para cima ($h = -z_n$, $v_h = -v_D$, $a_{h,\text{ff}} = -a_{D,\text{ff}}$):

$$v_{h,\text{ref}} = \operatorname{sat}_{[-v_{\text{desc}},\, v_{\text{climb}}]}\!\big(K_{p,h}(h_{\text{ref}} - \hat{h}) + v_{h,\text{ff}}\big)$$

$$a_{z,\text{des}} = \operatorname{sat}_{[a_{\min},\, a_{\max}]}\!\big(\text{PID}_{v_h}(v_{h,\text{ref}} - \hat{v}_h) + a_{h,\text{ff}}\big)$$

Compensação de inclinação para manter a sustentação vertical constante em manobras laterais:

$$T_{\text{cmd}} = \begin{cases} \operatorname{sat}_{[0,\, T_{\max}]}\!\left(\dfrac{m_{\text{nom}}(g + a_{z,\text{des}})}{\max(\cos\hat{\phi}\cos\hat{\theta},\; \cos 35^\circ)}\right), & \text{se } \text{armed} = \text{true} \\ 0, & \text{se } \text{armed} = \text{false} \end{cases}$$

#### B. Canal Horizontal (`Horizontal_PosVel` + `Rot_Psi`, 100 Hz)
Malha em cascata Posição P $\to$ Velocidade PI (sem derivada sobre a posição, para robustez ao ruído de *Optical Flow*):

$$v_{N/E,\text{ref}} = \operatorname{sat}_{\pm v_{xy,\max}}\!\big(K_{p,xy}(p_{N/E,\text{ref}} - \hat{p}_{N/E}) + v_{N/E,\text{ff}}\big)$$

$$a_{N/E} = \text{PI}_{v_{xy}}(v_{N/E,\text{ref}} - \hat{v}_{N/E}) + a_{N/E,\text{ff}}$$

Rotação do plano NED para o plano horizontal do corpo (`Rot_Psi`):

$$\begin{bmatrix} a_{bx} \\ a_{by} \end{bmatrix} = \begin{bmatrix} \cos\hat{\psi} & \sin\hat{\psi} \\ -\sin\hat{\psi} & \cos\hat{\psi} \end{bmatrix} \begin{bmatrix} a_N \\ a_E \end{bmatrix}$$

Conversão de aceleração em ângulos de inclinação escalada pela aceleração vertical real $a_{\text{vert}} = \max(T_{\text{cmd}}/m_{\text{nom}},\; 0{,}5 g)$:

$$\phi_{\text{ref}} = \operatorname{sat}_{\pm\theta_{\max}}\!\big(+\operatorname{atan2}(a_{by},\, a_{\text{vert}})\big), \qquad \theta_{\text{ref}} = \operatorname{sat}_{\pm\theta_{\max}}\!\big(-\operatorname{atan2}(a_{bx},\, a_{\text{vert}})\big)$$

*(Convenção de sinais: acelerar para $+X_b$ requer inclinar o nariz para $+X_b$, ou seja, $\theta < 0$; acelerar para $+Y_b$ requer $\phi > 0$.)*

#### C. Atitude e Taxas Angulares (`Attitude_Rate`, 400 Hz)
Normalização do erro de *roll axial* $\psi$ para $[-\pi, \pi]$ (evita saltos de $360^\circ$):

$$e_\psi = \operatorname{atan2}\!\big(\sin(\psi_{\text{ref}} - \hat{\psi}),\; \cos(\psi_{\text{ref}} - \hat{\psi})\big)$$

Malha externa P de atitude $\to$ saturação de taxas $\to$ malha interna PID discreta a 400 Hz:

$$\omega_{i,\text{ref}} = \operatorname{sat}_{\pm\omega_{i,\max}}\!\big(K_{p,\text{att},i}\,e_i\big), \qquad M_i = \operatorname{sat}_{\pm M_{i,\max}}\!\big(\text{PID}_{\omega,i}(\omega_{i,\text{ref}} - \hat{\omega}_i)\big), \quad i \in \{\phi, \theta, \psi\}$$

### Variante Futura: `CTRL_MODE == 1` (`LQI_Multivariable`) [Fase D]
Realimentação ótima multivariável sobre o modelo linearizado em *hover*: $\mathbf{u} = \mathbf{u}_0 - \mathbf{K}_x\Delta\hat{\mathbf{x}} - \mathbf{K}_i\mathbf{x}_I$.

---

## 4. `mixer_tvc_roll.slx` (400 Hz — Alocação de Atuadores)

**Função:** Converte o binário e impulsão desejados (`WrenchCmdBus`) nos ângulos de comando reais do gimbal TVC e das aletas internas de *roll* (`ActuatorCmdBus`). Espelha 1-para-1 o script Lua `FRAME_CLASS = 15` no ArduPilot.
- **Input:** `wrench_cmd` (`WrenchCmdBus`). **Output:** `actuator_cmd` (`ActuatorCmdBus`).

### Equações (Inversão Exata + *Feedforward* de Contra-Torque)
1. **Impulsão efetiva segura** (evita divisão por zero quando $T_{\text{cmd}}$ é baixo):

$$T_{\text{eff}} = \operatorname{sat}_{[T_{\min,\text{alloc}},\, T_{\max,\text{nom}}]}(T_{\text{cmd}}), \qquad T_{\min,\text{alloc}} = 0{,}40\,m_{\text{nom}}g$$

2. **Inversão cinemática exata do TVC** (inversa direta de `TVC_e_Roll`):

$$\delta_{x,\text{cmd}} = \operatorname{sat}_{\pm\delta_{\text{nom}}}\!\left(\arcsin\!\left(\operatorname{sat}_{\pm 0{,}99}\!\left(\frac{M_x}{T_{\text{eff}} L_{\text{TVC,nom}}}\right)\right)\right)$$

$$\delta_{y,\text{cmd}} = \operatorname{sat}_{\pm\delta_{\text{nom}}}\!\left(\arcsin\!\left(\operatorname{sat}_{\pm 0{,}99}\!\left(\frac{M_y}{T_{\text{eff}} L_{\text{TVC,nom}} \cos\delta_{x,\text{cmd}}}\right)\right)\right)$$

3. **Alocação das aletas internas de *roll* com *feedforward* de contra-torque $k_Q$:**

$$\delta_{r,\text{cmd}} = \operatorname{sat}_{\pm\delta_{r,\max}}\!\left(\frac{M_z + k_{Q,\text{nom}}\,T_{\text{eff}}}{k_{\text{vane,nom}}\,T_{\text{eff}}}\right)$$

4. **Corte de segurança:** Se `armed == false`, força $T_{\text{cmd}} = \delta_{x,\text{cmd}} = \delta_{y,\text{cmd}} = \delta_{r,\text{cmd}} = 0$.
