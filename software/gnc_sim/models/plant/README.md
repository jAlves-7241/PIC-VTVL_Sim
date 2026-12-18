# Planta Física Modular do Veículo 6-DoF (`models/plant/`)

## Resumo do Contentor (`vehicle_plant.slx`)

**Função:** Espelha a modularidade de `fsw_gnc.slx` no domínio físico contínuo (`ode4` a **2000 Hz**, `SimCfg.Ts_sim = 0.0005 s`), separando atuação/propulsão, aerodinâmica/giroscópico, contacto das 3 pernas com o solo e integrador de corpo rígido 6-DoF em **4 modelos referenciados independentes** apoiados numa **biblioteca reutilizável** (`plant_components_lib.slx`).

| Direção | Porta | Tipo | Conteúdo Principal |
| :--- | :--- | :--- | :--- |
| **Input** | `actuator_cmd` | `Bus: ActuatorCmdBus` | `T_cmd` [N], `dx_cmd`, `dy_cmd`, `dr_cmd` [rad], `armed` |
| **Input** | `env` | `Bus: EnvBus` | `wind_ned` ($3\times 1$, m/s NED), `air_density` ($\rho$, kg/m³) |
| **Output** | `plant_state` | `Bus: PlantStateBus` | `Xe`, `Ve`, `Vb`, `Ab_spec`, `q`, `euler`, `DCM`, `omega`, `omega_dot`, `T_real`, `deltas_real`, `rotor_omega`, `vbat_real`, `leg_forces_z`, `wind_ned` |

> **Arquitetura Livre de *Loops* Algébricos:** O modelo `rigid_body_6dof.slx` é **estritamente próprio** (`ModelReferenceMinAlgLoopOccurrences = 'on'`), expondo exclusivamente os 7 estados integrados (`RigidBodyStateBus`: `Xe`, `Ve`, `Vb`, `q`, `euler`, `DCM`, `omega`) para realimentação de `aerodynamics.slx` e `landing_gear.slx`. As grandezas com *feedthrough* direto (`Ab_spec`, `omega_dot`) e o empacotamento final de `PlantStateBus` vivem apenas no ramo direto (`Plant_State_Packer` em `vehicle_plant.slx`).

---

## Convenções de Eixos e Sinais

- **Plano do solo:** $z_n = 0$ em NED ($+Z_n$ para baixo). Em repouso vertical sobre o solo plano, o CG está em $z_{n,0} = -y_{\text{CG}} = -0{,}431\text{ m}$.
- **Matriz de rotação:** $\mathbf{R}_{bn} = \text{DCM}$ transforma vetores de NED para o referencial do corpo ($\mathbf{v}_b = \mathbf{R}_{bn}\mathbf{v}_n$); a transposta $\mathbf{R}_{bn}^T$ transforma de Corpo para NED.
- **Sinais dos atuadores TVC e *Roll*:**
  - $\delta_x > 0$: bocal aponta para $+Y_b$ $\implies F_y < 0$ (cauda empurrada para $-Y_b$) $\implies M_x > 0$ (nariz inclina para $+Y_b$, acelera $+Y_n$).
  - $\delta_y > 0$: bocal aponta para $-X_b$ $\implies F_x > 0$ (cauda empurrada para $+X_b$) $\implies M_y > 0$ (nariz inclina para $-X_b$, acelera $-X_n$).
  - $\delta_r > 0$: deflexão diferencial das 2 aletas internas gerando $M_z > 0$ (contraria o contra-torque residual $-k_Q T$ da EDF).

---

## Biblioteca Reutilizável (`plant_components_lib.slx`)

Elimina duplicação de blocos de física através de 2 blocos mascarados (fonte única de verdade):
1. **`Servo_2ndOrder`** *(instanciado $3\times$ em `actuators_propulsion.slx` para `Servo_X`, `Servo_Y`, `Servo_Roll`)* — Atraso de transporte, saturação de comando, dinâmica de 2.ª ordem ($\omega_n$, $\zeta$), saturação interna de velocidade, batentes mecânicos e desalinhamento estático.
2. **`Landing_Leg_Contact`** *(instanciado $3\times$ em `landing_gear.slx` para `Perna_1`, `Perna_2`, `Perna_3`)* — Cinemática do pé em NED, contacto unilateral mola-amortecedor, atrito lateral limitado por Coulomb ($\mu F_N$) e projeção de força/momento no corpo.

---

## Modelos Referenciados e Equações

### 1. `actuators_propulsion.slx` (`ActuatorCmdBus`, `EnvBus` $\to$ `PropulsionBus`)
- **Função:** Modela o conjunto eletromecânico (testável isoladamente contra ensaios da **Bancada 1 e 2**): bloqueio de segurança (`armed == false` $\implies$ comandos a zero), dinâmica da EDF escalada pela massa volúmica do ar ($\rho/\rho_0$), 3 servos via `plant_components_lib/Servo_2ndOrder` e cinemática `TVC_e_Roll` com perda aerodinâmica de impulsão nas aletas internas de *roll*.
- **Propulsão EDF e Escala de Densidade do Ar ($\rho / \rho_0$):**

$$T_{\text{ISA}}(s) = \frac{1}{\tau_{\text{edf}} s + 1}\,\operatorname{sat}_{[0,\, T_{\max}]}\!\big(T_{\text{cmd}}(t - \Delta t_{\text{esc}})\big)$$

$$\omega_{\text{rotor}}(t) = \omega_{\max}\sqrt{\frac{\max(T_{\text{ISA}},\, 0)}{T_{\max}}}, \qquad \dot{\omega}_{\text{rotor}}(s) = \frac{s}{0{,}05\,s + 1}\,\omega_{\text{rotor}}(s)$$

$$T_{\text{gross}}(t) = T_{\text{ISA}}(t) \cdot \operatorname{sat}_{[0{,}5,\, 1{,}5]}\!\left(\frac{\rho(t)}{\rho_0}\right), \qquad \rho_0 = P.\text{airDensityRef} = 1{,}225\text{ kg/m}^3$$

- **Servos (`Servo_2ndOrder`):**

$$\ddot{\delta}_{\text{int}} = \omega_n^2\big(\delta_{\text{lim}}(t - \Delta t_{\text{servo}}) - \delta_{\text{int}}\big) - 2\zeta\omega_n\dot{\delta}_{\text{int}}, \qquad |\dot{\delta}_{\text{int}}| \le \dot{\delta}_{\max}, \qquad \delta = \delta_{\text{int}} + \delta_{\text{bias}}$$

- **Perda de Impulsão nas Aletas de *Roll* e Cinemática (`TVC_e_Roll`):**
  As duas aletas internas acompanham o gimbal TVC e sofrem arrasto proporcional à pressão dinâmica do jato ($\propto T_{\text{gross}}$), reduzindo a impulsão líquida efetiva $T_{\text{net}}$ (exportada como `PropulsionBus.T_real`):

$$T_{\text{net}} = T_{\text{gross}} \cdot \operatorname{sat}_{[0,\, 1]}\!\Big(1 - k_{\text{vane},D0} - k_{\text{vane},D2}\sin^2(\delta_r)\Big)$$

$$\mathbf{F}_{\text{TVC}} = T_{\text{net}} \begin{bmatrix} \sin\delta_y\cos\delta_x \\ -\sin\delta_x \\ -\cos\delta_y\cos\delta_x \end{bmatrix}, \qquad \mathbf{r}_{\text{TVC}} = \begin{bmatrix} -x_{\text{CG,off}} \\ -y_{\text{CG,off}} \\ L_{\text{TVC}} \end{bmatrix}$$

$$\mathbf{M}_{\text{TVC}} = \mathbf{r}_{\text{TVC}} \times \mathbf{F}_{\text{TVC}} + \begin{bmatrix} 0 \\ 0 \\ T_{\text{gross}}(k_{\text{vane}}\delta_r - k_Q) - s_{\text{spin}} I_{\text{rotor}}\dot{\omega}_{\text{rotor}} \end{bmatrix}$$

  *(Nota: $k_{\text{vane},D0} = P.\text{rollVaneDrag0} = 0$ por omissão para não duplicar o fator de instalação $0{,}85$ já embutido em `P.thrustMax`; $k_{\text{vane},D2} = P.\text{rollVaneDrag2} = 0{,}35$ gera ~0,8% de perda em *hover* de trim e ~4,1% em deflexão máxima $\pm 20^\circ$, a calibrar na Bancada 1.)*

- **Modelo Futuro de Bateria 6S LiPo e Perda de Impulsão por Tensão *(Planeado — atualmente `vbat_real = P.vbatNom`)*:**
  Para incluir futuramente a descarga e a queda de tensão em carga (*voltage sag*) em `Atuadores` sem criar *loops* algébricos (usando o estado contínuo $T_{\text{gross}}$ para calcular a corrente):
  1. **Estado de carga (*SoC*) e corrente de descarga:**
     $$\text{SoC}(t) = \operatorname{sat}_{[0,\, 1]}\!\left(\text{SoC}_0 - \frac{1}{3600\,C_{\text{Ah}}}\int_0^t I_{\text{bat}}(\tau)\,d\tau\right), \qquad I_{\text{bat}}(t) = I_{\text{avionics}} + I_{\max}\left(\frac{\max(T_{\text{gross}},\, 0)}{T_{\max}}\right)^{3/2}$$
  2. **Modelo de Thévenin com dinâmica de polarização ($\tau_{\text{bat}} \approx 0{,}02\text{ s}$):**
     $$V_{\text{bat}}(s) = \frac{1}{\tau_{\text{bat}} s + 1}\,\max\!\Big(V_{\min},\; V_{\text{OC}}(\text{SoC}) - R_{\text{int}}\,I_{\text{bat}}\Big)$$
     onde $V_{\text{OC}}(\text{SoC})$ é uma *1-D Lookup Table* típica de LiPo 6S ($25{,}2\text{ V} \to 19{,}8\text{ V}$) e $R_{\text{int}} \approx 0{,}03\text{–}0{,}05\,\Omega$ (`P.vbatInternalR`).
  3. **Escalamento da impulsão disponível e do ganho da EDF com $V_{\text{bat}}$:**
     $$u_{\text{esc}} = \operatorname{sat}_{[0,\, 1]}\!\left(\frac{T_{\text{cmd}}(t - \Delta t_{\text{esc}})}{T_{\max}}\right), \qquad T_{\text{target}}(t) = u_{\text{esc}}\,T_{\max}\left(\frac{V_{\text{bat}}(t)}{V_{\text{nom}}}\right)^{p_v}$$
     com $p_v \approx 2{,}0$ (calibrável entre $1{,}8$ e $2{,}0$ na Bancada 1), capturando simultaneamente a redução do teto $T_{\max}(V_{\text{bat}})$ e a variação do ganho vertical em malha aberta, além de exercitar o *failsafe* `FSW.Guid.vbatMinCrit = 19.8 V`.

### 2. `aerodynamics.slx` (`RigidBodyStateBus`, `EnvBus`, `PropulsionBus` $\to$ `AeroLoadsBus`)
- **Função:** Calcula o arrasto linear + quadrático (usando $\rho = \text{env.air\_density}$), o **momento de tombamento devido ao Centro de Pressão (CP)**, o amortecimento rotacional e o **acoplamento giroscópico** da EDF.

$$\mathbf{v}_{\text{rel},b} = \mathbf{R}_{bn}(\mathbf{V}_e - \mathbf{v}_{\text{wind}})$$

$$\mathbf{F}_{\text{aero}} = -\mathbf{D}_{\text{lin}} \odot \mathbf{v}_{\text{rel},b} - \frac{1}{2}\rho\,\mathbf{C}_D\mathbf{A} \odot |\mathbf{v}_{\text{rel},b}| \odot \mathbf{v}_{\text{rel},b}, \qquad \mathbf{M}_{\text{aero}} = \begin{bmatrix} 0 \\ 0 \\ z_{\text{CP}}^b \end{bmatrix} \times \mathbf{F}_{\text{aero}} - \mathbf{D}_{\text{rot}} \odot \boldsymbol{\omega}$$

$$H(t) = s_{\text{spin}}\,I_{\text{rotor}}\,\omega_{\text{rotor}}(t), \qquad \mathbf{M}_{\text{gyro}} = -\boldsymbol{\omega} \times \begin{bmatrix} 0 \\ 0 \\ H(t) \end{bmatrix} = \begin{bmatrix} -H(t)\,\omega_y \\ +H(t)\,\omega_x \\ 0 \end{bmatrix}$$

### 3. `landing_gear.slx` (`RigidBodyStateBus` $\to$ `GroundLoadsBus`)
- **Função:** Calcula independentemente o contacto físico de cada uma das **3 pernas** (`P.footRadius = 0.235 m`, `P.legAnglesDeg = [30, 150, 270]°`) através de 3 instâncias ligadas a `plant_components_lib/Landing_Leg_Contact` (testável isoladamente em ensaios de queda/tombamento).

Para cada pé $i \in \{1, 2, 3\}$ com posição no corpo $\mathbf{r}_{f,i}^b = [R\cos\alpha_i,\; R\sin\alpha_i,\; +y_{\text{CG}}]^T$:

$$\mathbf{p}_i^n = \mathbf{X}_e + \mathbf{R}_{bn}^T\mathbf{r}_{f,i}^b, \qquad \mathbf{v}_i^n = \mathbf{V}_e + \mathbf{R}_{bn}^T(\boldsymbol{\omega} \times \mathbf{r}_{f,i}^b), \qquad \delta_i = \max(0,\, p_{i,z}^n)$$

Quando $p_{i,z}^n > 0$:

$$F_{N,i} = \max\!\big(0,\; k_{\text{leg}}\delta_i + c_{\text{leg}} v_{i,z}^n\big), \qquad F_{x/y,i}^n = \operatorname{sat}_{\pm\mu F_{N,i}}\!\big(-c_{\text{lat}}\,v_{i,x/y}^n\big), \qquad F_{z,i}^n = -F_{N,i}$$

$$\mathbf{F}_{\text{ground}} = \sum_{i=1}^{3} \mathbf{R}_{bn}\mathbf{F}_i^n, \qquad \mathbf{M}_{\text{ground}} = \sum_{i=1}^{3} \left(\mathbf{r}_{f,i}^b \times (\mathbf{R}_{bn}\mathbf{F}_i^n)\right)$$

### 4. `rigid_body_6dof.slx` (`PropulsionBus`, `AeroLoadsBus`, `GroundLoadsBus` $\to$ `RigidBodyStateBus`)
- **Função:** Integra as equações de Newton-Euler 6-DoF em quaterniões (`EOM6DOFBodyQuat`) com gravidade $\mathbf{F}_{\text{grav}} = \mathbf{R}_{bn}[0;\; 0;\; mg]^T$, devolvendo apenas os 7 estados integrados (`RigidBodyStateBus`, sem *feedthrough* direto).

### 5. `Plant_State_Packer` (dentro de `vehicle_plant.slx`)
- **Função:** Calcula no ramo direto a **força específica** (verdade da IMU) e a aceleração angular, e empacota todos os 15 campos de `PlantStateBus`:

$$\mathbf{a}_{\text{spec}} = \frac{\mathbf{F}_{\text{TVC}} + \mathbf{F}_{\text{aero}} + \mathbf{F}_{\text{ground}}}{m}, \qquad \dot{\boldsymbol{\omega}} = \mathbf{I}^{-1}\big(\mathbf{M}_{\text{tot}} - \boldsymbol{\omega} \times (\mathbf{I}\boldsymbol{\omega})\big)$$
