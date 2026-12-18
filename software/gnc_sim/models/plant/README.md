# Ambiente e Planta Física 6-DoF (`models/plant/`)

## Resumo (`env_and_plant.slx`)

**Função:** Simula a física contínua completa do protótipo Andorinha VTVL (integrador `ode4` a **2000 Hz**, `SimCfg.Ts_sim = 0.0005 s`), incluindo vento/turbulência, dinâmica de atuadores com atrasos, forças e momentos propulsivos (TVC + aletas de *roll*), aerodinâmica com centro de pressão, acoplamento giroscópico, contacto das 3 pernas com o solo e equações do movimento 6-DoF em quaterniões.

| Direção | Porta | Tipo | Conteúdo Principal |
| :--- | :--- | :--- | :--- |
| **Input** | `actuator_cmd` | `Bus: ActuatorCmdBus` | `T_cmd` [N], `dx_cmd`, `dy_cmd`, `dr_cmd` [rad], `armed` |
| **Output** | `plant_state` | `Bus: PlantStateBus` | `Xe`, `Ve`, `Vb`, `Ab_spec`, `q`, `euler`, `DCM`, `omega`, `omega_dot`, `T_real`, `deltas_real`, `rotor_omega`, `vbat_real`, `leg_forces_z`, `wind_ned` |

---

## Convenções de Eixos e Sinais

- **Plano do solo:** $z_n = 0$ em NED ($+Z_n$ para baixo). Em repouso vertical sobre o solo plano, o CG está em $z_{n,0} = -y_{\text{CG}} = -0{,}431\text{ m}$.
- **Matriz de rotação:** $\mathbf{R}_{bn} = \text{DCM}$ transforma vetores de NED para o referencial do corpo ($\mathbf{v}_b = \mathbf{R}_{bn}\mathbf{v}_n$); a transposta $\mathbf{R}_{bn}^T$ transforma de Corpo para NED.
- **Sinais dos atuadores TVC e *Roll*:**
  - $\delta_x > 0$: bocal aponta para $+Y_b$ $\implies F_y < 0$ (cauda empurrada para $-Y_b$) $\implies M_x > 0$ (nariz inclina para $+Y_b$, acelera $+Y_n$).
  - $\delta_y > 0$: bocal aponta para $-X_b$ $\implies F_x > 0$ (cauda empurrada para $+X_b$) $\implies M_y > 0$ (nariz inclina para $-X_b$, acelera $-X_n$).
  - $\delta_r > 0$: deflexão diferencial das 2 aletas internas gerando $M_z > 0$ (contraria o contra-torque residual $-k_Q T$ da EDF).

---

## Subsistemas Internos e Equações

### 1. `Vento`
- **Inputs:** Nenhum (parâmetros em `E.*`). **Output:** `wind_ned` ($3\times 1$, m/s em NED).
- **Função:** Gera vento ambiente composto por vento médio constante, rajada oblíqua suavizada e turbulência aleatória temporizada.

$$\mathbf{v}_{\text{wind}}(t) = \mathbf{v}_{\text{base}} + \mathbf{v}_{\text{gust}}\,\mathcal{L}^{-1}\!\left\{\frac{1}{\tau_{\text{gust}} s + 1}\right\} * \mathbf{1}_{[t_{\text{in}},\, t_{\text{fim}}]}(t) + \mathbf{1}_{[t_{\text{turb}},\,\infty)}(t)\,\big(\boldsymbol{\sigma}_{\text{turb}} \odot \mathbf{w}(t)\big)$$

### 2. `Atuadores` (`EDF` + `Servo_X`, `Servo_Y`, `Servo_Roll`)
- **Input:** `ActuatorCmdBus`. **Outputs:** `T_real`, `dx`, `dy`, `dr`, `rotor_omega`, `rotor_alpha`, `vbat_real`.
- **Função:** Aplica bloqueio de segurança (`armed == false` $\implies$ comandos a zero), atrasos de transporte (`P.escDelay`, `P.servoDelay`) e dinâmica física dos atuadores.
- **Propulsão EDF:**

$$T_{\text{real}}(s) = \frac{1}{\tau_{\text{edf}} s + 1}\,\operatorname{sat}_{[0,\, T_{\max}]}\!\big(T_{\text{cmd}}(t - \Delta t_{\text{esc}})\big)$$

$$\omega_{\text{rotor}}(t) = \omega_{\max}\sqrt{\frac{\max(T_{\text{real}},\, 0)}{T_{\max}}}, \qquad \dot{\omega}_{\text{rotor}}(s) = \frac{s}{0{,}05\,s + 1}\,\omega_{\text{rotor}}(s)$$

- **Servos não-lineares de 2.ª ordem (`Servo_X/Y/Roll`):** Dinâmica com frequência natural $\omega_n$ (`P.servoWn`), amortecimento $\zeta$ (`P.servoZeta`), saturação interna de velocidade (`±P.servoRateLimit`), batentes mecânicos (`±P.tvcLimitMech` ou `±P.rollVaneLimit`) e eventual enviesamento estático de montagem $\delta_{\text{bias}}$:

$$\ddot{\delta}_{\text{int}} = \omega_n^2\big(\delta_{\text{lim}}(t - \Delta t_{\text{servo}}) - \delta_{\text{int}}\big) - 2\zeta\omega_n\dot{\delta}_{\text{int}}, \qquad |\dot{\delta}_{\text{int}}| \le \dot{\delta}_{\max}, \qquad \delta = \delta_{\text{int}} + \delta_{\text{bias}}$$

### 3. `TVC_e_Roll`
- **Inputs:** `T`, `dx`, `dy`, `dr`, `rotor_alpha`. **Outputs:** `F_TVC` ($3\times 1$, N), `M_TVC` ($3\times 1$, N·m) em $\mathcal{F}_b$.
- **Função:** Converte a impulsão e deflexões reais do gimbal e das aletas em forças e momentos no referencial do corpo, incluindo excentricidade do CG e binário inercial de aceleração do rotor.

$$\mathbf{F}_{\text{TVC}} = T \begin{bmatrix} \sin\delta_y\cos\delta_x \\ -\sin\delta_x \\ -\cos\delta_y\cos\delta_x \end{bmatrix}, \qquad \mathbf{r}_{\text{TVC}} = \begin{bmatrix} -x_{\text{CG,off}} \\ -y_{\text{CG,off}} \\ L_{\text{TVC}} \end{bmatrix}$$

$$\mathbf{M}_{\text{TVC}} = \mathbf{r}_{\text{TVC}} \times \mathbf{F}_{\text{TVC}} + \begin{bmatrix} 0 \\ 0 \\ T(k_{\text{vane}}\delta_r - k_Q) - s_{\text{spin}} I_{\text{rotor}}\dot{\omega}_{\text{rotor}} \end{bmatrix}$$

### 4. `Arrasto_Aero`
- **Inputs:** `Ve`, `wind_ned`, `DCM`, `omega`. **Outputs:** `F_aero` ($3\times 1$, N), `M_aero` ($3\times 1$, N·m) em $\mathcal{F}_b$.
- **Função:** Calcula o arrasto aerodinâmico linear + quadrático, o **momento de tombamento devido ao desvio do Centro de Pressão (CP)** e o amortecimento angular.

$$\mathbf{v}_{\text{rel},b} = \mathbf{R}_{bn}(\mathbf{V}_e - \mathbf{v}_{\text{wind}})$$

$$\mathbf{F}_{\text{aero}} = -\mathbf{D}_{\text{lin}} \odot \mathbf{v}_{\text{rel},b} - \frac{1}{2}\rho\,\mathbf{C}_D\mathbf{A} \odot |\mathbf{v}_{\text{rel},b}| \odot \mathbf{v}_{\text{rel},b}$$

$$\mathbf{M}_{\text{aero}} = \begin{bmatrix} 0 \\ 0 \\ z_{\text{CP}}^b \end{bmatrix} \times \mathbf{F}_{\text{aero}} - \mathbf{D}_{\text{rot}} \odot \boldsymbol{\omega}$$

*(Convenção: $z_{\text{CP}}^b < 0$ indica CP acima do CG em direção ao nariz, originando instabilidade aerodinâmica realista sob rajadas laterais.)*

### 5. `Giroscopico`
- **Inputs:** `omega`, `rotor_omega`. **Output:** `M_gyro` ($3\times 1$, N·m) em $\mathcal{F}_b$.
- **Função:** Modela o acoplamento de precessão giroscópica entre *pitch* e *tilt X* escalado pela rotação instantânea da EDF (anula-se quando o motor está parado).

$$H(t) = s_{\text{spin}}\,I_{\text{rotor}}\,\omega_{\text{rotor}}(t), \qquad \mathbf{M}_{\text{gyro}} = -\boldsymbol{\omega} \times \begin{bmatrix} 0 \\ 0 \\ H(t) \end{bmatrix} = \begin{bmatrix} -H(t)\,\omega_y \\ +H(t)\,\omega_x \\ 0 \end{bmatrix}$$

### 6. `Gravidade`
- **Input:** `DCM`. **Output:** `F_grav` ($3\times 1$, N) em $\mathcal{F}_b$.

$$\mathbf{F}_{\text{grav}} = \mathbf{R}_{bn} \begin{bmatrix} 0 \\ 0 \\ m g \end{bmatrix}$$

### 7. `Solo_3Pernas` (`Perna_1`, `Perna_2`, `Perna_3`)
- **Inputs:** `Xe`, `Ve`, `DCM`, `omega`. **Outputs:** `F_ground` ($3\times 1$, N), `M_ground` ($3\times 1$, N·m) em $\mathcal{F}_b$, `leg_forces_z` ($3\times 1$, N).
- **Função:** Calcula independentemente o contacto físico de cada uma das 3 pernas do trem de aterragem (`P.footRadius = 0.235 m`, `P.legAnglesDeg = [30, 150, 270]°`), produzindo forças de reação, atrito lateral e **momentos restauradores ou de tombamento**.

Para cada pé $i \in \{1, 2, 3\}$ com posição no corpo $\mathbf{r}_{f,i}^b = [R\cos\alpha_i,\; R\sin\alpha_i,\; +y_{\text{CG}}]^T$:

$$\mathbf{p}_i^n = \mathbf{X}_e + \mathbf{R}_{bn}^T\mathbf{r}_{f,i}^b, \qquad \mathbf{v}_i^n = \mathbf{V}_e + \mathbf{R}_{bn}^T(\boldsymbol{\omega} \times \mathbf{r}_{f,i}^b), \qquad \delta_i = \max(0,\, p_{i,z}^n)$$

Quando $p_{i,z}^n > 0$ (contacto com o solo):

$$F_{N,i} = \max\!\big(0,\; k_{\text{leg}}\delta_i + c_{\text{leg}} v_{i,z}^n\big), \qquad F_{x/y,i}^n = \operatorname{sat}_{\pm\mu F_{N,i}}\!\big(-c_{\text{lat}}\,v_{i,x/y}^n\big), \qquad F_{z,i}^n = -F_{N,i}$$

$$\mathbf{F}_{\text{ground}} = \sum_{i=1}^{3} \mathbf{R}_{bn}\mathbf{F}_i^n, \qquad \mathbf{M}_{\text{ground}} = \sum_{i=1}^{3} \left(\mathbf{r}_{f,i}^b \times (\mathbf{R}_{bn}\mathbf{F}_i^n)\right)$$

### 8. `SixDOF_Quaternion` e `Calc_OmegaDot`
- **Função:** Integra as equações de Newton-Euler 6-DoF em quaterniões (`EOM6DOFBodyQuat`) e calcula a **força específica** (medida fisicamente pelo acelerómetro da IMU) e a aceleração angular:

$$\mathbf{a}_{\text{spec}} = \frac{\mathbf{F}_{\text{TVC}} + \mathbf{F}_{\text{aero}} + \mathbf{F}_{\text{ground}}}{m}, \qquad \dot{\boldsymbol{\omega}} = \mathbf{I}^{-1}\big(\mathbf{M}_{\text{tot}} - \boldsymbol{\omega} \times (\mathbf{I}\boldsymbol{\omega})\big)$$
