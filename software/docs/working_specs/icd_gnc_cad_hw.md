# ICD — Contrato de Interface GNC <-> Hardware / CAD (Andorinha VTVL)

Este documento define a **interface técnica oficial** entre a sub-equipa de **Controlo/GNC** e a sub-equipa de **Hardware/CAD**. Todos os valores abaixo estão centralizados em [`gnc_sim/data/params_vehicle.m`](../../gnc_sim/data/params_vehicle.m) (carregado por `init_andorinha.m`).

Sempre que o CAD ou os ensaios em bancada atualizarem algum parâmetro, basta atualizar a tabela abaixo e o ficheiro `params_vehicle.m` — **todo o simulador 6-DoF e os controladores adaptam-se automaticamente**.

---

## 1. Convenção de Referenciais (Acordo Obrigatório)

Para evitar singularidades (*gimbal lock*) no voo vertical e manter compatibilidade direta com o ArduPilot:

- **Referencial Inercial (NED — *North-East-Down*):**
  - $+X_n$: Norte | $+Y_n$: Este | $+Z_n$: Para baixo (altitude positiva $h = -z_n$).
- **Referencial do Corpo (*Body Frame*, origem no CG):**
  - $+Z_b$: Ao longo do eixo longitudinal do foguete, **apontando para o bocal** (para baixo em *hover*).
  - $+X_b$: Eixo transversal 1 (alinhado com $+X_n$ quando o foguete está na vertical com $\psi = 0$).
  - $+Y_b$: Eixo transversal 2 (regra da mão direita: $\hat{\mathbf{x}}_b \times \hat{\mathbf{y}}_b = \hat{\mathbf{z}}_b$).

| Eixo do Corpo | Ângulo / Taxa | Atuador Responsável | Convenção Positiva |
| :--- | :--- | :--- | :--- |
| **$X_b$** (transversal 1) | $\phi,\; \omega_x$ | Gimbal TVC — Servo 1 ($\delta_x$) | $\delta_x > 0 \implies$ bocal aponta para $+Y_b$ (força de reação $F_y < 0$ em $-Y_b$) $\implies M_x > 0$, inclina nariz $+Y_b$ e acelera $+Y_n$ |
| **$Y_b$** (transversal 2) | $\theta,\; \omega_y$ | Gimbal TVC — Servo 2 ($\delta_y$) | $\delta_y > 0 \implies$ bocal aponta para $-X_b$ (força de reação $F_x > 0$ em $+X_b$) $\implies M_y > 0$, inclina nariz $-X_b$ e acelera $-X_n$ |
| **$Z_b$** (longitudinal) | $\psi,\; \omega_z$ (*Roll Axial*) | 2 Aletas Internas ($\delta_r$) | $\delta_r > 0 \implies M_z > 0$ (contraria contra-torque da EDF) |

> **Nota para a equipa de Hardware:** No ArduPilot (convenção multicóptero Z-down), o nosso *Roll Axial* do foguete ($\psi$ em torno de $Z_b$) corresponde ao eixo **Yaw** da controladora de voo!

---

## 2. Parâmetros a Fornecer / Atualizar pela Equipa de CAD & Hardware

| Símbolo (`params_vehicle.m`) | Descrição | Valor Preliminar Atual | Origem / Maturidade | Ação Necessária (CAD / Bancada) |
| :--- | :--- | :--- | :--- | :--- |
| `mass` | Massa total à descolagem | `1.20 kg` (teto `1.30 kg`) | Estimativa modelo 3D | Atualizar com pesagem real + CAD |
| `yCG` | Altura do CG medida a partir do solo | `0.431 m` (bat. a 710 mm) | Estimativa modelo 3D | Exportar do CAD + medir equilíbrio |
| `cgOffsetXY` | Excentricidade lateral do CG `[x; y]` | `[0.000; 0.000] m` | Assumido centrado | Reportar desvio real no CAD (crítico se $> 3\text{ mm}$) |
| `inertia` | Tensor de inércia no CG `diag([Ixx, Iyy, Izz])` | `[0.072, 0.072, 0.0050] kg·m²` | Estimativa analítica | **Exportar diretamente do CAD** no referencial do corpo |
| `yTVC` | Altura do pivô do gimbal TVC ao solo | `0.240 m` | Modelo 3D (semi-final) | Confirmar no CAD final ($L_{TVC} = y_{CG} - y_{TVC}$) |
| `tvcLimitNom` / `tvcLimitMech` | Limite nominal / mecânico TVC (`deg2rad`) | `±5.0 deg` (mec. `±10.0 deg`) | Semi-final | Confirmar sem interferência mecânica com a estrutura |
| `rollVaneLimit` | Limite de deflexão das aletas de *roll* (`deg2rad`) | `±20.0 deg` | Semi-final | Confirmar curso livre sem choque no bocal |
| `thrustMax` | Impulsão máxima instalada (22.8 V nom. 6S, $\eta=0{,}85$) | `18.0 N` (~21.7 N @ 25 V) | Catálogo × 0.85 × $(22.8/25)^2$ | **Medir na Bancada 1** (célula de carga vs. PWM e $V_{\text{bat}}$) |
| `vbatCapAh` / `vbatInternalR` / `vbatCurrentMax` / `vbatThrustExp` | Bateria 6S LiPo (capacidade, $R_{\text{int}}$, corrente máx., expoente $p_v$) | `1.5 Ah` / `0.04 Ω` / `85 A` / `2.0` | Estimativa 6S 1500 mAh | **Medir na Bancada 1** (queda de tensão em carga, corrente ESC e $T(V_{\text{bat}})$) |
| `edfTau` | Constante de tempo do conjunto EDF + ESC | `0.10 s` | Estimativa típica 70mm | **Medir na Bancada 1** (resposta ao degrau) |
| `edfTorqueCoeff` ($k_Q$) | Contra-torque residual líquido da EDF / empuxo | `0.0018 N·m/N` | Estimativa (com estator) | **Medir na Bancada 1** (crítico para dimensionar aletas!) |
| `rollVaneCoeff` ($k_{\text{vane}}$) | Eficácia de binário das 2 aletas / (empuxo·rad) | `0.012 N·m/(N·rad)` | Estimativa aerodinâmica | **Medir na Bancada 1 / 2** (garantir margem $\ge 2\times k_Q$) |
| `rollVaneDrag0` / `rollVaneDrag2` | Perda de impulsão das aletas ($k_{D0} + k_{D2}\sin^2\delta_r$) | `0.0` / `0.35` (`-`) | Estimativa aerodinâmica | **Medir na Bancada 1** (impulsão vs. $\delta_r$; evitar duplicar $\eta=0{,}85$) |
| `airDensityRef` ($\rho_0$) | Massa volúmica de referência ISA para escala $\rho/\rho_0$ | `1.225 kg/m³` | Atmosfera padrão ISA | Registar temperatura/pressão local nos ensaios de bancada e voo |
| `rotorInertia` / `rotorMaxOmega` | Inércia polar e RPM máx. do rotor EDF | `1.2e-5 kg·m²` / `3800 rad/s` | Estimativa 70mm 12-pás | Confirmar massa do rotor + eRPM DShot na bancada |
| `servoWn` / `servoRateLimit` | Frequência natural e velocidade dos servos | `35 rad/s` / `600 deg/s` | Catálogo ES09MD @ 6V | Verificar sob carga com redução 4:1 |
| `footRadius` / `legAnglesDeg` | Raio da base de apoio e ângulos das 3 pernas | `0.235 m` / `[30, 150, 270]°` | Modelo 3D | Confirmar no CAD final (setor livre a $90^\circ$ p/ MTF-01P) |
| `mtfLeverArmBody` | Posição do sensor MTF-01P relativa ao CG | `[0.000, 0.082, 0.081] m` | Modelo 3D | Confirmar no CAD final (usado no Passo 3 — Filtros) |

---

## 3. Fluxo de Atualização

1. **Equipa CAD/HW** atualiza a tabela acima (ou envia valores de massa/inércia/bancada).
2. **Equipa GNC** atualiza `gnc_sim/data/params_vehicle.m` e corre `gnc_sim/scenarios/run_flight_test.m`.
3. Se algum limite for violado (ex.: saturação do TVC ou margem insuficiente nas aletas de *roll*), a equipa GNC devolve imediatamente o requisito numérico à equipa CAD/HW.
