# Modelos Simulink Modulares (`gnc_sim/models/`)

## Resumo do *Harness* Principal (`andorinha_sim_top.slx`)

**Função:** Integra em malha fechada os modelos referenciados do ambiente (`environment.slx`), da planta física modular do veículo (`vehicle_plant.slx`), dos sensores (`sensors_suite.slx`) e do software de bordo (`fsw_gnc.slx`), adicionando o atraso explícito de computação da controladora (`FSW_Loop_Delay`) e a visualização/telemetria desacoplada (`Viz_and_Logging`).

| Direção | Porta / Sinal | Tipo | Descrição |
| :--- | :--- | :--- | :--- |
| **Input** | `mission_cmd` | `Bus: MissionCmdBus` | Comandos do operador/GCS e referências externas (`ExternalInput = refInput`) |
| **Output** | `out_plant` | `Bus: PlantStateBus` | Estado físico verdadeiro 6-DoF, atuadores, forças nas pernas e vento |
| **Output** | `out_nav` | `Bus: NavStateBus` | Estado estimado pelo software de bordo |
| **Output** | `out_guid` | `Bus: GuidanceCmdBus` | Modo de voo, *arming* e *setpoints* de guiamento |
| **Output** | `out_act` | `Bus: ActuatorCmdBus` | Comandos finais aplicados aos atuadores |

---

## Arquitetura Multi-Taxa e Atraso de Malha

O integrador global utiliza passo fixo `ode4` a **2000 Hz** (`SimCfg.Ts_sim = 0.0005 s`), divisor inteiro exato de todas as taxas discretas do software de bordo:
- **2000 Hz** ($1\times$): Física contínua (`environment.slx` e `vehicle_plant.slx`).
- **400 Hz** ($5\times$): Malha rápida do `fsw_gnc.slx` e transporte de `SensorBus`.
- **100 Hz** ($20\times$): LiDAR/Optical Flow, ESC e malhas externas de posição/velocidade.
- **50 Hz** ($40\times$): Barómetro e *Guidance*.

À saída de `FSW_GNC`, o bloco `FSW_Loop_Delay` (`Unit Delay` a $T_{s,\text{fast}} = 2{,}5\text{ ms}$, inicializado a zero/desarmado) modela o atraso de 1 ciclo do microcontrolador:

$$\mathbf{u}_{\text{plant}}[k] = \mathbf{u}_{\text{FSW}}[k - 1]$$

---

## Subsistema Interno: `Viz_and_Logging` (`Orientacao_Vertical` + `Animacao_3D_6DoF`)

**Função:** Converte a orientação do foguete (eixo $+Z_b$ para baixo) para a convenção visual de avião/nariz para cima do bloco `6DoF Animation` do Aerospace Blockset, alimentando a janela 3D e os *Scopes* de diagnóstico (sem qualquer realimentação para a física ou FSW).

A rotação de correção visual em `Orientacao_Vertical` aplica $\mathbf{R}_y(-90^\circ)$ sobre a matriz de rotação $\mathbf{R}_{bn}$:

$$\mathbf{R}_{\text{3D}} = \begin{bmatrix} 0 & 0 & -1 \\ 0 & 1 & 0 \\ 1 & 0 & 0 \end{bmatrix} \mathbf{R}_{bn}(\psi, \theta, \phi)$$

---

## Convenções Globais de Referenciais

- **Referencial Inercial NED ($\mathcal{F}_n$):** $+X_n$ Norte, $+Y_n$ Este, $+Z_n$ para baixo. O plano físico do solo está em $z_n = 0$; em repouso vertical, o CG encontra-se em $z_{n,0} = -y_{\text{CG}}$.
- **Referencial do Corpo ($\mathcal{F}_b$, origem no CG):** $+Z_b$ aponta para o bocal (para baixo em *hover*); $+X_b$ e $+Y_b$ formam um triedro direito ($\hat{\mathbf{x}}_b \times \hat{\mathbf{y}}_b = \hat{\mathbf{z}}_b$).
- **Altitude:** $h_{\text{CG}} = -z_n$ e altura dos pés acima do solo $h_{\text{AGL}} = -z_n - y_{\text{CG}}$.

---

## Subpastas de Subsistemas

- [`env/README.md`](./env/README.md) — `environment.slx` (Vento, Rajadas, Turbulência e Massa Volúmica do Ar $\to$ `EnvBus`).
- [`plant/README.md`](./plant/README.md) — `vehicle_plant.slx` (`actuators_propulsion.slx`, `aerodynamics.slx`, `landing_gear.slx`, `rigid_body_6dof.slx` e biblioteca `plant_components_lib.slx`).
- [`sensors/README.md`](./sensors/README.md) — `sensors_suite.slx` (`sensor_imu.slx`, `sensor_mtf01p.slx`, `sensor_baro.slx`, `sensor_esc_telemetry.slx`).
- [`fsw/README.md`](./fsw/README.md) — `fsw_gnc.slx`, `navigation.slx`, `guidance.slx`, `control.slx` e `mixer_tvc_roll.slx`.
