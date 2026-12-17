# Resumo Executivo — Arquitetura GNC & Software (Andorinha VTVL)

**Objetivo deste documento:** Apresentar ao grupo (10 elementos) a estratégia recomendada para o desenvolvimento do sistema de **Guiamento, Navegação e Controlo (GNC)** e do software de bordo do protótipo **Andorinha VTVL**, justificando as escolhas face às restantes alternativas com base no equilíbrio entre **rigor académico, probabilidade de sucesso em voo e tempo disponível**.

---

## 1. O Desafio e o Critério de Decisão

Como não existem imposições técnicas externas para o PIC, a nossa principal restrição é **gerir bem o esforço dos 10 elementos** enquanto as equipas de **Hardware/CAD** e de **Controlo/GNC** trabalham em paralelo.

A configuração mecânica semi-final do protótipo (**1 EDF em gimbal TVC de 2 eixos + 2 aletas internas diferenciais de *roll***) não corresponde a um drone comercial pronto a voar (*plug-and-play*). Assim, precisamos de decidir **onde investir o esforço de engenharia** para maximizar o valor do projeto sem cair em tarefas de alto risco de calendário e baixo retorno prático.

---

## 2. A Estratégia Recomendada: Abordagem Híbrida (Alto Retorno / Baixo Risco)

A proposta separa o **desenvolvimento de engenharia GNC** (onde está o núcleo aeroespacial do PIC) da **infraestrutura de drivers e segurança de baixo nível**:

1. **Núcleo GNC desenvolvido de raiz em MATLAB/Simulink (R2026a):**
   - **Simulador 6-DoF totalmente parametrizado** (dinâmica em quaterniões, gimbal TVC, aletas de *roll*, contra-torque e efeito giroscópico da EDF, vento e contacto das 3 pernas com o solo). Um único ficheiro de parâmetros (`init_andorinha.m`) permite atualizar massa, CG e inércias assim que o CAD/HW evolua.
   - **Estimadores próprios (transparentes e portáveis):** Pré-filtragem (Biquad + Notch para vibração da EDF) + **Filtro de Mahony** (atitude) + **Filtros de Kalman Lineares** (altitude via LiDAR/Barómetro e velocidade horizontal via Optical Flow).
   - **Controlo em dois níveis:** **PID em Cascata** (com normalização pela impulsão $1/T$ e *feedforward* de contra-torque) como base segura para bancada/voo, seguido de **LQI (LQR com ação integral)** para lidar com o acoplamento de pêndulo invertido e giroscópico.
   - **Guidance VTVL:** Máquina de estados em **Stateflow** (com *failsafes* autónomos) + perfil suave de *flare* + lei analítica **ZEM/ZEV** (*Zero-Effort-Miss / Zero-Effort-Velocity*).
2. **Camada de Execução no Veículo via ArduPilot (HAL + Segurança):**
   - Utilizar **ArduPilot** na controladora (ex.: `Matek H743-SLIM V3`) para tratar *out-of-the-box* dos drivers de baixo nível (Dual IMU, DPS310, LiDAR/Optical Flow MTF-01P, DShot600/AM32 com telemetria eRPM, telemetria SiK 433 MHz, Blackbox em microSD e *failsafes*).
   - Integrar o nosso **mixer/controlo específico de TVC + aletas de *roll*** através de **`FRAME_CLASS = 15` (Scripted Matrix em Lua)** ou de um **módulo C++ customizado** (inclusive exportável do Simulink via *Embedded Coder*).
   - Nos primeiros ensaios, o **EKF3 do ArduPilot** atua como rede de segurança a bordo, enquanto os *logs* gravados no microSD servem para **identificar o modelo real** e validar os nossos filtros Mahony/KF em MATLAB com dados reais.

> **Resumo do porquê:** Poupa 2 a 3 meses de depuração de eletrónica/drivers de baixo nível, permite recolher dados reais de bancada logo nos primeiros dias com hardware, garante segurança nos ensaios de voo e concentra o esforço da equipa nos algoritmos aeroespaciais que realmente diferenciam o PIC.

---

## 3. Análise Comparativa das Alternativas

### 3.1. Software de Bordo (Firmware)

| Alternativa | Descrição | Prós | Contras / Riscos | Veredito |
| :--- | :--- | :--- | :--- | :--- |
| **A. Híbrida: Simulink GNC + ArduPilot como HAL (`FRAME_CLASS = 15`)** | ArduPilot trata de drivers, logs, telemetria e segurança; equipa desenvolve o GNC em Simulink e integra mixer/controlo via Lua ou C++. | Drivers e *failsafes* já provados; *logs* reais imediatos na bancada; alto valor académico no GNC; menor risco de calendário. | Curva de aprendizagem inicial do ArduPilot (parâmetros, orientação de eixos e scripting Lua/C++). | **Recomendada (Núcleo)** |
| **B. Firmware de Raiz (*Bare-Metal* STM32 / C++ / Embedded Coder)** | Escrever/gerar todo o código do microcontrolador (SPI, I2C, UART, DShot DMA, MAVLink, microSD, filtros e controlo). | Controlo 100% total sobre *sampling* e *timing*; transparência absoluta; integração direta com *STM32 Blockset*. | Enorme custo em tempo e depuração de baixo nível; risco real de o foguete não chegar a voar dentro do prazo do PIC. | **Não recomendada** *(só se houver vários especialistas STM32 dedicados)* |
| **C. ArduPilot "Padrão" (`SingleCopter`, `FRAME_CLASS = 8`)** | Tentar adaptar apenas parâmetros de um *frame* existente sem código GNC próprio. | Arranque mais rápido no hardware. | Mistura concebida para 4 aletas externas (não 2 eixos gimbal + 2 aletas de *roll*); contributo de controlo/engenharia muito limitado para um PIC. | **Insuficiente** |

---

### 3.2. Estimação de Estado e Filtros de Sensores

| Alternativa | Descrição | Prós | Contras | Veredito |
| :--- | :--- | :--- | :--- | :--- |
| **A. Mahony (Atitude) + KF Linear (Altitude & Horizontal) + EKF3 como referência** | Filtros próprios simples e modulares desenvolvidos em MATLAB/Simulink e validados com dados reais; EKF3 do ArduPilot dá redundância no voo. | Rápido de implementar, fácil de explicar ao júri, robusto, excelente para comparar simulação vs. dados reais da bancada. | Menos integrado matematicamente que um filtro único de 15 estados. | **Recomendada (Núcleo)** |
| **B. ESKF 15-Estados (*Error-State Kalman Filter*) de raiz** | Um único filtro fundindo IMU, LiDAR, Optical Flow e Barómetro (arquitetura tipo PX4/ArduPilot). | Estado da arte em navegação inercial; excelente valor teórico. | Mais demorado de sintonizar (matrizes $Q/R$, observabilidade, rejeição de *outliers*) e difícil de depurar em voo real. | **Extensão Opcional** *(se sobrar tempo)* |
| **C. Filtro Complementar Simples (só IMU)** | Fusão básica giroscópio + acelerómetro sem fusão dinâmica de altitude/deriva. | Trivial de programar. | Insuficiente para *flare* de aterragem (precisa de fusão $a_z$ + LiDAR) e não trava deriva lateral (Optical Flow). | **Descartada** |

---

### 3.3. Algoritmos de Controlo

| Alternativa | Descrição | Prós | Contras | Veredito |
| :--- | :--- | :--- | :--- | :--- |
| **A. PID em Cascata (com normalização $1/T$ e *feedforward* de *roll*)** | Malha externa de ângulo/posição + malha interna de taxas angulares, compensando variação de empuxo. | Padrão da indústria em VTVL; intuitivo de afinar na bancada; robusto a erros de massa/CG. | Trata os eixos de forma maioritariamente desacoplada. | **Obrigatório (1.º Voo)** |
| **B. LQR / LQI (sobre modelo linearizado no *hover*)** | Controlo ótimo multivariável calculado em MATLAB (`lqi`) e executado via $u = -Kx$. | Trata naturalmente pêndulo invertido e acoplamento giroscópico; implementação a bordo trivial; forte impacto académico. | Requer boa identificação da massa/inércias (resolvido com ensaios em bancada). | **Recomendada (Fase 2)** |
| **C. MPC (*Model Predictive Control*)** | Otimização em horizonte deslizante com restrições explícitas ($\pm 5^\circ$ TVC, $T_{\min}/T_{\max}$). | Gestão direta de restrições físicas; ótimo tema de investigação. | Peso computacional e complexidade de implementação em tempo real não compensam para *hover*/descida vertical curta. | **Opcional (Só Simulação)** |
| **D. Controlo Não-Linear (Sliding Mode / Backstepping)** | Leis não-lineares avançadas. | Robustez teórica a grandes ângulos. | *Chattering* em servos (Sliding Mode) ou dependência forte do modelo exato; mais arriscado de afinar no campo. | **Descartada** |

---

### 3.4. Guiamento (*Guidance*) de Aterragem

| Alternativa | Descrição | Prós | Contras | Veredito |
| :--- | :--- | :--- | :--- | :--- |
| **A. Máquina de Estados (Stateflow) + Perfil Suave de *Flare*** | Sequência segura (`TAKEOFF` $\to$ `HOVER` $\to$ `DESCENT` $\to$ `FLARE` $\to$ `TOUCHDOWN` + `ABORT`) com velocidade vertical $v_z(h)$ suave. | Extremamente previsível, seguro e fácil de afinar nos primeiros ensaios. | Não otimiza trajetória lateral + vertical em conjunto. | **Obrigatório (Baseline)** |
| **B. ZEM/ZEV (*Zero-Effort-Miss / Zero-Effort-Velocity*)** | Lei analítica clássica de aterragem propulsiva (forma fechada em ~15 linhas de código). | Custo computacional mínimo; leva posição e velocidade a zero no toque; grande prestígio aeroespacial. | Sensível à escolha do tempo restante $t_{go}$ (facilmente parametrizável). | **Recomendada (Fase 2)** |
| **C. Otimização Convexa Online (*Successive Convexification / G-FOLD*)** | Cálculo iterativo de trajetória ótima de combustível em tempo real. | Padrão em foguetes orbitais de grande porte (massa variável). | *Overkill* para EDF elétrica de massa constante em voos de 5–15 m; consome demasiado tempo de desenvolvimento. | **Descartada** |

---

## 4. Organização Paralela Sugerida (Equipa de 10 Elementos)

Para que nenhuma sub-equipa fique parada à espera da outra, propõe-se um **Contrato de Interface (ICD)** simples (`init_andorinha.m` + tabela de parâmetros partilhada) entre duas frentes de ~5 elementos:

- **Sub-Equipa Hardware & CAD (~5 elementos):**
  - CAD estrutural, mecanismo TVC 2 eixos, aletas de *roll* e trem de aterragem.
  - Integração elétrica (cablagem anti-EMI, UBEC isolado, EDF/ESC, sensores) e montagem de bancada de ensaios (empuxo, 2-DoF e cabo de retenção *tether*).
- **Sub-Equipa GNC & Software (~5 elementos):**
  - *Frente 1:* Modelo 6-DoF em Simulink + Identificação de sistema na bancada.
  - *Frente 2:* *Sampling*, pré-filtros (Biquad/Notch) e estimadores (Mahony + KF).
  - *Frente 3:* Controlo (PID Cascata + LQI) e análise de robustez (*Monte Carlo*).
  - *Frente 4:* *Guidance* (Stateflow + *Flare*/ZEM-ZEV) + Integração ArduPilot/Lua e Estação de Solo (GCS).

---

## 5. Normas de Estética, Legibilidade e Manutenção no Simulink

Para manter os modelos compreensíveis por todos os 10 elementos do grupo (e por futuros agentes de apoio), qualquer adição ao [andorinha_6dof.slx](file:///C:/Users/jpaps/Desktop/PIC/gnc_sim/models/andorinha_6dof.slx) deve respeitar:

- **Blocos nativos prioritários:** utilizar blocos nativos do Simulink e do *Aerospace Blockset* sempre que possível, recorrendo a blocos com código apenas para funções básicas ou estritamente necessárias.
- **Traços retos e alinhamento porta-a-porta:** manter fluxo claro da esquerda para a direita, divisões/áreas alinhadas e curvas mínimas.
- **Zero sobreposições e zero cabos a voltar atrás:** usar etiquetas `Goto`/`From` coloridas para realimentações, somadores retangulares para $\ge 3$ entradas, espaçamento generoso entre blocos/etiquetas e `ShowName="off"` em blocos triviais (`Sum`, `Mux`, `Demux`, `Goto`/`From`, `Terminator`).
- **Nomes curtos e sinais identificados:** evitar nomes excessivamente complicados, nomeando os sinais onde ajuda a leitura.
- **Preservação do layout e validação:** editar o `.slx` de forma incremental (sem sobrescrever o trabalho estético existente), inspecionar visualmente os subsistemas modificados e correr `runtests("test_andorinha.m")` (garantindo 0 linhas/portas desligadas e mantendo a animação 3D desligada nos testes).

---

## 6. Próximos Passos Imediatos (Após Aprovação do Grupo)

1. **Validar em grupo** a opção híbrida (Simulink GNC + ArduPilot como HAL) e a divisão de frentes.
2. **Fechar a 1.ª versão do ICD** (convenção de eixos e estimativas iniciais de massa, CG, $L_{TVC}$ e inércias).
3. **Construir o simulador 6-DoF em MATLAB/Simulink** com PID em cascata, modelos de sensores e filtros baseline, antes mesmo da chegada do hardware.
4. **Mal chegue o hardware:** montar ArduPilot na controladora para recolher dados reais na bancada (curva de empuxo, vibração da EDF, ruído da IMU/MTF-01P) e atualizar imediatamente o simulador.
