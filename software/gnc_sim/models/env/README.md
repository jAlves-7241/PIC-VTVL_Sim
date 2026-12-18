# Ambiente Externo (`models/env/`)

## Resumo (`environment.slx`)

**Função:** Modela o ambiente atmosférico externo de forma completamente independente do veículo (integrador `ode4` a **2000 Hz**, `SimCfg.Ts_sim = 0.0005 s`), gerando o vetor de vento ambiente e a massa volúmica do ar através de `EnvBus`.

| Direção | Porta | Tipo | Conteúdo |
| :--- | :--- | :--- | :--- |
| **Output** | `env` | `Bus: EnvBus` | `wind_ned` ($3\times 1$, m/s em NED), `air_density` ($1\times 1$, kg/m³) |

---

## Subsistemas Internos e Equações

### 1. `Vento`
- **Parâmetros:** `E.windBaseNed`, `E.gustStart`, `E.gustEnd`, `E.gustTau`, `E.gustVecNed`, `E.windTurbStart`, `E.windTurbStd`, `E.windTurbTs`, `E.windTurbSeed` ([`params_env.m`](../../data/params_env.m)).
- **Equação:**

$$\mathbf{v}_{\text{wind}}(t) = \mathbf{v}_{\text{base}} + \mathbf{v}_{\text{gust}}\,\mathcal{L}^{-1}\!\left\{\frac{1}{\tau_{\text{gust}} s + 1}\right\} * \mathbf{1}_{[t_{\text{in}},\, t_{\text{fim}}]}(t) + \mathbf{1}_{[t_{\text{turb}},\,\infty)}(t)\,\big(\boldsymbol{\sigma}_{\text{turb}} \odot \mathbf{w}(t)\big)$$

### 2. `Air_Density`
- Fornece a massa volúmica local do ar $\rho = E.\text{airDensity}$ ($1{,}225\text{ kg/m}^3$ ISA), consumida dinamicamente por [`aerodynamics.slx`](../plant/aerodynamics.slx) no cálculo do arrasto quadrático.
