# Índice da Documentação de Software (`software/docs/`)

Este repositório separa as **referências formais da equipa** das **especificações vivas de engenharia** e dos **rascunhos preliminares não vinculativos**, para que todos saibam exatamente que documentos são oficiais.

## Hierarquia Documental

| Localização | Nível de Autoridade | Conteúdo |
| :--- | :--- | :--- |
| Raiz [`docs/`](../../docs/) | **Referência Formal / Oficial** | Bibliografia, artigos de projetos externos (FROG, CALLISTO, ME_S2024) e resumos oficiais da equipa. |
| [`software/README.md`](../README.md) | **Arquitetura Oficial de Software & GNC** | Especificação completa da branch `revamp`: referenciais, contratos congelados de *Bus*, arquitetura multi-taxa, física/algoritmos por subsistema e plano de progresso. |
| [`software/docs/working_specs/`](./working_specs/) | **Contratos Técnicos Vivos** | ICD entre GNC e Hardware/CAD (`icd_gnc_cad_hw.md`) e *roadmap* global (`roadmap_andorinha_vtvl.txt`). |
| [`software/docs/preliminary_drafts/`](./preliminary_drafts/) | **Rascunhos Preliminares (Não Vinculativos)** | Estimativas iniciais pessoais, descrições conceptuais, lista preliminar de hardware (`hardware.docx`) e notas exploratórias anteriores. Mantidos apenas para contexto. |

> **Nota sobre `software/cad/`:** O visualizador interativo em HTML em [`software/cad/`](../cad/) é igualmente um apoio conceptual/elétrico preliminar; os ficheiros CAD mecânicos oficiais encontram-se na pasta de topo [`CAD/`](../../CAD/).

## Conteúdo das Pastas

### `working_specs/`
- [`icd_gnc_cad_hw.md`](./working_specs/icd_gnc_cad_hw.md) — Contrato de Interface (ICD) entre GNC e Hardware/CAD (referenciais, parâmetros físicos e ensaios de bancada).
- [`roadmap_andorinha_vtvl.txt`](./working_specs/roadmap_andorinha_vtvl.txt) — *Roadmap* geral por fases do projeto (Fases 0–5).

### `preliminary_drafts/` *(Não Vinculativos)*
- [`resumo_arquitetura_gnc_equipa.md`](./preliminary_drafts/resumo_arquitetura_gnc_equipa.md) — Resumo inicial comparativo de alternativas de GNC, estimação, controlo e firmware.
- [`descricao_projeto_andorinha_vtvl.txt`](./preliminary_drafts/descricao_projeto_andorinha_vtvl.txt) — Descrição conceptual preliminar e dimensionamento aproximado.
- [`hardware.docx`](./preliminary_drafts/hardware.docx) — Levantamento preliminar de componentes e custos *(nota: contém gralha "Matek H473-SLIM V3"; o modelo pretendido é Matek H743-SLIM V3)*.
