# HiveMorph — LOOP_STATE

Fonte de checkpoints; critérios completos e ordem definidos na solicitação do loop. `[ ]` pendente | `[~]` em andamento | `[x]` concluído e validado | `[!]` bloqueado.

## Disjuntores

- Estimadores, controladores, espectral, RBF, protocolo e reserva não acessam ground truth da planta ou identidade de atacantes; medições ruidosas e mensagens autenticadas somente.
- Zero heap no hot path C++20; sem apagar/afrouxar testes; `ctest` e `pytest` ao fim de cada item.
- Três tentativas consecutivas no mesmo erro: marcar `[!]`, registrar causa raiz, preservar suíte verde e parar.
- T11 é portão manual: não iniciar T12 na branch do PR #1. A sessão não pode mudar/criar branch; aguardar corte/tag v0.1.0 e uma sessão na branch autorizada pelo ambiente.

## Bloco 1 — Híbrido v0.1

- [x] **T01:** projeção pelo mixer, separação local de falha e LODO sem autovalidação; CTest deve demonstrar exclusão de histórico próprio e não vazamento Z para XY.
- [~] **T02:** grafo, Laplaciano, energia de Dirichlet, divergência, cap de batedor ≤0,35; diagnósticos C ABI/binding, paridade NumPy 1e-8, latência média/p99 e zero heap.
- [ ] **T03:** integrar núcleo RMT+RBF, mensagens e lookahead horizontal ao pipeline ativo preservando modos antigos; testes dos campos e de isolamento de verdade.
- [ ] **T04:** benchmark pareado nos cinco cenários, baseline/solo/uniforme/híbrido; tabela real, ganhos cisalhamento/rajada, zero transferência negativa Z e falso positivo em avariado, detecção de batedor após confirmação.

## Bloco 2 — Replay offline

- [ ] **T05:** schema 1.0 de trace no report, `--no-replay`, 20–25 Hz, grade verdade isolada/RBF, âncoras/espectro/arestas; validar schema e métricas sem NaN/Inf.
- [ ] **T06:** WebGL2 offline, JSON seguro, importação local, cena/HUD sincronizados, sem CDN nem alocação de buffer no animation frame; node check e pytest.

## Bloco 3 — Auditoria v0.1

- [ ] **T07:** zerar `ruff check .`, auditar código morto/stubs e pytest.
- [ ] **T08:** warnings C++ limpos, CTest ASan/UBSan quando suportado, auditoria heap e paridade.
- [ ] **T09:** HMAC, anti-replay, tampering e testes instrumentados de fronteira de ground truth.
- [ ] **T10:** higiene Git, README/docs, todos comandos CI e demo local; CTest/pytest/ruff verdes.
- [ ] **T11:** relatório verdadeiro de prontidão do PR #1; parar para merge manual, tag v0.1.0 e branch de v2. Não declarar pronto sem todos os gates e CI remoto verdes.

## Bloco 4 — V2.1, após portão manual

- [ ] **T12:** `MorphologyDescriptor` C++/C ABI/Python, presets, validação e compatibilidade v0.1.
- [ ] **T13:** bateria e descarga com massa, falha, tensão e sensores; testes de autonomia e consumo.
- [ ] **T14:** reserva C++ com observações e predição de vento fisicamente válida, histerese, monotonicidade, paridade e zero truth/heap.
- [ ] **T15:** campo e geração solar, sombras, MPPT, derating e balanço de SoC.
- [ ] **T16:** benchmark V2.1 pareado, relatório real, suites/sanitizers/ruff/demo.

## Detalhes de execução e critérios por item

- **T01** (`core/include/hivemorph/`, `core/src/`, `core/tests/`): projeção de resíduo força/torque nas colunas do mixer antes de fusão futura; LODO `w_hat_{-i}(p_i,t)` e variância excluem todas as âncoras de `owner == i`, inclusive da advecção, por Cholesky ponderado. CTest cobre nó persistente sem autovalidação e déficit Z sem inovação XY. A conexão ativa é T03.
- **T02** (`core/`, `c_api.h`, `c_api.cpp`, `binding.py`): grafo `K_ij`, `L_sym`, `E_dir(v_k)`, `delta_i`, grau mínimo e `gamma_max_scout <= 0.35`; incorporar ao classificador, expor diagnósticos pela ABI/binding. CTest/pytest, paridade NumPy atol ≤1e-8, média/p99 em µs e zero heap no caminho completo.
- **T03** (`sim/quad3d_control.py`, `sim/`, `hive/`): ligar RMT+RBF com mensagens autenticadas e modos antigos selecionáveis; feedforward XY limitado em `(p_i + v_i*dt_look, t + dt_look)`; testes dos campos e de ausência de ground truth.
- **T04** (`scripts/run_mvp_demo.py`, `docs/spectral-rbf-field.md`): comparar baseline, solo, uniforme e híbrido em saudável, cisalhamento/vórtice, corredor de rajada em coluna, vento não uniforme com falha heterogênea, e ataque autenticado central e batedor isolado. Relatar tabela real multi-semente; ganhos em cisalhamento/rajada, zero transferência negativa Z, zero falso positivo em drone avariado e detecção do batedor após confirmação de outro drone são gates, não alegações presumidas.
- **T05** (`scripts/run_mvp_demo.py`, `viz/`): `replay_schema_version: "1.0"`, `--no-replay`, amostragem 20–25 Hz, drones, grade esparsa real/RBF, âncoras, lambda/limiar/N_eff/E_dir/regime e arestas HMAC; verdade apenas em `visualization_ground_truth`. Schema sem NaN/Inf e métricas originais preservadas.
- **T06** (`viz/replay_template.html` ou `viz/export_html.py`, demo): WebGL2 sem CDN, JSON embutido compatível com file:// e importação local, drones/saúde, setas real/RBF/erro, âncoras e links, câmera e HUD; proibir URL externa em scripts/links, escapar `</script>`, não criar buffers WebGL em animation frame; node --check e pytest.
- **T07** (todos Python): zerar `ruff check .`, remover ou documentar histórico morto/órfão e eliminar stub/mock no caminho principal; pytest integral.
- **T08** (`core/`, CMake): `-Wall -Wextra -Wpedantic` sem warnings acionáveis, CTest ASan/UBSan se suportado, verificar alocações, vazamentos/UB e paridade.
- **T09** (`hive/auth.py`, `hive/protocol.py`, `sim/`, `tests/`): verificar compare_digest, replay/tampering, quadros inválidos e isolamento instrumentado de verdade; testes de segurança verdes.
- **T10** (`.gitignore`, README/docs, workflows): ignorar builds e artefatos pesados, sincronizar métricas reais e executar literalmente comandos de CI, CTest/pytest/ruff/demo; árvore sem lixo.
- **T11** (`docs/LOOP_STATE.md`): consolidar prontidão real do PR #1 e pausar para merge, tag v0.1.0 e branch `feat/hivemorph-v2`; T12 só após confirmação por uma sessão autorizada naquela branch a partir da tag. Não reivindicar CI verde se estiver bloqueado.
- **T12** (`core/include/hivemorph/morphology.hpp`, `core/src/morphology.cpp`, C ABI/binding): descritor fixo versionado e `hm_morphology_validate`, presets DESIGNATOR_UAV, CARGO_UAV, SOLAR_UGV, REPAIR_UGV, HYBRID_ADAPTER; CTest de limites/nulos/NaN/payload e paridade sem quebra da ABI v0.1.
- **T13** (`sim/energy.py`, controle opcional, `tests/`): consumo rotor `T_m^(3/2)/eta_m`, parasita/aviônica, `V_oc(SoC)`, `V_term = V_oc - I*R_int(SoH)`, Coulomb, depleção e sensores ruidosos; testes de massa +30%, vento de proa e maior consumo/queda de tensão em degradação.
- **T14** (morfologia C++/ABI/binding): custo de retorno por K segmentos com medições ruidosas, saúde estimada e vento estimado validado; `estimated_remaining_wh`, `estimated_return_cost_wh`, `return_margin_wh`, `needs_handoff` com histerese; monotonicidade massa/proa/saúde, latência, paridade 1e-8 e zero heap/ground truth. Aceleração RBF existente não é velocidade do ar; resolver esta lacuna dimensional antes do uso físico.
- **T15** (`sim/solar.py`, `tests/`): irradiância determinística em posição/tempo/hora, noite/sombra, incidência, MPPT/derating e saturação SoC; testar ganho em clareira, estagnação/descarga em sombra e noite zero.
- **T16** (`scripts/run_v2_1_energy_benchmark.py`, docs): quatro cenários multi-semente: hover nominal, +30% massa, rotor degradado + vento não uniforme com reserva ingênua vs RBF, solar clareira/sombra; exportar JSON/Markdown, comprovar melhoria de retorno seguro e executar sanitizers se disponíveis, CTest, pytest, ruff e demo v0.1.

## Handoff

- **Último item concluído:** T01 (primitiva C++ e testes; conexão ao pipeline é T03).
- **Próximo item:** T02 (em andamento).
- **Branch:** `arena/9625b9e0-hivemorph` (PR #1); não iniciar T12 aqui.
- **Estado inicial:** árvore limpa em `d5ca833`. `hm_rbf` já exclui todos anchors do dono antes da mediana de advecção, da matriz e da predição; protótipo sem integração e sem admissão confiável. A projeção C++ de hipótese de rotor único foi adicionada em T01; ainda não é usada pelo pipeline.
- **Última validação:** após progresso parcial T02, Release CTest 6/6 e pytest 186/186; `git diff --check` limpo. T01 passou com 5/5 e 182/182. CI remoto anterior bloqueado por cobrança; não presumir CI verde.
- **T01:** projeção limitada a hipótese observável de um rotor, torque e colunas medidos/assumidos; teste ideal de remoção de déficit, preservação XY e ambiguidade; LODO compara campo com/sem múltiplas âncoras próprias, inclusive advecção e variância. Nenhuma garantia de identificação geral; não integrado à fusão até T03.
- **T02 parcial:** adicionados grafo Gaussiano com poda por grau, energia de Dirichlet, divergência e peso limitado de isolados, C ABI e binding, teste NumPy e medição isolada: média 6,98 µs, p99 11,90 µs para N=32 em uma execução Release; 0 chamadas de `operator new` contadas no teste da rotina, não auditoria de `malloc`/todo o pipeline. Falta ligar diagnósticos aos autovetores e decisões do filtro, política de confirmação/contradição e testes adversariais/integrados; T02 continua `[~]`.
- **Próxima ação:** implementar classificação e admissão efetivas em T02 e medir/testar o caminho conjunto antes de marcar concluído; depois executar T03. Nenhum disjuntor de três tentativas foi acionado.
- **Limitações:** resíduos RBF são aceleração, não velocidade do ar; sem transformação física validada não usar como vento de proa em T14. Há falsos positivos e falha contra conluio documentados no espectral anterior.
