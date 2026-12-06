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

## Bloco 5 — HiveMorph v2: V2.2 (UGV solar, handoff CBBA, defesa bizantina)

- [ ] **T17 — Dinâmica UGV e terreno** (`sim/terrain.py`, `sim/ugv.py`, `tests/`): mapa determinístico de elevação/inclinação/obstáculos e dinâmica diferencial ou Ackermann com atrito, limite de inclinação e raio de curva; consumo usa massa total e rampa via `sim/energy.py`. **Aceite:** estabilidade cinemática/dinâmica, obstáculos e inclinação respeitados; maior consumo em aclive e com payload no pytest.
- [ ] **T18 — Busca de clareira solar** (`sim/ugv_solar.py`, `core/include/hivemorph/morphology.hpp`, `tests/`): reposicionar UGV com `SOLAR_GEN` + `CHARGER` usando apenas painel ruidoso e relatos confiáveis, nunca mapa real; mover somente se balanço líquido justificar. **Aceite:** ganho líquido de Wh frente à base estacionária em sombra móvel e teste de zero ground truth no pytest.
- [ ] **T19 — Protocolo tipado e envelopes energéticos** (`hive/protocol.py`, `hive/auth.py`, `tests/`): HMAC/anti-replay retrocompatíveis; `ENV_TELEMETRY`, `ENERGY_STATUS`, `HANDOFF_BID`, `CHARGE_OFFER`, `MAINT_TICKET`; isolar domínios, UGV não funde resíduo de rotor, UAV consome oferta UGV. **Aceite:** compatibilidade v0.1, rejeição de quadros inválidos/replay/domínio e `hmac.compare_digest` preservado.
- [ ] **T20 — CBBA e handoff persistente** (`core/include/hivemorph/cbba.hpp`, `core/src/cbba.cpp`, `core/src/c_api.cpp`, `core/binding.py`, `hive/handoff.py`): alocação distribuída sem heap no tick; lances de reserva por distância, SoC e custo estimado de vento; substituto assume cobertura antes da saída e titular encontra carregador solar viável; fallback determinístico sem comunicação. **Aceite:** CTest de convergência/ausência de conflito, zero heap e latência em µs; paridade C++/Python e cobertura sem buraco acima de limite especificado no pytest.
- [ ] **T21 — Defesa blackhole e DoS energético** (`hive/handoff.py`, `hive/reputation.py`, `tests/`): insiders com HMAC válido que anunciam recarga falsa ou crítica falsa; prova/histórico de entregas, validação cruzada, energia mínima para alternativa, rate-limit e consistência/reputação. **Aceite:** benchmark adversário multi-semente com sobrevivência de honestos e falso positivo próximo de zero em honestos realmente com bateria baixa; relatar denominadores e hipóteses, sem supor defesa universal.
- [ ] **T22 — Missão persistente e portão V2.2** (`scripts/run_v2_2_persistent_mission.py`, `docs/ecosystem-architecture.md`, `docs/plan.md`, `docs/LOOP_STATE.md`): longa duração/múltiplos ciclos, designadores/substitutos/bases UGV com vento não uniforme e sombra móvel; JSON/Markdown de uptime, handoffs, depleções (alvo zero) e resiliência a carregador bizantino. **Aceite:** CTest/sanitizers se disponível, pytest, `ruff check .` e benchmark verdes. Pausa opcional de PR antes de T23.

## Bloco 6 — HiveMorph v2: V2.3 (cargueiros, reparo e resgate)

- [ ] **T23 — Acoplamento e conservação** (`sim/docking.py`, `sim/quad3d_control.py`, `sim/ugv.py`, `tests/`): docking/undocking de payload, baterias e drones em UAV heavy-lift ou UGV mothership, limite de erro de posição/velocidade, travas e atualização de massa/inércia/slots; conservar massa e energia incluindo perdas físicas. **Aceite:** rejeição fora do envelope, atualização imediata de esforço/consumo e conservação de massa total no pytest.
- [ ] **T24 — Pouso seguro e ticket** (`sim/emergency.py`, `hive/maintenance.py`, `tests/`): detectar falha grave por resíduos locais/mixer, sem verdade, selecionar área conhecida livre e pouco inclinada, descer de forma viável e emitir `MAINT_TICKET` autenticado com posição, atuador e SoC estimado. **Aceite:** impacto seguro no cenário especificado, ticket correto e zero ground truth; não presumir controlabilidade em toda perda de rotor.
- [ ] **T25 — Despacho e troca/reintegração** (`hive/maintenance.py`, `sim/repair.py`, `core/`, `tests/`): CBBA despacha UGV, contabiliza tempo e peças, troca bateria/módulo, valida saúde por pre-flight e reintegra sem herdar penalidade indevida; Z-gating removido somente após evidência, sem apagar eventos de segurança. **Aceite:** ciclo de ponta a ponta falha → pouso → despacho → troca → teste → missão com recuperação medida de erro e autonomia.
- [ ] **T26 — Defesa de resgate e portão V2.3** (`scripts/run_v2_3_rescue_benchmark.py`, `tests/`, `docs/ecosystem-architecture.md`, `docs/plan.md`, `docs/LOOP_STATE.md`): falsos `MAINT_TICKET`, sequestro/emboscada mitigados por evidência e quota; benchmark multi-semente de tempo, recuperação e economia de trânsito do mothership. **Aceite:** CTest, pytest, ruff e benchmark verdes, métricas reais documentadas; pausa opcional de PR antes de T27.

## Bloco 7 — HiveMorph v2: V2.4 (híbridos, mapas e replay)

- [ ] **T27 — Híbrido Ar-Terra** (`core/include/hivemorph/morphology.hpp`, `core/src/morphology.cpp`, `sim/hybrid_agent.py`, `tests/`): `GROUND <-> HYBRID_TRANSITION <-> AIR`, atuadores ativos e intertravamento por terreno/obstáculo/bateria; seleção de modo por energia e obstáculos. **Aceite:** CTest/pytest de transições seguras sem saltos, bloqueio por inclinação e economia medida de Wh ante UAV no mesmo percurso.
- [ ] **T28 — Mapa multicamada** (`core/include/hivemorph/multilayer_field.hpp`, `core/src/multilayer_field.cpp`, `core/src/c_api.cpp`, `core/binding.py`, `hive/`): vento 3D, transitabilidade e irradiância sincronizados, RMT/Laplaciano/RBF, âncoras independentes e zero heap; defesa contra envenenamento autenticado. **Aceite:** CTest de latência combinada em µs, zero heap e paridade NumPy 1e-8; pytest de obstáculos identificados por batedores aéreos e relatos falsos de sombra/obstáculo, com limites e falhas relatados.
- [ ] **T29 — Replay WebGL2 v2** (`viz/`, `scripts/run_v2_demo.py`, `tests/`): schema `2.0` offline e retrocompatível `1.0`, terreno/sombra/solar/transitabilidade, UGV/híbridos, SoC, leilão/handoff/resgate e HUD/reputação. **Aceite:** sem URL externa, file://, sem criação de buffers por frame, leitura de ambos schemas, node --check se disponível e pytest verde.
- [ ] **T30 — Auditoria final e portão v2.0.0** (`README.md`, `docs/ecosystem-architecture.md`, `docs/plan.md`, `docs/LOOP_STATE.md`, `.gitignore`): build warnings, ASan/UBSan se disponível, zero heap/ground truth, ruff, demos e docs. **Aceite:** CTest, sanitizers, pytest, ruff, demos v0.1/v2 e WebGL v2 verdes; pausa final e veredito de release apenas se critérios comprovados, com comandos de merge/tag para usuário autorizado.

## Handoff

- **Último item concluído:** T01 (primitiva C++ e testes; conexão ao pipeline é T03).
- **Próximo item:** T02 (em andamento); T17–T30 registrados como pendentes, sujeitos ao portão T11 e às dependências T12–T16.
- **Branch:** `arena/9625b9e0-hivemorph` (PR #1); não iniciar T12 aqui.
- **Estado inicial:** árvore limpa em `d5ca833`. `hm_rbf` já exclui todos anchors do dono antes da mediana de advecção, da matriz e da predição; protótipo sem integração e sem admissão confiável. A projeção C++ de hipótese de rotor único foi adicionada em T01; ainda não é usada pelo pipeline.
- **Última validação:** após exportação de modos em T02, Release CTest 6/6 e pytest 189/189; `git diff --check` limpo. Exercitada atualização legada com biblioteca anterior sem símbolo novo. T01 passou com 5/5 e 182/182. CI remoto anterior bloqueado por cobrança; não presumir CI verde.
- **T01:** projeção limitada a hipótese observável de um rotor, torque e colunas medidos/assumidos; teste ideal de remoção de déficit, preservação XY e ambiguidade; LODO compara campo com/sem múltiplas âncoras próprias, inclusive advecção e variância. Nenhuma garantia de identificação geral; não integrado à fusão até T03.
- **T02 parcial:** adicionados grafo Gaussiano com poda por grau, energia de Dirichlet, divergência e peso limitado de isolados, C ABI e binding, teste NumPy e medição isolada: média 6,98 µs, p99 11,90 µs para N=32 em uma execução Release; 0 chamadas de `operator new` contadas no teste da rotina, não auditoria de `malloc`/todo o pipeline. Falta ligar diagnósticos aos autovetores e decisões do filtro, política de confirmação/contradição e testes adversariais/integrados; T02 continua `[~]`.
- **T02, modos:** `hm_spectral_update_modes` e `SpectralFilter.update_with_modes` retornam autovalores e autovetores do mesmo Jacobi, em layout eixo/modo/nó; paridade NumPy de espectros, projetores e Dirichlet com atol 1e-8. Valores repetidos não possuem base única. Teste C++ usa espectral N=8, T=64 seguido de três diagnósticos dos modos líderes: uma execução Release teve média 20,69 µs e p99 34,87 µs, sem chamadas comuns de `operator new` contadas; não mede todos os modos, RBF, classificador ou pipeline, nem intercepta `malloc`. O método é opcional e não muda a ABI C antiga.
- **Próxima ação:** implementar classificação e admissão efetivas em T02 e medir/testar o caminho conjunto antes de marcar concluído; depois executar T03. Nenhum disjuntor de três tentativas foi acionado.
- **Limitações:** resíduos RBF são aceleração, não velocidade do ar; sem transformação física validada não usar como vento de proa em T14. Há falsos positivos e falha contra conluio documentados no espectral anterior.
