# HiveMorph — LOOP_STATE

Fonte de checkpoints; critérios completos e ordem definidos na solicitação do loop. `[ ]` pendente | `[~]` em andamento | `[x]` concluído e validado | `[!]` bloqueado.

## Disjuntores

- Estimadores, controladores, espectral, RBF, protocolo e reserva não acessam ground truth da planta ou identidade de atacantes; medições ruidosas e mensagens autenticadas somente.
- Zero heap no hot path C++20; sem apagar/afrouxar testes; `ctest` e `pytest` ao fim de cada item.
- Três tentativas consecutivas no mesmo erro: marcar `[!]`, registrar causa raiz, preservar suíte verde e parar.
- T11 é portão manual: não iniciar T12 na branch do PR #1. A sessão não pode mudar/criar branch; aguardar corte/tag v0.1.0 e uma sessão na branch autorizada pelo ambiente.

## Bloco 1 — Híbrido v0.1

- [x] **T01:** projeção pelo mixer, separação local de falha e LODO sem autovalidação; CTest deve demonstrar exclusão de histórico próprio e não vazamento Z para XY.
- [x] **T02:** grafo, Laplaciano, energia de Dirichlet, divergência, cap de batedor ≤0,35; diagnósticos C ABI/binding, paridade NumPy 1e-8, latência média/p99 e zero heap.
- [x] **T03:** integrar núcleo RMT+RBF, mensagens e lookahead horizontal ao pipeline ativo preservando modos antigos; testes dos campos e de isolamento de verdade.
- [x] **T04:** benchmark pareado nos cinco cenários, baseline/solo/uniforme/híbrido; tabela real, ganhos cisalhamento/rajada, zero transferência negativa Z e falso positivo em avariado, detecção de batedor após confirmação.

## Bloco 2 — Replay offline

- [x] **T05:** schema 1.0 de trace no report, `--no-replay`, 20–25 Hz, grade verdade isolada/RBF, âncoras/espectro/arestas; validar schema e métricas sem NaN/Inf.
- [x] **T06:** WebGL2 offline, JSON seguro, importação local, cena/HUD sincronizados, sem CDN nem alocação de buffer no animation frame; node check e pytest.

## Bloco 3 — Auditoria v0.1

- [x] **T07:** zerar `ruff check .`, auditar código morto/stubs e pytest.
- [x] **T08:** warnings C++ limpos, CTest ASan/UBSan quando suportado, auditoria heap e paridade.
- [x] **T09:** HMAC, anti-replay, tampering e testes instrumentados de fronteira de ground truth.
- [x] **T10:** higiene Git, README/docs, todos comandos CI e demo local; CTest/pytest/ruff verdes.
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
- **T03** (`sim/quad3d_control.py`, `sim/`, `hive/`): ligar RMT+RBF com mensagens autenticadas e modos antigos selecionáveis; feedforward XY limitado em `(p_i + v_i*dt_look, t)` (sem supor velocidade de advecção); testes dos campos e de ausência de ground truth.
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

- **Último item concluído:** T04 — aceito pelo usuário para v0.1 com limitações explícitas; a ausência de ganho de lookahead e transferência negativa residual não foram corrigidas.
- **Próximo item:** T05/T06 em andamento; T03/T04 aceitos pelo usuário com limitações. T11 continua sendo portão manual obrigatório e T12–T30 não foram iniciados nesta branch.
- **Branch:** `arena/9625b9e0-hivemorph` (PR #1). O sandbox pode reconstruir o checkout a partir de `b8c2954`; conferir o trabalho no workspace e a branch remota antes de operações Git. Nenhuma troca/criação de branch permitida nesta sessão.
- **Última validação:** ver entrada de validação final abaixo; CI remoto anterior bloqueado por cobrança, não há evidência de CI remoto verde para o trabalho atual.
- **T02:** `SpatialRbfFilter` combina RBF LODO, segunda momenta/Jacobi, Dirichlet, divergência e decisão/admissão; sem âncoras durante warmup, isolado ≤0,35, confirmação/contradição por vizinho e exclusão de histórico contradito. `hm_hybrid_*` e ctypes expõem diagnósticos. Paridade NumPy atol 1e-8 em caso determinístico e testes de isolamento, suspeita e falta de autoavaliação. Benchmark Release C++ atualização + predição, N=8, T=16, 48 âncoras: média 511,78 µs/p99 677,59 µs; zero `new`/`malloc`/`calloc`/`realloc` detectados no laço instrumentado Linux, não é limite de pior caso ou auditoria exaustiva.
- **Histórico anterior de T03:** schema 5 HMAC de posição medida/resíduo e alegação de falha, projeção C++ do mixer a partir de torque, motores e orientação medidos, receptor por coluna completa e modo `hybrid` com lookahead XY limitado. Testes instrumentam origem das posições, entradas do mixer, amostras autenticadas e consulta de previsão, além de replay e fallback com perda total. Isolamento geral não foi provado; advecção efetiva permanece zero porque residual de aceleração não é velocidade física validada. T03 não estava concluído nessa medição anterior.
- **Histórico anterior de T04:** `scripts.run_mvp_demo --hybrid` produz JSON/Markdown com seis cenários pareados (cinco seeds), mas não há coluna scout/follower nem atacante scout. Resultado: regressão de trajetória saudável 11/20 agentes e regressão de altitude 4/20 em cisalhamento + rotor; inversão sinalizou atacante em 15/15 pares mas honestos em 6/30. As metas de zero regressão/transferência e falso positivo sob ataque não são satisfeitas. Dados e definições estão em `docs/spectral-rbf-field.md` e artefatos ignorados `mvp-demo/`.
- **Limitações observadas:** após mudança abrupta no teste de scout, nó honesto pode ser temporariamente suspeito; nenhuma garantia de zero falso positivo, não transferência negativa ou segurança. Uma âncora de scout com peso baixo ainda pode influenciar outros até contradição, especialmente se repetida. A classificação é heurística; confirmação por um único peer pode ser enganada. Amostras e sensores de simulação simplificados, timestamp de posição e resíduo com defasagem de um passo. Sem benchmark T04 ou ganhos demonstrados.
- **Ação posterior:** identificar advecção somente a partir de medições e avaliação pareada, sem fingir que aceleração é velocidade; construir formação em coluna/atacante batedor e repetir benchmark completo. Nenhum disjuntor de três tentativas consecutivas no mesmo erro foi acionado.
- **Dimensões:** resíduos RBF são aceleração, não velocidade do ar; não usar como vento de proa em T14 sem estimação física validada.

### Handoff histórico de 771e5fc — política mascarada e replay preliminar

- **T03 [!], causa raiz:** força/aceleração observada não identifica velocidade de advecção; escala do kernel permanece zero. O controle Z não aplica RBF, pois ainda falta validação de modo suave/SNR e do impacto de altitude. Histórico Z de proprietário avariado é invalidado antes do LODO, Z atual não é publicado como valor físico e XY permanece; a janela espectral Z reinicia sempre que uma coluna inclui Z inválido. Há teste de independência de Z extremo e caso sem âncoras Z. O gating XY é por eixo, espectral/SNR, deadzone e ativação de dois lotes, com fechamento imediato. A mediana ponderada e persistência de dois lotes reduzem contaminação, mas o primeiro lote suspeito ainda pode entrar e a soma de âncoras capadas não tem limite de influência total.
- **T04 [!], causa raiz:** cenário de coluna com ganho de lookahead e ataque de batedor em formação ainda não existe; não há ganho de cisalhamento neste ensaio e há 6/15 regressões de altitude por agente no ataque invertido. O teste de batedor é apenas unitário; não transforma a matriz parcial em benchmark completo. Tabela pareada atual e metodologia em `docs/spectral-rbf-field.md`; `build/mvp-demo-gated/report.json` é artefato local ignorado. Saudável 0/20 regressões de trajetória e altitude; ataque invertido 15/15 atacantes e 0/30 pares honestos alguma vez suspeitos (amostra pequena).
- **T05/T06 [~]:** observador outbound registra posições medidas, diagnósticos híbridos e posições verdadeiras somente sob `visualization_ground_truth`; rerun verifica métricas idênticas. `--no-replay` desliga a coleta/exportação; HTML WebGL2 offline com importação local, JSON escapado e buffer reutilizado mostra apenas posições XY. Formato explicitamente experimental, **não schema 1.0**: faltam grade real/RBF, âncoras com coordenadas, links autenticados, saúde/setas/erro e HUD completo. Node verifica sintaxe; sem alegar validação visual no browser. Próximo trabalho: concluir campos do trace via observação read-only, testes de schema/métricas e renderização completa; não passar verdade ao estimador.
- **Desempenho local:** C++ masked/robust N=8/T=16, 48 âncoras, 1.000 updates + predict, média 814,165 µs, p99 1.327,5 µs e zero chamadas instrumentadas de alocação; não inclui Python/rede nem comprova limite de pior caso.
- **Prontidão:** T03/T04 não atendem aceite, T05–T10 incompletos e CI remoto segue bloqueado por billing; PR não está pronto para merge/tag. T11 é manual e T12 não foi iniciado. Nenhum reset ou mudança de branch.
- **Validação final desta continuação:** build Release `/tmp/hivemorph-gates`; CTest 7/7, pytest 207/207; `ruff check --select E9,F63,F7,F82 .` passou; `node --check build/replay-check.js` e smoke com/sem `--no-replay` passaram; `git diff --check` passou. Não se trata de `ruff check .` completo, nem de teste visual de navegador, nem de CI remoto.

### Handoff histórico de 0b198be — soft threshold, peeling e dual speed

- **T03 [!] permanece bloqueado:** XY/Z usam soft threshold (`k_xy=1,8`, `k_z=2,5`); o Z agora é experimentalmente aplicado apenas com modo suave acima do limiar, SNR suficiente e hipótese local confiável. A liberação no bulk exige âncora aceita não-capada nos últimos 2 s e variância posterior abaixo da a priori; isso não é prova de confiança bizantina. O mapa veta uma âncora removida no mesmo tick; suspeita e revogação histórica exigem duas rejeições/contradições consecutivas. Peeling para em E_dir baixo, suporte insuficiente ou orçamento da vizinhança, além das salvaguardas de magnitude. Z avariado continua ausente do RBF, XY preservado. Advecção fisicamente identificada continua pendente; não usar verdade no filtro.
- **T04 [!] permanece bloqueado por resultados reais:** benchmark pareado foi repetido, incluindo nova coluna de rajada e rota de batedor isolado, além de cisalhamento com falha heterogênea; o comparador `hive` é agregação homogênea robusta, não modelo RBF uniforme validado. Na coluna, pico médio dos seguidores com horizonte zero/0,2 s após ajuste 0,351887767/0,351973148 m, ou seja, piora de 0,000085381 m e não ganho de lookahead. Saudável passou de 0/20 a 3/20 regressões de trajetória e 1/20 de altitude. Cisalhamento + rotor passou de 0/20 a 7/20 regressões de altitude; ataque invertido teve 0/30 pares honestos alguma vez suspeitos e 15/15 pares do atacante, antes e depois. Em falha heterogênea após ajuste, 13/20 trajetórias e 8/20 altitudes regrediram. Métodos, limitações, rastreabilidade do baseline e tabela completa em `docs/spectral-rbf-field.md`; artefatos locais ignorados em `build/t04-*`.
- **Batedor:** ataque extremo com rota predefinida partindo fora do raio do grafo. Cap observado em 4/5 seeds e nenhuma violação nos snapshots de 25 Hz; em 15/15 pares houve suspeita com grau >0. A quinta seed não comprovou cap antes da aproximação; posições, flags e HMAC de simulação não estabelecem confiança ou segurança de voo.
- **Teste e desempenho:** Release CTest 7/7 e pytest 213/213; paridade NumPy para peeling `atol=1e-8`, testes de parada por energia/orçamento, isolamento, soft e portas rápida/lenta, instrumentação de zero alocação também com peeling ativo. N=8/T=16/48 âncoras, update+predict: antes média 499,932 µs/p99 652,054 µs; depois 533,895 µs/p99 766,462 µs; números locais, não limite temporal. Testes Python e rede não entram. Ruff seleção CI passou; teste visual no browser e CI remoto não verificados para estas alterações.
- **Próxima ação:** investigar dupla contagem local+feedforward e regressão em rajada, calibrar estimativa observável de advecção/velocidade e confiança temporal, validar especialmente casos de batedor sem snapshot e comparação uniforme explícita. Não reduzir gates nem usar truth para melhorar números. T05/T06 continuam parciais; T11 é manual e T12 não foi iniciado.

### Handoff histórico — Caminho A, disjuntor acionado

- **T03/T04 [!] não fechados:** a trava MP em XY e isolamento vertical retornaram 0/20 regressões saudáveis em trajetória/altitude e 0/20 regressões de altitude em cisalhamento + rotor. Kernel consulta `(p+v*dt_look,t)`. Não houve alterações no peeling C++ nem Dual-Speed; 0/30 falsos positivos de pares honestos no insider invertido e também no batedor isolado; atacantes 15/15 ever-suspeitos com vizinho, em amostra pequena.
- **Causa raiz/gate:** em coluna física com bolsão estacionário, horizonte 0/0,2 s produziu pico médio de seguidores 0,257682520/0,257690833 m e RMSE 0,151330917/0,151343681 m: o lookahead não melhora. O critério histórico de zero transferência negativa Z também falha: ataque invertido 8/15 e falhas heterogêneas + cisalhamento 1/20 agentes com aumento de altitude >1e-9 m versus solo, apesar de Z direto desligado. `hive` é agregador homogêneo robusto, não modelo RBF uniforme independente. Batedor cap observado em 4/5 seeds a 25 Hz, sem comprovação na quinta.
- **Disjuntor:** três tentativas sem demonstrar ganho no cenário com evidência física: adição direta e coluna curta sem prova de âncora, mistura suave com coluna de 1,2 m e horizonte 0,2 s, e exploração com horizonte 0,5 s. Não ocultar resultados nem fazer uma quarta tentativa neste turno; a comparação completa, hipóteses e fixtures reprodutíveis estão em `docs/spectral-rbf-field.md` e `build/path-a-*` (ignorados). Os experimentos de 0,7 e 1,2 m são identificados, não misturados.
- **Validação:** Release CTest 7/7, pytest 216/216, Ruff seleção de corretude e comparação do núcleo de peeling com `0b198be` passaram. Paridade NumPy e teste de limites incluídos; zero alocações instrumentadas nos loops C++ testados, inclusive peeling ativo. Latência N=8/T=16/48: média 464,359 µs, p99 493,558 µs; não inclui Python/rede e não é pior caso.
- **Próximo item:** investigar fisicamente a predição espacial e componentes que induzem transferência negativa, com teste pareado sem verdade e sem afrouxar limites; repetir os gates antes de marcar T03/T04 `[x]`. A instrução de avançar T05–T10 era condicional a esses dois fechamentos, portanto não foram avançados neste turno. T11 continua manual; T12 não foi iniciado. CI remoto não foi executado para estas alterações.

### Decisão de aceite v0.1 e retomada

- O usuário aceitou explicitamente T03/T04 como encerrados para v0.1 nos resultados do commit `6f06040`, alterando o escopo de aceite anterior; isso **não** comprova os antigos critérios de ganho de lookahead ou zero transferência negativa Z em todos os cenários. As medidas reais, inclusive piora do horizonte 0,2 s e 8/15 regressões de altitude sob ataque invertido, permanecem em `docs/spectral-rbf-field.md` como limitações e pesquisa v2. Sem promessa de segurança de voo ou bizantina universal.
- A seguir T05–T10 em ordem, sem relaxar testes/disjuntores. T11 permanece portão manual; T12 não iniciou nesta branch. CI remoto da versão `6f06040` falhou antes de iniciar por bloqueio de cobrança.

### T05 — schema de replay

- Schema 1.0 validado; observer reexecuta o cenário e compara todas as métricas, com verdade separada e coleta desligável. Grade RBF/âncoras são da visão LODO do receptor 0; no modo robusto e antes da disponibilidade do filtro podem estar vazias. Dados simulados, chaves públicas, não garantia de segurança. Fixture híbrida requer 300 passos: em 180, a primeira seed ainda não admitia âncoras.
- Release local: CTest 7/7 e pytest 219/219, inclusive demo híbrida, valores finitos, dimensões, redaction de eixos e modo sem replay.

### T06 — viewer offline

- WebGL2 3D com órbita/zoom, reprodução e seleção de quadro, drones/saúde, grade real e RBF/erro, âncoras, mensagens aceitas e HUD. JSON inline escapado e importação local; único buffer WebGL criado fora do render. Erro exibido somente quando os três eixos foram usados; sem dados não há indicação fictícia de erro zero.
- `node --check`, teste de escaping/offline/reuso, pytest 220/220 e CTest 7/7 passaram. Não havia navegador Chromium disponível: visualização em browser/file:// não foi verificada nesta máquina.

### T07 — lint e auditoria estática

- `ruff check .` completo passou, sem suprimir regras; imports ordenados e alterações mecânicas verificadas pela suíte. Auditoria textual de TODO/FIXME/NotImplementedError/stub/mock nos caminhos principais não encontrou ocorrências; componentes históricos vertical, telemetria e benchmarks continuam usados por CLI/testes e documentados. Isso não é prova automática de ausência de todo código morto.
- pytest 220/220, CTest 7/7 e `git diff --check` passaram.

### T08 — C++ warnings e sanitizers

- GCC 12.2 Debug C++20 com `-Wall -Wextra -Wpedantic -fsanitize=address,undefined -fno-omit-frame-pointer`: compilação sem warnings e CTest 7/7 com detecção de leaks, sem relatório sanitizador. Paridade e zero heap permanecem cobertos pelos testes existentes; não é prova de todos os caminhos ou WCET. `pytest` Release 220/220.

### T09 — segurança e fronteiras

- HMAC-SHA256 usa `compare_digest`, agora instrumentado em teste; testes existentes cobrem corrupção byte a byte, CRC recalculado, chaves erradas, sequência/replay, quadros híbridos inválidos e fronteiras de observação/LODO. Mutação do snapshot de verdade, grade, âncoras, drones e links não alterou as métricas do pipeline híbrido. Chaves de demonstração são públicas; proteção de replay em memória não sobrevive a reinício. Não é prova de segurança bizantina ou de voo.
- pytest 221/221 e CTest 7/7 locais.

### T10 — CI local, higiene e documentação

- README atualizado para schema, replay offline, significado de LODO e limites. Builds, caches e demos são ignorados; nenhuma biblioteca/binário ou dataset gerado consta entre arquivos rastreados. `git diff --check` passou.
- Todos os comandos dos dois jobs em `.github/workflows/ci.yml` foram executados localmente (instalação editável, wheel, lint CI, build Release, CTest, pytest, benchmarks, demo e telemetria); passaram. Adicionalmente `ruff check .` passou. CI local não substitui execução remota.

### T11 — portão manual / prontidão real

- T05–T10 concluídos localmente, com ressalva: nenhum navegador Chromium disponível para teste visual real do HTML/file://; sintaxe JS e testes estruturais passaram. O escopo aceito de T03/T04 preserva limitações de lookahead, altitude sob ataque, amostras pequenas e ausência de garantias.
- **PR #1 ainda não está pronto para merge/tag:** CI remoto anterior bloqueado por cobrança; é necessário CI remoto verde e avaliação humana, incluindo inspeção visual do replay em navegador. Não fazer merge, tag ou T12 automaticamente; esta sessão não pode mudar de branch.

### Handoff atual — T11, revisão do portão

- T05–T10 já constam como `[x]`; não existe item `[~]` ou `[ ]` nessa faixa para retomar. T11 continua `[ ]`: é portão manual, não aprovação automática de merge ou tag. T12 não foi iniciado.
- Em nova verificação local da árvore do commit `ff467ad`, CTest 7/7, pytest 221/221, `ruff check .` e `git diff --check` passaram. Sanitizers e comandos de CI constam nos registros T08/T10 acima; o replay ainda carece de inspeção visual em navegador.
- PR #1 aberto, não pronto: no head `ff467ad`, run remoto [47679188424](https://github.com/luizhlessa14/hivemorph/actions/runs/47679188424) falhou antes de iniciar ambos os jobs por bloqueio de cobrança, segundo as anotações do GitHub. É necessário resolver a cobrança, obter checks remotos verdes e realizar revisão humana antes de merge/tag.
- As limitações aceitas em T03/T04 não foram corrigidas nem provam zero regressão geral: lookahead piorou o pico no cenário medido e houve 8/15 regressões de altitude no ataque invertido. Testes de isolamento e zero heap instrumentado não são prova de todos os caminhos.
