# Spatial RMT/RBF — experimental, incomplete pipeline

**Status:** research only, not flight-ready. The opt-in `hybrid` mode now
connects authenticated measured positions and residuals to a bounded C++
spatial-RMT/RBF core and limited lookahead corrections. The
single-rotor C++ projection receives the nominal residual, local measured torque
and measured motor/attitude-derived columns before serialization, avoiding the
Python estimator's separate rotor correction being applied twice. Tests check
selected sensor, message and prediction boundaries, but cannot prove complete
absence of ground-truth leakage for all paths. Negative-transfer and adversarial
acceptance are not established.

The simulator can select `uniform`, `shear`, `gust`, or `vortex` using
`--environment`. It samples force per vehicle at its plant position, not as an
observation given to a hive node. The model's center and advection are plant
truth. The optional experimental column and isolated-scout routes are described
below; they do not prove that every stochastic gust reaches the scout first. The
uniform default is unchanged. Nonuniform configured force is a baseline, not
the actual field at each location; the result therefore reports
`applied_event_wind_force_n` as null for nonuniform fields.

## Prototype RBF equations and constraints

Inputs must be caller-vetted measured positions and residual accelerations; no
trust decisions are made by this class. Anchors have owner index, timestamp,
position, acceleration residual, and confidence gamma. Up to 48 are stored;
oldest is evicted at capacity and expired anchors are pruned on insertion.
LODO prediction removes all anchors of the querying owner before both velocity
estimation and covariance construction. At query time, future, expired and
out-of-range anchors are excluded.

For retained anchors, `v = clamp(median(residual) * advection_scale_s, ±10 m/s)`
componentwise. This is a **heuristic unit conversion** from acceleration to
velocity, not physical wind speed: the default scale is zero, and no calibration
has been validated. `k(i,j) = s² exp(-||p_i-p_j-v(t_i-t_j)||²/(2 l_s²)
-(t_i-t_j)²/(2 l_t²))`. Per axis the covariance diagonal adds
`sigma_axis² / gamma + jitter`; Cholesky gives `mean = k* K^-1 y` and latent
variance `s² - k* K^-1 k`. No mean subtraction or shared trusted mean is used.
No dynamic memory allocations are used in the update or predict code; the C
handle allocates at creation. The code is not a substitute for sample vetting:
any caller can insert a harmful high-confidence anchor.

On this sandbox, Release `g++ -O3`, 48 retained anchors, one querying owner
with no anchors, 100 warmups and 4000 predictions, the standalone RBF
prediction averaged **55.12 µs** with p99 **80.34 µs**. This is not a full
hybrid tick, is not a worst-case guarantee, and varies with hardware/load.
Reproduce with `g++ -O3 -std=c++20 -Icore/include core/benchmarks/rbf_prediction.cpp core/src/rbf_field.cpp -o /tmp/rbf_bench && /tmp/rbf_bench`.
NumPy parity is tested at absolute tolerance 1e-8 for one deterministic set;
it is not a statistical or safety validation.

## Earlier acceptance-evidence inventory (superseded by the later measurements)

| Scenario | Hybrid result |
| --- | --- |
| Healthy / no regression | Failed in partial paired test below |
| Shear and vortex / legitimate opposition | Partial paired test below; no general guarantee |
| Moving gust column / follower peak and lookahead | Not run: no column or follower metric |
| Nonuniform wind plus rotor failure / altitude transfer | Failed zero-Z-regression gate in partial test below |
| Authenticated central inversion and isolated scout | Inversion tested without formation; scout attack not run |

The previous homogeneous spectral results and known false quarantine cases
remain in `docs/spectral-filter.md`; they are not hybrid results. Next work
must validate advection from an observed field, strengthen end-to-end truth
isolation and meet the benchmark gates. Later sections report the new formation
experiments and their limitations. Remote CI has not been verified for this work.

## Mixer projection and spatial primitives

`project_mixer_residual` considers a single-rotor loss using measured torque
and caller-supplied rotor columns at the observed operating point. It removes
the corresponding estimated world-acceleration deficit, with ambiguous torque
or near-identical candidate columns flagged unexplained. The torque-near-zero
case does not prove absence of fault; external torques, errors in attitude or
mixer, and multiple failures can still confound it. No rotor truth is an input.
The core-only test covers ideal cases, not a flight or pipeline guarantee.

`spatial_diagnostics` builds a radius-limited Gaussian affinity, prunes the
weighted core below the degree floor, computes normalized Laplacian mode
energy and absolute standardized-innovation difference from the weighted
neighbor mean. Nodes without retained neighbors receive `gamma=0.35` and
zero divergence as an unavailable placeholder; that zero is **not** evidence
of agreement. The standalone graph function only reports diagnostics; the new
`SpatialRbfFilter` combines them with spectral modes for experimental admission.
Caller positions and innovation must be observed and validated. Python/NumPy
parity tests cover a selected case. With 32 dense nodes, 100 warmups and 4000
iterations, the standalone graph routine measured mean 6.98 µs and p99 11.90 µs
in one Release sandbox run (`hivemorph_spatial_tests`); it is not a full hybrid
tick or a worst-case bound. Its test counted zero ordinary `operator new` calls
in the measured loop, not a comprehensive allocation audit of the pipeline.

`hm_spectral_update_modes` e `SpectralFilter.update_with_modes` exportam os
autovalores e autovetores por eixo/modo/nó do mesmo Jacobi, sem alterar a ABI
C antiga; fase de aquecimento retorna arrays zerados. Sinais dos autovetores
são arbitrários, e autovalores repetidos podem gerar bases diferentes. Testes
comparam projetores e energia de Dirichlet com NumPy, não a identidade do
vetor. Essa exportação **não classifica** modos nem integra a política de
admissão. Um teste Release (N=8, T=64, 100 warmups e 4000 atualizações) do
espectral mais um cálculo espacial por eixo dos modos líderes mediu média
20,69 µs e p99 34,87 µs, com zero chamadas ordinárias de `operator new`
contadas no laço. Não inclui todos os modos, RBF, Python, rede, nem garante
que não haja `malloc` ou um limite de pior caso; veja `hivemorph_spatial_tests`.

## Experimental connected core and pipeline

`SpatialRbfFilter` accepts complete synchronized batches with stable owner
indices and has no simulator-truth argument. Each update computes every LODO mean and
variance before inserting any sample of that batch; standardizes innovation as
`(residual - prediction)/sqrt(variance + sigma²)` and feeds it into the existing
uncentered second-moment spectral filter. Each eigenmode above the existing
finite-sample MP edge is labeled `unsupported` if <50% of squared mode support
is connected, `localized` if N_eff ≤2, `smooth` if E_dir ≤0.35, otherwise
`rough`; modes below the edge are `bulk`. These thresholds are heuristics, not
validated significance levels. XY suspicion requires rough/localized mode
support, |standardized innovation| >3 and local divergence >3; Z alone does
not label a Byzantine node. The legacy API suppresses the whole anchor on a fault. The active masked policy
instead removes that owner's historical Z before any prediction and admits its
XY with Z absent; invalid Z never enters the spectral window or scout comparison.
Any missing Z resets the independent Z window, so Z diagnostics need a complete
fresh window. No anchors are admitted during spectral warmup.

A previously isolated scout remains capped at gamma ≤0.35 until an independent
neighbor within graph radius agrees within 3 standard deviations of the stated
model; persistent contradiction rejects and deletes that owner's older anchors (two
consecutive complete columns in the active masked policy). This is
not secure against coordinated insiders or trusted-but-wrong observations.
Field predictions returned in update diagnostics are pre-admission; historical
faulty Z is invalidated first, while suspicion revocation follows the diagnostic;
consumers should use a new `predict` call for the resulting field. The core
copies fixed storage on the stack to make failed updates transactional; no
heap growth occurs in the tested path. A late geographic confirmation can still
produce spurious suspicion when LODO estimates differ; it can recover later,
and the test records this rather than asserting zero false positives. The
previous untrusted scout can influence predictions until contradiction is
observed. Bounded gamma is not a bound on total influence of repeated anchors.

`hive/protocol.py` schema 5 and `HybridWindInbox` authenticate quantized sensor
position, residual and an untrusted local-fault claim with the same public test
keys and in-memory replay mechanism as v0.1. The seven-component packet uses a
single int8 scale for six physical values; the last int8 is a literal boolean.
The sender's position and orientation are the pre-step noisy observation;
the modeled IMU and motor measurements have the simulator's mixed intra-step
alignment, not a validated sensor synchronization guarantee. Peer fault flags can be lied
about. A receiver waits for complete synchronized columns, never fills missing
values, and uses each receiver's local noise calibration for all peers. High
loss can prevent warming; expired data falls back to local control. Experimental
lookahead evaluates `(p + v*0.2, t)` from measured navigation, excludes the
receiver's own anchors, and does **not** shift time without an identified field
advection velocity. XY correction is exactly zero in the spectral bulk, including
when recent anchors have low posterior variance. Outside the bulk, it uses a
continuous soft factor `max(0, 1-3*sqrt(variance)/(abs(mean)+1e-12))`, applied
to the difference between the field and local estimates, and is bounded by
0.2 m/s² after gain 0.10/(1+variance). This avoids simply adding the full field
on top of an already learned local estimate. Z RBF feedforward is deliberately
isolated from the altitude controller; rotor-fault Z remains masked from the
field. This does not guarantee zero indirect altitude transfer, because XY can
change attitude and vertical dynamics. The prior 0b198be policy is historical,
not the active policy; see the comparison below.

For XY anomalous modes, iterative peeling recomputes robust divergence, the
normalized restricted eigenvector and graph energy after each removal. It stops
at `E_dir <= 0.35`, insufficient weighted degree, or the neighborhood removal
budget. The remaining neighborhood includes the candidate; if it has `m` other
remaining neighbors, fewer than `floor(m/2)` previously removed neighbors are
allowed. Innovation and divergence >3 are additional conservative guards.
The maximum-divergence vertex is chosen deterministically; an ineligible maximum
stops the iteration, rather than accusing a weaker candidate. A peeled node has
current-column gamma zero immediately. Its old history is revoked and persistent
suspicion is set only after two consecutive rejected/contradicted columns; a
single transient does not become a persistent verdict. Isolated nodes remain
scout-capped. See below for measured failures and limits.

Example smoke run (not the required paired benchmark):
`python -m sim.run_integrated --library build/libhivemorph_c_api.so --seeds 1 --agents 2 --steps 180 --scenario wind --environment shear --hybrid --spectral-window 4 --loss 0 --max-delay 0`.
On one Release sandbox run of `hivemorph_hybrid_tests`, N=8, window=16 and 48
anchors, 1000 update + lookahead-predict calls after 100 warmups averaged
**511.78 µs**, p99 **677.59 µs**. The Linux/GNU link-wrapper test counted zero
ordinary `new`, `malloc`, `calloc` or `realloc` calls in that measured C++
loop. It is not a proof for every configuration, a worst-case time bound, or a
Python/network/pipeline latency. Numerical parity tests cover a deterministic
small batch (LODO mean/variance/innovation, spectra, energy, divergence,
classification and admission), not operational calibration.

## Earlier partial paired benchmark (before gating) — acceptance gates not met

Run `python -m scripts.run_mvp_demo --library build/libhivemorph_c_api.so --output mvp-demo --seeds 5 --agents 4 --steps 300 --hybrid`. The generated `report.json`/`report.md` contain all per-seed metrics and flags. Seeds 0–4, 4 agents, dt=0.02 s, 20% packet loss, 0–12 tick delay, send interval 5 and spectral window 8; event begins at tick 100. Aggregates use honest agents only; the inversion case excludes the configured attacker in **all** four modes. Units are m; `hive` is the previous robust homogeneous mode. The following are mean per-seed RMS values, not confidence intervals or flight results:

| Scenario | Trajectory baseline / solo / hive / hybrid | Altitude baseline / solo / hive / hybrid | Hybrid honest agent altitude regressions vs solo |
| --- | --- | --- | ---: |
| Healthy | 0.002146 / 0.002146 / 0.002146 / 0.002279 | 0.000308 / 0.000308 / 0.000308 / 0.000308 | 10/20 |
| Shear | 0.316378 / 0.079242 / 0.085985 / 0.079183 | 0.242424 / 0.050857 / 0.051028 / 0.050857 | 5/20 |
| Vortex | 0.416725 / 0.101483 / 0.113669 / 0.100389 | 0.238120 / 0.050564 / 0.050699 / 0.050565 | 19/20 |
| Gust, **no column** | 1.095854 / 0.244776 / 0.263224 / 0.243724 | 0.355020 / 0.076091 / 0.076215 / 0.076089 | 0/20 |
| Shear + one rotor fault | 1.675438 / 0.487305 / 0.487152 / 0.487299 | 0.476861 / 0.077785 / 0.077887 / 0.077785 | 4/20 |
| Shear + one inverted insider | 0.316397 / 0.079999 / 0.086962 / 0.080830 | 0.242446 / 0.051300 / 0.051404 / 0.051304 | 13/15 |

Regressions count paired per-agent hybrid altitude RMSE greater than solo by more
than `1e-9 m`; rounded aggregate values can conceal small differences. Hybrid
has healthy trajectory regression (11/20 per-agent runs) and does **not** meet
the zero-Z-transfer gate. All modes had 0% illustrative failure in these runs
except baseline shear+rotor, at 25%; this does not establish safety. There were
188 ready updates across receivers/seeds for each case. In the inverted case,
honest receivers flagged the attacker in 15/15 receiver–attacker–seed pairs,
but also flagged honest peers in 6/30 receiver–honest-peer–seed pairs; counts
are *ever per pair*, not independent-event rates. No-attack shear+rotor gave
0/60 flagged honest-peer pairs in this short test, not proof of zero false
positives. No scout/follower positions or isolated scout attacker were modeled,
and the gust row is not the requested follower-peak experiment. The hybrid's
active advection scale is zero because the available RBF output is acceleration,
not a validated wind velocity: no physical advection claim is made. These results
leave T03/T04 acceptance open rather than demonstrating a completed hybrid.

## Earlier partial paired benchmark — previous masked, hard-gated policy

Command: `python -m scripts.run_mvp_demo --library /tmp/hivemorph-gates/libhivemorph_c_api.so --output build/mvp-demo-gated --seeds 5 --agents 4 --steps 300 --hybrid`. Same paired settings and honest-only scoring as the previous table. `hive` is the existing robust homogeneous aggregate, not an independently verified uniform-field RBF model. Numbers below are measured per-seed means (m); regressions are paired per honest agent using tolerance 1e-9 m.

| Scenario | Trajectory baseline / solo / hive / hybrid | Altitude baseline / solo / hive / hybrid | Hybrid altitude regressions vs solo |
| --- | --- | --- | ---: |
| Healthy | 0.002146 / 0.002146 / 0.002146 / 0.002146 | 0.000308 / 0.000308 / 0.000308 / 0.000308 | 0/20 |
| Shear | 0.316378 / 0.079242 / 0.085985 / 0.079242 | 0.242424 / 0.050857 / 0.051028 / 0.050857 | 0/20 |
| Vortex | 0.416725 / 0.101483 / 0.113669 / 0.101483 | 0.238120 / 0.050564 / 0.050699 / 0.050564 | 0/20 |
| Gust, no column | 1.095854 / 0.244776 / 0.263224 / 0.244074 | 0.355020 / 0.076091 / 0.076215 / 0.076089 | 0/20 |
| Shear + one rotor fault | 1.675438 / 0.487305 / 0.487152 / 0.487305 | 0.476861 / 0.077785 / 0.077887 / 0.077785 | 0/20 |
| Shear + one inverted insider | 0.316397 / 0.079999 / 0.086962 / 0.079969 | 0.242446 / 0.051300 / 0.051404 / 0.051300 | 6/15 |

Healthy XY corrections were zero in this run, as were shear and vortex; there is no demonstrated shear gain. Gust has no scout/follower column and does not establish lookahead benefit. The inversion still has 4/15 trajectory and 6/15 altitude per-agent regressions despite rounded means, and flags the attacker in 15/15 and honest peers in 0/30 receiver–peer–seed pairs. No-attack scenarios had 0/60 honest-peer pairs flagged each; these are ever-flagged pairs, not independent samples or a guarantee. The 188 ready updates per case, gate parameters, finite-sample statistics, heuristic cap and small sample limit generalization. The scout contradiction test is synthetic at the filter level, not a formation benchmark. No physically identified acceleration-to-velocity conversion is available, and advection remains zero. Thus the requested complete matrix and criteria remain unmet.

A historical Release local benchmark of the previous masked/robust update plus lookahead (N=8, window=16, 48 anchors, 100 warmups and 1000 measured iterations) measured mean 814.165 µs and p99 1327.5 µs, with zero instrumented Linux `new`/`malloc`/`calloc`/`realloc` calls in that loop. It is not a worst-case guarantee and excludes Python/network costs. The earlier timing above is for the prior policy.

## Paired before/after: soft gates, bounded peeling and dual speed

**Research only; acceptance still fails.** Baseline `771e5fc` and the current working tree were separately built in Release on the same sandbox. Seeds 0–4, N=4, dt=.02 s, packet loss 20%, delay 0–12 ticks, send interval 5, spectral window 8. The original hover matrix runs for 300 steps; the new formation runs for 400 steps, including an event at step 100. Metrics count honest drones only and paired regressions mean a per-agent hybrid RMSE > solo by more than 1e-9 m. `hive` is the existing robust homogeneous aggregation, **not** an independently implemented uniform-RBF comparator. This is a small synthetic sample, not a security, flight or statistical guarantee.

| Measure | Before | After |
| --- | ---: | ---: |
| Healthy trajectory regressions vs solo | 0/20 | 3/20 |
| Healthy altitude regressions vs solo | 0/20 | 1/20 |
| Healthy hybrid trajectory RMSE, m (mean per seed) | 0.002146056 | 0.002142627 |
| Shear + rotor: faulted drone altitude RMSE, m (mean per seed) | 0.127623396 | 0.127623341 |
| Shear + rotor: all-agent altitude regressions vs solo | 0/20 | 7/20 |
| Gust column: follower peak XY error with 0.2 s lookahead, m | 0.352464688 | 0.351973148 |
| Gust column: follower peak XY error with zero horizon, m | 0.352464496 | 0.351887767 |
| Gust column: lookahead gain `(zero horizon - 0.2 s)`, m | -0.000000192 | -0.000085381 |
| Inverted central insider: honest peers ever flagged | 0/30 | 0/30 |
| Inverted central insider: attacker ever flagged | 15/15 | 15/15 |
| Isolated extreme scout: honest peers ever flagged | 0/30 | 0/30 |
| Isolated extreme scout: attacker flagged with a graph neighbor | 15/15 | 15/15 |

The column positions are x=0, 0.8, 1.6, 2.4 m; the first is the scout and x>0 drones are followers. The gust center moves in +x at 0.5 m/s with seeded initial offset and length scale 2 m. This broad gust does not guarantee a distinct advance warning for every seed. Follower peak is the maximum horizontal distance from each planned hover point over post-event samples recorded at 25 Hz, then averaged over 15 follower/seed pairs. Truth is used only by this post-run scoring observer. A negative lookahead gain means horizon .2 performed worse than horizon 0: after, by about 0.0243% of the zero-horizon peak. The hybrid peak versus solo is slightly lower after (0.351973148 vs 0.352464688 m), but this is **not** an isolated lookahead gain. In the old no-column gust proxy, trajectory RMSE before/after was 0.244074438/0.256374341 m; after had 20/20 trajectory and 19/20 altitude regressions vs solo.

For the scout case, the extreme insider starts at x=-4.6 m and the three honest peers at 0.5, 1.5 and 2.5 m; at the event its preplanned target moves to x=-1.5 m. In 4/5 seeds at least one 25 Hz receiver snapshot showed the pending scout with `0 < gamma <= .35`; the fifth was not observed in that state, not proof that it was capped. No sampled pending-scout gamma exceeded .35. The 15/15 detections require a positive graph degree in the same receiver's processed column, i.e. an observed neighbor; this is not independent proof of honesty, and snapshot rates do not cover every tick. Counts are ever-flagged receiver–peer–seed pairs, not independent events.

Other paired trajectory/altitude RMSEs, before → after (m): shear 0.079241825/0.050857362 → 0.078732574/0.050856623; vortex 0.101482532/0.050564119 → 0.096932675/0.050568976; shear + rotor 0.487304874/0.077785363 → 0.487219028/0.077785153; central inversion 0.079969258/0.051299990 → 0.079157164/0.051184197. For heterogeneous rotor faults plus shear, baseline/solo/hive are 1.710622952/0.524001731/0.511470417 m trajectory; hybrid before → after 0.524001731 → 0.524238305 m, with after 13/20 trajectory and 8/20 altitude regressions. These observed regressions mean the zero-negative-transfer and healthy gates remain failed; lowering k did **not** stabilize all scenarios.

Local measured N=8, T=16, 48-anchor update plus prediction, 1000 iterations after 100 warmups: before mean 499.932 µs/p99 652.054 µs, after 533.895 µs/p99 766.462 µs; scheduling affects these values and they are not worst-case bounds. Linux wrappers detected no `new`, `malloc`, `calloc` or `realloc` in the measured C++ loop; a separate 100-update active-peeling attack loop also detected none. Python, network and other platforms are not covered. NumPy independent peeling reference agrees to absolute 1e-8 in tested cases. T03/T04 remain `[!]`: the kernel advection remains zero because no physical velocity identification has been validated, and the requested zero-regression and follower-lookahead gain gates were not met.

Reproduction (directories below are scratch and results ignored by Git):

```sh
# Before, apply *only* the benchmark formation/observer fixture to the previous source.
mkdir -p /tmp/t04-before-src
git archive 771e5fc | tar -x -C /tmp/t04-before-src
patch -d /tmp/t04-before-src -p1 < scripts/t04-baseline-formations.patch
cmake -S /tmp/t04-before-src/core -B /tmp/t04-before-build -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/t04-before-build --parallel
(cd /tmp/t04-before-src && python -m scripts.run_mvp_demo --library /tmp/t04-before-build/libhivemorph_c_api.so --output /tmp/t04-before-report --seeds 5 --agents 4 --steps 300 --hybrid --no-replay)
PYTHONPATH=/tmp/t04-before-src python scripts/run_t04_formations.py --library /tmp/t04-before-build/libhivemorph_c_api.so --output build/t04-before-formations.json
PYTHONPATH=/tmp/t04-before-src python scripts/run_t04_heterogeneous.py --library /tmp/t04-before-build/libhivemorph_c_api.so --output build/t04-before-heterogeneous.json
# After
cmake -S core -B /tmp/t04-after-build -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/t04-after-build --parallel
python -m scripts.run_mvp_demo --library /tmp/t04-after-build/libhivemorph_c_api.so --output build/t04-after --seeds 5 --agents 4 --steps 300 --hybrid --no-replay
python -m scripts.run_t04_formations --library /tmp/t04-after-build/libhivemorph_c_api.so --output build/t04-after-formations.json
python -m scripts.run_t04_heterogeneous --library /tmp/t04-after-build/libhivemorph_c_api.so --output build/t04-after-heterogeneous.json
```

## Caminho A — atualização e gate não atendido

O peeling, `E_dir` e Dual-Speed do núcleo C++ de `0b198be` não foram modificados. A trava MP foi restaurada por eixo em XY; Z-RBF ficou isolado da malha de altitude inclusive sob suspeita de rotor. Há novo teste de consulta `(p + v*dt_look, t)` com navegação medida, em vez de `(p + v*dt_look, t + dt_look)`. RBF continua com advecção zero. Num hover com `v≈0`, isso não permite antecipar rajada móvel: estimar velocidade de advecção online, sem verdade, fica para trabalho futuro da v2.

O benchmark agora inclui coluna **em translação** numa rajada estacionária: referências de x iniciais -2, -3,2, -4,4 e -5,6 m, velocidade planejada +0,7 m/s, e centro de bolsão estacionário com offset determinístico por seed. Os setpoints são missão predefinida; o controlador recebe apenas navegação ruidosa, não o campo ou o centro reais. São 5 seeds, 4 veículos, dt=0,02 s, 500 passos, evento no passo 100, perda de 20%, atraso 0–12 passos, envio a cada 5 passos e janela 8. Na configuração final 5/5 scouts cruzaram o centro antes dos três seguidores; em 5/5 houve snapshot a 25 Hz de âncora de scout admitida, a partir de coluna processada entre o cruzamento do scout e o do primeiro seguidor. A checagem de cruzamento usa verdade **somente no scoring posterior**, não no controle; snapshots não provam todas as propriedades entre amostras. A separação de 1,2 m foi escolhida após um ensaio exploratório de 0,7 m em que a primeira confirmação de âncora antes do seguidor não foi observada; as três versões abaixo usaram o mesmo cenário final, sem alegação de validação independente de generalização.

### Comparação pareada: `771e5fc` / `0b198be` / atual

Seis cenários hover, seeds 0–4 e 300 passos; cada célula é RMSE de trajetória / altitude do híbrido em m. A contagem de regressões é por agente honesto contra solo, tolerância 1e-9 m. As versões anteriores foram executadas com as mesmas sementes e o código de então.

| Cenário | 771e5fc | 0b198be | Atual | Regressões trajetória / altitude atuais |
| --- | --- | --- | --- | --- |
| Saudável | 0.002146056 / 0.000308448 | 0.002142627 / 0.000308448 | 0.002146056 / 0.000308448 | 0/20 / 0/20 |
| Cisalhamento | 0.079241825 / 0.050857362 | 0.078732574 / 0.050856623 | 0.079241825 / 0.050857362 | 0/20 / 0/20 |
| Vórtice | 0.101482532 / 0.050564119 | 0.096932675 / 0.050568976 | 0.101482531 / 0.050564119 | 0/20 / 0/20 |
| Rajada móvel, hover sem coluna | 0.244074438 / 0.076088913 | 0.256374341 / 0.076116197 | 0.244187211 / 0.076089458 | 0/20 / 0/20 |
| Cisalhamento + rotor | 0.487304874 / 0.077785363 | 0.487219028 / 0.077785153 | 0.487305067 / 0.077785364 | 0/20 / 0/20 |
| Cisalhamento + insider invertido | 0.079969258 / 0.051299990 | 0.079157164 / 0.051184197 | 0.079778813 / 0.051300027 | 2/15 / 8/15 |

No caso com rotor, a altitude média do drone avariado antes/em `0b198be`/agora é 0.127623396 / 0.127623341 / 0.127623396 m; no cenário sem atacante houve 0/60 pares honestos ever-suspeitos. No insider invertido houve 0/30 pares honestos suspeitos e 15/15 pares do atacante identificados nas três versões. Os pares são receiver–peer–seed, não observações independentes; 0/30 não prova segurança. A transferência Z **não é zero em todos os cenários**: ataque invertido atual 8/15 e falhas heterogêneas + cisalhamento 1/20 em comparação pareada contra solo, mesmo sem injeção vertical direta. Os desvios de altitude no ataque são pequenos, mas não serão escondidos ou removidos por tolerância maior.

### Seguidores: pico e RMSE horizontal na coluna estacionária

Picos e RMSEs são por seguidor, medidos nas posições de auditoria a 25 Hz desde o evento e depois calculada a média de 15 pares seguidor–seed. `hive` é a agregação robusta homogênea existente, não um comparador RBF uniforme independente. O horizonte 0,2 s é espacial apenas na versão atual; versões antigas usavam também deslocamento temporal.

| Versão | Solo pico / RMSE | Hive homogêneo pico / RMSE | Híbrido horizonte 0 pico / RMSE | Híbrido horizonte 0,2 s pico / RMSE |
| --- | --- | --- | --- | --- |
| 771e5fc | 0.257677037 / 0.151351831 | 0.253677868 / 0.152893418 | 0.257683028 / 0.151352431 | 0.257685407 / 0.151327440 |
| 0b198be | 0.257677037 / 0.151351831 | 0.253677868 / 0.152893418 | 0.346500317 / 0.211854894 | 0.342026537 / 0.210478881 |
| Atual | 0.257677037 / 0.151351831 | 0.253677868 / 0.152893418 | 0.257682520 / 0.151330917 | 0.257690833 / 0.151343681 |

O horizonte atual piorou o pico em **0.000008313 m** e o RMSE em **0.000012764 m** versus horizonte zero: não há ganho mensurável no cenário final. Tentativa inicial aditiva em espaçamento 0,7 m piorou o pico e não demonstrou âncora prévia; mistura suave para evitar dupla contagem no espaçamento final continuou pior; teste exploratório com horizonte 0,5 s também piorou o pico (0.257701636 vs 0.257682520 m), embora o RMSE tenha sido 0.151328484 vs 0.151330917 m. Nenhum resultado anterior foi substituído por um mais favorável; com três tentativas sem cumprir o ganho e o disjuntor ativo, parar. Os valores são determinísticos de simulação e muito menores que o ruído de posição de 0,002 m; não representam evidência de voo.

No ensaio separado de batedor isolado adversário, atual: 0/30 suspeitas honestas e 15/15 suspeitas do atacante com grau de vizinhança positivo. O cap foi observado em 4/5 seeds nos snapshots de 25 Hz, sem violação observada; na quinta seed não se comprovou o cap durante isolamento. `T03/T04` continuam `[!]`: o ganho de lookahead falhou, o critério histórico de zero transferência Z não vale no ataque/heterogêneo e não existe comparador RBF uniforme independente. Não abrir T05–T10 automaticamente enquanto os dois gates não forem fechados.

Validação local: Release CTest 7/7, pytest 216/216, paridade NumPy `atol<=1e-8`, instrumentação Linux de zero `new`/`malloc`/`calloc`/`realloc` nos loops testados, inclusive peeling ativo. N=8/T=16, 48 âncoras, 1.000 updates + predict após aquecimento: média 464,359 µs, p99 493,558 µs. Não inclui Python/rede nem é pior caso; CI remoto não foi verificado para esta alteração.

Reproduzir versões anteriores sem mudar branch (as correções abaixo introduzem **somente** formação/observador de benchmark):

```sh
mkdir -p /tmp/path-a-771 /tmp/path-a-0b
git archive 771e5fc | tar -x -C /tmp/path-a-771
patch -d /tmp/path-a-771 -p1 < scripts/t04-baseline-formations.patch
patch -d /tmp/path-a-771 -p1 < scripts/t04-translation-fixture.patch
git archive 0b198be | tar -x -C /tmp/path-a-0b
patch -d /tmp/path-a-0b -p1 < scripts/t04-translation-fixture.patch
cmake -S /tmp/path-a-771/core -B /tmp/path-a-build-771 -DCMAKE_BUILD_TYPE=Release && cmake --build /tmp/path-a-build-771 --parallel
cmake -S /tmp/path-a-0b/core -B /tmp/path-a-build-0b -DCMAKE_BUILD_TYPE=Release && cmake --build /tmp/path-a-build-0b --parallel
PYTHONPATH=/tmp/path-a-771 python scripts/run_t04_formations.py --library /tmp/path-a-build-771/libhivemorph_c_api.so --output build/path-a-771-translation-final.json --seeds 5 --steps 500 --formation translating_column
PYTHONPATH=/tmp/path-a-0b python scripts/run_t04_formations.py --library /tmp/path-a-build-0b/libhivemorph_c_api.so --output build/path-a-0b-translation-final.json --seeds 5 --steps 500 --formation translating_column
cmake -S core -B /tmp/path-a-current-build -DCMAKE_BUILD_TYPE=Release && cmake --build /tmp/path-a-current-build --parallel
python -m scripts.run_t04_formations --library /tmp/path-a-current-build/libhivemorph_c_api.so --output build/path-a-final-translation.json --seeds 5 --steps 500 --formation translating_column
python -m scripts.run_mvp_demo --library /tmp/path-a-current-build/libhivemorph_c_api.so --output build/path-a-blend --seeds 5 --agents 4 --steps 300 --hybrid --no-replay
python -m scripts.run_t04_formations --library /tmp/path-a-current-build/libhivemorph_c_api.so --output build/path-a-blend-scout.json --seeds 5 --steps 400 --formation isolated_scout
python -m scripts.run_t04_heterogeneous --library /tmp/path-a-current-build/libhivemorph_c_api.so --output build/path-a-blend-heterogeneous.json
```
