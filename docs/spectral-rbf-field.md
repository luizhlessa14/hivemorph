# Spatial RMT/RBF — experimental, incomplete pipeline

**Status:** research only, not flight-ready. The opt-in `hybrid` mode now
connects authenticated measured positions and residuals to a bounded C++
spatial-RMT/RBF core and a limited horizontal lookahead correction. The
single-rotor C++ projection receives the nominal residual, local measured torque
and measured motor/attitude-derived columns before serialization, avoiding the
Python estimator's separate rotor correction being applied twice. Tests check
selected sensor, message and prediction boundaries, but cannot prove complete
absence of ground-truth leakage for all paths. Negative-transfer and adversarial
acceptance are not established.

The simulator can select `uniform`, `shear`, `gust`, or `vortex` using
`--environment`. It samples force per vehicle at its plant position, not as an
observation given to a hive node. The model's center and advection are plant
truth. A moving gust exists but the current simulation has no scout/follower
column configuration or guarantee that the gust reaches scouts first. The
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

## Missing acceptance evidence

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
isolation, implement the scout/follower column, and complete the paired
multi-seed acceptance benchmarks with all failures reported. Remote CI status has not been verified
for these uncommitted changes.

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
lookahead uses measured position/velocity 0.2 s ahead, excludes the receiver's
own anchors, blends horizontal acceleration correction by 0.10/(1+variance)
with per-axis correction capped at 0.2 m/s², and does not directly inject Z.
The active XY correction is exactly zero unless the axis is above its spectral
edge, has a nonempty prediction, has |mean| >= 3 posterior standard deviations,
and differs from the local estimate by more than 0.01 m/s². Activation requires
two distinct eligible columns; any failed gate closes immediately. Z correction
is not enabled: the requested smooth-mode and SNR Z policy has not been validated.
Horizontal control can nevertheless affect altitude indirectly; no guarantee of
zero negative transfer is implied. Divergence uses a weighted neighbor median,
with two-column suspicion persistence; this reduces some contamination but does
not establish Byzantine safety or stop repeated capped scout influence.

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

## Updated partial paired benchmark — masked, gated policy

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

A Release local benchmark of the **active masked/robust** update plus lookahead (N=8, window=16, 48 anchors, 100 warmups and 1000 measured iterations) measured mean 814.165 µs and p99 1327.5 µs, with zero instrumented Linux `new`/`malloc`/`calloc`/`realloc` calls in that loop. It is not a worst-case guarantee and excludes Python/network costs. The earlier timing above is for the prior policy.
