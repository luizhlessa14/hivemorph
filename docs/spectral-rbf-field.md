# Spatial RBF prototype — incomplete, not a hybrid pipeline

**Status:** research prototype only. The RBF primitive is not connected to
`SpectralWindInbox`, the controller, or the authenticated wire protocol. Do not
use for flight. The requested spatial-temporal spectral classification, peer admission, scout confirmation
and lookahead control are not implemented. A bounded single-rotor mixer
projection and separate spatial diagnostics are available as C++ primitives,
but are not connected to the hive, RBF admission, or controller. No hybrid attack resistance, flight behavior, no-negative-
transfer guarantee, or no-ground-truth end-to-end test has been established.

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
| Healthy / no regression | Not run: hybrid is not integrated |
| Shear and vortex / legitimate opposition | Not run |
| Moving gust column / follower peak and lookahead | Not run |
| Nonuniform wind plus rotor failure / altitude transfer | Not run |
| Authenticated central inversion and isolated scout | Not run |

The previous homogeneous spectral results and known false quarantine cases
remain in `docs/spectral-filter.md`; they are not hybrid results. Next work
must integrate measured positions into authenticated frames, implement and test
mixer/spectral/gating/admission and bounded lookahead, explicitly test that
those paths cannot access simulator truth, and only then run paired multi-seed
benchmarks and report their failures. Remote CI status has not been verified
for these uncommitted changes.

## Partial mixer and spatial primitives (not yet integrated)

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
of agreement. These are graph diagnostics only: the existing spectral filter
does not yet use them to classify modes, admit samples, or confirm a scout.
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
