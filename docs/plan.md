# HiveMorph development and validation plan

## Objective and boundary

Build a reproducible research platform for vehicle dynamics, neural residual estimation and swarm information sharing, with a possible future path toward supervised integration with existing flight stacks. The current repository is a prototype. **No phase or passing test here authorizes flight**; real use needs independent safety, security and operational approvals.

The phases below are ordered by dependencies. Work within a phase may proceed in parallel, but the exit criteria must be satisfied before dependent integration. No timeline or flight-readiness claim is implied.

## Phase 0 — Baseline and project controls

**Status: partially implemented.** C++ builds and has a status-returning estimator API and CTest; Python has automated tests, input checks and CI. The README describes current capabilities and limitations.

- Define supported compiler/Python/platform matrices and add them to CI; enable formatting, static checks, dependency and license checks.
- Document API stability, versioning, releases, reproducibility, contribution review and vulnerability reporting.
- Define units, frame conventions and reset/gap semantics for every public C++ interface; make configuration errors explicit rather than silently relying on defaults.
- **Exit:** clean builds and tests across the supported matrix, documented API and repeatable installation; reviewers can reproduce reported results.

## Phase 1 — Telemetry and offline evaluation

**Status: initial vertical CSV pipeline implemented.** It validates an explicitly specified, gravity-corrected world-frame dataset; exports synthetic samples; trains a neural residual estimator on a chronological prefix and evaluates frozen weights on the suffix. See [telemetry](telemetry.md).

- Specify versioned schemas for sensor timestamps, frames, units, motor-state meaning, vehicle configuration and provenance. Add gap handling, synchronization and data-quality reports; do not treat raw IMU specific force as world acceleration.
- Add importers for documented log formats only after their semantics are verified; support independent sessions, disjoint vehicles and held-out operating conditions. Record licensing, consent, calibration, metadata, split manifests and dataset hashes.
- Compare nominal, heuristic and neural predictions with predeclared metrics, baselines and train/validation/test partitions. Quantify sensor bias, uncertainty, drift and out-of-distribution behavior; preserve an untouched final test set.
- **Exit:** data contract and importer tests cover malformed/sparse/out-of-order inputs; another researcher can reproduce preprocessing, split and results on representative independently collected datasets. Measured labels, units and limitations are independently checked.

## Integrated MVP stage 1 — 3D simulation and C++ bridge

**Implemented for simulation, not flight validation.** The existing 3D rigid-body plant, baseline controller and C ABI run together through `sim.run_integrated`. Healthy, individual-rotor, wind and combined scenarios expose deterministic injection parameters; per-agent metrics prevent a healthy population from masking the affected aircraft. Native ABI parity, input bounds, analytical dynamics and numerical convergence are tested in CTest and pytest. See [integrated pipeline](integrated-pipeline.md) and [3D model](quad3d.md).

The core remains a simplified diagnostic heuristic: it is not a physically calibrated estimator or an actuator controller. Completing this stage does not satisfy the independent validation or safety exit criteria of phases 2 and 3 below.

## Phase 2 — Physical model and estimators

**Status: experimental 1D and 3D rigid-body models, online residual MLPs, and a C ABI/ctypes bridge implemented but not independently validated.** The 3D estimator combines a single-rotor torque hypothesis with neural residual predictions; its separation is not generally identifiable. See [vertical model](vertical-model.md) and [3D model](quad3d.md).

- Define a dimensionally consistent rigid-body model with motor geometry, inertia, thrust curves, actuator delay and documented sensor models. Identify parameters from data and measure uncertainty; establish what can and cannot be inferred from available observations.
- Develop interpretable baseline estimators and neural alternatives; separate environmental disturbances from vehicle-specific damage. Define input normalization, training and inference bounds, failure behavior and model/version compatibility.
- Test changes against diverse faults, healthy cases, mismatched airframes, sensor failures and independent recorded datasets. Compare transient and steady-state error, uncertainty calibration, false detections and compute cost, not just a favorable simulation.
- **Exit:** assumptions and units reviewed, model checked against independent data with predefined acceptance thresholds, and neural improvements demonstrated against baselines without leakage across sessions or vehicles. Failure modes and uncertainty are documented.

## Integrated MVP stage 2 — authenticated multi-agent experiment

The main 3D loop now exposes a typed environmental/local estimator snapshot and reports paired baseline, solo and hive results with per-agent regression, recovery and failure metrics. Existing authentication and sequence checks are exercised through loss, delay and reordering, including invalid and replayed frame rejection. The previous controller showed both healthy regression and negative transfer. The updated cascade/deadzone eliminates the measured healthy regression in the benchmark, but **the no-negative-transfer criterion remains unmet** under heterogeneous faults. See [results, definitions and reproducible commands](integrated-pipeline.md#paired-stage-2-evaluation-reproducible-snapshot). Separation by schema cannot guarantee semantic truth or prevent biased estimates; independent validation and a safe fallback are still needed.

## Integrated MVP stage 3 — read-only telemetry and reproducible demo

**Delivered as an experimental software demonstration**, not a validated operational MVP: `telemetry.imu_log` validates an explicitly unit/frame-tagged offline CSV, converts body specific force to world kinematic acceleration and reports quality per session. `telemetry.synthetic_imu` logs the actual 3D/hive loop; `scripts.run_mvp_demo` runs paired scenarios, verifies separate-session native replay, and writes JSON and Markdown reports. The converter does not decode MAVLink/ULog, connect to a flight stack, synchronize sensors, or infer motor state from commands. See [telemetry](telemetry.md).

Stage 2's no-regression/no-negative-transfer acceptance is still **unmet**. Horizontal control is experimental and relies on simplified simulated noisy measurements; there is no independent real-world validation, secure deployed network, or safety case. The demo reports these limitations; it does not close those acceptance gaps.

## Phase 3 — Simulation and control research

**Status: initial 3D translational/rotational plant with altitude/attitude PD, bounded mixer, rotor fault, wind and IMU simulation implemented; experimental horizontal position feedback, but no validated flight controller.** See [3D model](quad3d.md).

- Add 3D translational and rotational dynamics, actuator limits, inertia coupling, gravity and sensor frames; validate numerical integration and physics against analytical cases and independent simulators/data.
- Add reproducible scenarios for heterogeneous vehicles, actuator faults, environmental changes, latency, dropouts and parameter uncertainty. Include adverse and no-fault cases; record seeds and configurations.
- Evaluate existing flight-controller baselines and optional compensators separately. Specify bounds, rate limits, supervision, disable conditions and fallback before connecting adaptive output to any controller.
- **Exit:** numerical convergence and physics tests pass; scenario matrix, metrics and predefined thresholds are reviewed; failure and negative-transfer cases are reported alongside successes. No reliance on a simulator alone for flight readiness.

## Experimental spectral filter

A bounded C++ spectral aggregator and authenticated raw-residual input are available as an optional simulator mode. The 12-second benchmark found false quarantines of honest damaged drones and failure against collusion, and high packet loss prevents warmup. These results do not satisfy security, fault-identification or no-negative-transfer guarantees. See [spectral filter](spectral-filter.md).

## Phase 4 — Swarm protocol and distributed learning

**Status: experimental binary codec, optional HMAC envelope and in-memory mesh; an integrated 3D benchmark exchanges typed environmental-only states across heterogeneous agents with variable delay, loss and reordering.** See [integrated pipeline](integrated-pipeline.md). Selective fusion is a heuristic that can worsen results; see [protocol](protocol.md), [security](security.md) and [hive evaluation](hive-evaluation.md).

- Implemented for the integrated prototype: schema 3 carries world-frame environmental acceleration with per-axis validity, while rotor and legacy C++ states remain local. Further define validated, unit-aware latent semantics and compatibility rules; distinguish shareable environment estimates from vehicle-specific state. Test heterogeneity, poisoning and negative transfer.
- Specify session and restart semantics, durable replay protection, transport, discovery, fragmentation, flow control and bandwidth limits. Simulate variable latency, reordering, losses, churn and partitions.
- Independently review the threat model, authenticated sessions, identity, authorization and key provisioning/rotation/revocation. HMAC alone is not a secure mesh; simulation keys are public.
- **Exit:** protocol interoperability and adversarial tests, bounded-resource benchmarks, independently reviewed security and evidence that rejected or unavailable peers fail safely under the intended use.

## Phase 5 — Software-in-the-loop integration

**Status: offline explicitly normalized CSV conversion and replay implemented; flight-stack adapter and SITL not implemented.**

- Design a read-only telemetry adapter for a documented flight stack first; validate timestamps, coordinate transforms, units and data provenance. Keep adaptive control disabled.
- Add offline replay and then isolated SITL with the established baseline. Require an independent supervisor, observable state, hard limits, explicit arming and a demonstrable return to baseline before any simulated output can affect control.
- Exercise faults, restart, stale data, invalid peers, link loss and estimator divergence with repeatable scenarios. Capture logs and compare against baseline under predefined criteria.
- **Exit:** reviewed adapter and safety design, complete SITL regression suite and failure-injection evidence, including deterministic fallback and no unsafe default activation.

## Phase 6 — Hardware-in-the-loop and operational readiness

**Status: not implemented.**

- Measure worst-case compute, memory, timing, communication loss, power and behavior on representative hardware under stress; test independent watchdog and safe fallback. Verify sensor calibration, configuration, secure boot/update and log integrity.
- Prepare hazard analysis, failure-mode analysis, test procedures, operator training, maintenance, incident response and rollback. Seek independent control, cybersecurity and aviation reviews, and satisfy applicable laws and permissions.
- Progress only through separately approved bench and restrained tests with appropriate qualified supervision and emergency procedures. Flight trials, if ever proposed, require a separate approved safety case and operating authorization.
- **Exit:** documented and independently reviewed safety/security case and successful staged validation. Passing repository tests alone is insufficient.

## Working method and immediate priorities

1. Keep all changes small, testable and reproducible; label assumptions and unfavorable results.
2. Complete telemetry data contracts and independent datasets before claiming model performance.
3. Strengthen C++ validation/gap behavior and cross-language schema semantics before integration.
4. Extend physical and network models, but do not substitute simulation for real validation.
5. Record unresolved risks: unobservable individual faults, neural drift, negative transfer, spoofing/replay, timing failures and unsafe actuation. Assign owners and explicit review criteria before progressing toward hardware.

## Continuidade — HiveMorph v2 Ar + Terra

**Status: planejamento; não implementado nem validado como sistema v2.** Após um corte revisado da v0.1, a proposta evolui por capacidades compostas e preserva a barreira de ground truth, o núcleo C++ limitado e a separação entre estado local e produtos compartilháveis. As limitações e critérios em aberto da v0.1 acima permanecem aplicáveis; nenhuma fase implica prontidão para voo ou autossustentabilidade garantida.

Os contratos, hipóteses, ameaças, metas numéricas, testes e exclusões de cada PR estão na [arquitetura do ecossistema HiveMorph v2](ecosystem-architecture.md):

1. **V2.1:** descritor de morfologia com ABI retrocompatível, bateria acoplada à dinâmica e vento, e geração solar básica; usar margem conservadora enquanto velocidade do ar não for observável/validada.
2. **V2.2:** dinâmica terrestre, bases solares móveis e handoff autenticado de missão persistente, com fallback sob partição.
3. **V2.3:** cargueiros e reparadores, trocas modulares e resgate com verificação física e conservação.
4. **V2.4:** transição Ar-Terra, mapas de vento/solo/solar e replay 3D WebGL read-only proposto.

Cada fase é um PR pequeno, opt-in, com suíte v0.1 intacta, avaliação pareada e critérios verificáveis; gates não medidos ou não atingidos permanecem abertos. O protótipo RBF atual não é um campo de velocidade do ar integrado ao controle, e os mecanismos v1 não fornecem anti-replay durável; as adaptações são pré-requisitos, não resultados entregues.
