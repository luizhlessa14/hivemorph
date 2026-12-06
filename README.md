# HiveMorph

[![License](https://img.shields.io/badge/license-Apache%202.0-blue.svg)](LICENSE)
[![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C.svg)](core/CMakeLists.txt)
[![Python](https://img.shields.io/badge/Python-3.11%2B-3776AB.svg)](pyproject.toml)

HiveMorph is an **early research prototype** exploring local adaptation and sharing of compact state vectors between UAV-like agents. It is not a flight controller and must not be used to control a real aircraft. The model, safety behavior, and communication security have not been validated for flight.

## What is implemented

- A small C++20 residual estimator with a fixed-size eight-element state and an illustrative motor compensation function. This is a heuristic, not a neural network or a validated physical model.
- Python functions for per-vector int8 quantization and confidence-weighted blending, plus an experimental bounded binary frame, schema check, in-memory sequence filtering and optional HMAC envelope. There is no network transport or complete key-management system.
- A synthetic vector experiment comparing local learning, unrestricted in-memory sharing and an optional selective-sharing heuristic across shared or heterogeneous targets.
- A parameterized vertical dynamics experiment with motor lag, drag, rotor efficiency loss, vertical wind, acceleration bias and optional mismatch between true and assumed vehicle parameters. It compares baseline, aggregate-adaptive and online neural residual controllers. It does not integrate the hive or C++ estimator.
- A dependency-free, online-trained two-input multilayer perceptron for this experiment, and a batch evaluation program for multiple seeds and fault levels.
- An initial 3D rigid-body quadrotor simulator with an experimental attitude/altitude controller and hybrid rotor/wind residual estimator. It includes experimental horizontal position feedback but is not validated for flight.
- An offline CSV telemetry validator and time-split neural residual evaluation, with a synthetic telemetry export.
- An integrated simulation connecting the C++ estimator through a C ABI, multi-agent 3D physics and authenticated hive frames over simulated lossy/reordering links. An experimental bounded C++ spectral aggregator is optional; it can falsely quarantine healthy peers and is not a security guarantee.
- Automated tests for both implementations and the vertical experiment.

The integrated benchmark connects the C++ diagnostics, Python 3D simulator and in-memory hive protocol; it has no real network transport or flight-stack integration. There is no MAVLink bridge, SITL integration, embedded neural inference, validated real-world fault identification or validated flight controller. See [the development plan](docs/plan.md).

## Getting started

Requires Python 3.11+, CMake 3.22+, and a C++20 compiler.

```sh
python -m venv .venv
# Activate the environment using the command appropriate for your platform.
python -m pip install -e ".[dev]"
cmake -S core -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
ctest --test-dir build --output-on-failure
python -m pytest -v
python -m ruff check --select E9,F63,F7,F82 .
python -m pip wheel --no-deps . --wheel-dir build/wheels
```

## Synthetic experiment

```sh
python sim/run_benchmark.py --scenario rotor_degradation --agents 5 --steps 25 --seed 42
python -m sim.run_benchmark --topology ring --packet-loss 0.3 --delay-steps 2 --authenticated
python -m sim.evaluate_hive --seeds 5 --populations shared mixed
```

The scenarios are eight-dimensional vectors, not simulated aircraft faults. Agents encounter targets at staggered times and observe independent Gaussian noise. In the `shared` population all targets match; in `mixed`, odd-numbered agents have the opposite vector; before onset their true target is zero. In hive mode, active agents encode frames and broadcast to neighbors in memory, including nodes before their onset. The topology can be a full mesh or ring, with simulated independent per-link loss and fixed delay. Frames are generated after local updates and delivered in sender order. Both modes use the same random seed and observations; the link uses a separate pseudorandom generator. The base binary [protocol](docs/protocol.md) is unauthenticated; `--authenticated` exercises an optional HMAC envelope with **public simulation-only keys**, not real security. There is no network transport.

The optional `--selective` rule requires a minimum number of local updates and limits peer/local RMSE before blending. This is an experimental heuristic that can block useful sharing and does not establish compatibility or safety. See [the experiment notes](docs/hive-evaluation.md).

The reported metric is the **mean of each agent's final RMSE**, computed against its noise-free target after local adaptation and any peer merges. A positive relative change means a lower RMSE than the solo run. The metric can also reveal harm from sharing before a disturbance occurs. Results depend on the scenario, seed, number of agents, and steps; they do not establish flight performance, stability, or benefits under realistic networking or different agent disturbances.

## Vertical dynamics experiment

```sh
python -m sim.run_vertical --fault-time 3 --fault-efficiency 0.4 --seed 42 --csv trace.csv
python -m sim.run_vertical --fault-efficiency 1 --accel-bias -1 --wind-force -0.5 --assumed-mass 1.1
```

This compares a baseline, an aggregate-efficiency controller and an online neural residual controller in an idealized, one-dimensional model. It emits JSON metrics and optionally a CSV trace. It is **not** a full quadrotor model or a flight-ready controller. The model equations, controller assumptions, metrics and limitations are detailed in [the vertical model documentation](docs/vertical-model.md).

Compare several seeds and fault levels (JSON on stdout):

```sh
python -m sim.evaluate --seeds 5 --efficiencies 0.4 0.7 1.0
```

Results are descriptive, not a safety or statistical certification. In particular, the no-fault case can expose harm from noisy adaptation.

## 3D quadrotor experiment

```sh
python -m sim.run_quad3d --seeds 5
```

The simulation compares baseline and experimental adaptive attitude/altitude control under healthy, wind, rotor-fault and combined scenarios. Horizontal position feedback uses idealized position and velocity measurements; runs can still leave the illustrative envelope. See [3D model details and limitations](docs/quad3d.md).

## Integrated multi-agent simulation

```sh
python -m sim.run_integrated --library build/libhivemorph_c_api.so --seeds 5
python -m sim.run_integrated --library build/libhivemorph_c_api.so --seeds 5 --spectral --attack-count 1 --attack-type inverted
python -m sim.run_integrated --library build/libhivemorph_c_api.so --seeds 5 --agents 1 --scenario healthy
python -m sim.run_integrated --library build/libhivemorph_c_api.so --seeds 5 --agents 1 --scenario rotor --fault-rotor 0
```

The Linux examples compare baseline, solo-adaptive and hive modes, including single-agent healthy and rotor-fault scenarios. The heterogeneous default uses a shared wind and simulated loss, variable delay and reordering. The robust mode sends a typed wind vector with validity masks; the spectral mode sends typed raw force residuals, which can contain fault-related signals. Rotor-health states and the C++ legacy latent remain local. The C++ core supplies diagnostics and a valid-sample broadcast gate, not flight control. HMAC keys are public simulation-only keys. See [the integrated pipeline](docs/integrated-pipeline.md) for semantics, paired healthy/heterogeneous/degraded-network results, and limitations. In the current paired benchmark healthy fallback removes the observed nominal regression, while a smaller altitude regression remains under heterogeneous faults; neither absence of negative transfer nor flight safety is established.

## Reproducible integrated demo

After the CMake build, run:

```sh
python -m scripts.run_mvp_demo --library build/libhivemorph_c_api.so --output build/mvp-demo --seeds 2
```

This runs the paired 3D/C++/authenticated-hive benchmark and records actual simulated IMU-style samples from separate flights. It validates and converts them, replays each into a fresh native core, and writes `report.json`, `report.md`, `synthetic_imu.csv` and `world_telemetry.csv`. It is offline and never connects to hardware. The adapter accepts explicitly normalized FLU/ENU CSV, not raw MAVLink; commands are not assumed to be motor states. See [telemetry](docs/telemetry.md). Healthy regression and negative transfer remain unresolved in general; see [spectral evaluation](docs/spectral-filter.md) for false positives and adversarial limitations.

### Offline 3D replay

The demo also emits a schema 1.0 `replay_trace` in `report.json` and a standalone
`replay.html`; open the HTML locally in a WebGL2-capable browser, or import a
local report or trace using the file picker. Drag to orbit, use the wheel to
zoom, and use the timeline to inspect synchronized diagnostics. No CDN or
server is required. `--no-replay` skips collection and export; use `--hybrid`
to record the shear scenario with experimental RBF diagnostics. In robust mode
or before the hybrid filter has data, RBF fields and anchors can be empty. The
field shows receiver 0's leave-one-owner-out acceleration estimate, **not** wind
velocity. Truth is isolated under `visualization_ground_truth`, solely for
visualization; links denote accepted authenticated simulation messages, not
verified identity or real network security. See [spectral/RBF evaluation](docs/spectral-rbf-field.md)
for the actual measured results and the unresolved lookahead and negative-transfer
limitations. These experiments are not flight validation.

## Offline telemetry

```sh
python -m telemetry.from_sim sample.csv --fault-time 1
python -m telemetry.evaluate sample.csv --train-fraction 0.7
```

The exporter generates synthetic data. The evaluator trains on a chronological prefix and reports frozen-model errors on the suffix. The [telemetry contract](docs/telemetry.md) specifies required units, synchronization and gravity compensation; arbitrary flight logs cannot be used without appropriate preprocessing. This is offline research, not flight validation.

## Prototype boundaries

- The C++ update assumes normalized motor commands, uses simplified mixing and gravity relationships, and does not account for vehicle geometry, mass, sensor frames, or dynamics. Its numeric bounds are defensive defaults, **not flight safety limits**. The `update_checked` API reports invalid samples, initialization and updates separately; the legacy `update` returns zero for the first two cases. After a gap or rejected sample, callers must reset or provide a time delta that covers the interval since the last accepted sample.
- Python validates vector dimensions, finite values, frame contents and blend parameters before modifying state. The base frame has no authentication; the optional HMAC envelope checks possession of a configured key, but has no production key management or replay protection across restarts. Neither establishes flight safety.
- Neither implementation provides a safety case, actuator failsafe, real-time guarantees, or secure distributed consensus. Do not connect compensation outputs to a vehicle.

## Layout

| Path | Purpose |
| --- | --- |
| `core/` | Experimental local C++ estimator, C ABI, ctypes wrapper and CTest executables |
| `hive/` | Python quantization, binary frame codec and in-memory state blending |
| `models/` | Experimental online neural residual predictor |
| `sim/` | Synthetic vector and vertical dynamics experiments |
| `telemetry/` | Offline vertical telemetry validation and time-split evaluation |
| `tests/` | Python tests |
| `docs/plan.md` | Development priorities and remaining work |

## Contributing

Contributions are welcome. Please include tests and describe assumptions, limitations and edge cases. Changes affecting control or communication should include a validation strategy; passing the existing tests is not evidence of flight readiness.

## License

[Apache License 2.0](LICENSE).
