# HiveMorph

[![License](https://img.shields.io/badge/license-Apache%202.0-blue.svg)](LICENSE)
[![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C.svg)](core/CMakeLists.txt)
[![Python](https://img.shields.io/badge/Python-3.11%2B-3776AB.svg)](pyproject.toml)

HiveMorph is an **early research prototype** exploring local adaptation and sharing of compact state vectors between UAV-like agents. It is not a flight controller and must not be used to control a real aircraft. The model, safety behavior, and communication security have not been validated for flight.

## What is implemented

- A small C++20 residual estimator with a fixed-size eight-element state and an illustrative motor compensation function. This is a heuristic, not a neural network or a validated physical model.
- Python functions for per-vector int8 quantization and confidence-weighted, in-memory blending. Packets are Python objects, not a wire format, and there is no transport, authentication, replay protection, or peer compatibility check.
- A synthetic vector experiment comparing local learning with in-memory sharing, and tests for both implementations.

The C++ and Python implementations are independent; no binding, transport, or flight-stack integration connects them. There is no MAVLink bridge, SITL integration, neural inference, real-world fault identification, or physics-based multi-agent simulator yet. See [the development plan](docs/plan.md).

## Getting started

Requires Python 3.11+, CMake 3.22+, and a C++20 compiler.

```sh
python -m venv .venv
# Activate the environment using the command appropriate for your platform.
python -m pip install -e ".[dev]"
python -m pytest -v
cmake -S core -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
ctest --test-dir build --output-on-failure
```

## Synthetic experiment

```sh
python sim/run_benchmark.py --scenario rotor_degradation --agents 5 --steps 25 --seed 42
```

The scenarios are eight-dimensional vectors, not simulated aircraft faults. Agents encounter the same true vector at staggered times and observe independent Gaussian noise; before onset their true target is zero. In hive mode, active agents broadcast to all nodes in memory, including nodes before their onset. Packets are generated after local updates and applied in node order. Both modes use the same random seed and observations.

The reported metric is the **mean of each agent's final RMSE**, computed against its noise-free target after local adaptation and any peer merges. A positive relative change means a lower RMSE than the solo run. The metric can also reveal harm from sharing before a disturbance occurs. Results depend on the scenario, seed, number of agents, and steps; they do not establish flight performance, stability, or benefits under realistic networking or different agent disturbances.

## Prototype boundaries

- The C++ update assumes normalized motor commands, uses simplified mixing and gravity relationships, and does not account for vehicle geometry, mass, sensor frames, or dynamics. Its numeric bounds are defensive defaults, **not flight safety limits**. Invalid telemetry is ignored and returns a zero residual, which is not distinguishable from a valid zero residual through the current API.
- Python validates vector dimensions, finite values, packet contents and blend parameters before modifying state. Its numerical bounds protect the experiment; they do not establish trust in received data.
- Neither implementation provides a safety case, actuator failsafe, real-time guarantees, or secure distributed consensus. Do not connect compensation outputs to a vehicle.

## Layout

| Path | Purpose |
| --- | --- |
| `core/` | Experimental C++ estimator, public header, and CTest executable |
| `hive/` | Python quantization and in-memory state blending |
| `sim/` | Synthetic vector experiment |
| `tests/` | Python tests |
| `docs/plan.md` | Development priorities and remaining work |

## Contributing

Contributions are welcome. Please include tests and describe assumptions, limitations and edge cases. Changes affecting control or communication should include a validation strategy; passing the existing tests is not evidence of flight readiness.

## License

[Apache License 2.0](LICENSE).
