# HiveMorph

[![License](https://img.shields.io/badge/license-Apache%202.0-blue.svg)](LICENSE)
[![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C.svg)](core/CMakeLists.txt)
[![Python](https://img.shields.io/badge/Python-3.11%2B-3776AB.svg)](pyproject.toml)
[![Status](https://img.shields.io/badge/status-active%20development-brightgreen.svg)](#roadmap)

**Open-source framework for self-modeling autonomous UAVs powered by a decentralized hive neural architecture.**

HiveMorph enables drones to continuously infer and update their own physical dynamics model in flight—adapting to asymmetric payloads, motor degradation, or structural damage—while sharing compact neural adaptation states across a peer-to-peer swarm without relying on a central ground server.

---

## Why HiveMorph?

Conventional open-source flight stacks depend on static airframe configurations and manual PID tuning. When a drone's physical properties change mid-mission (e.g., payload drop, bent propeller, thrust loss, or battery shift), control performance degrades rapidly. Meanwhile, academic work on robotic self-modeling and swarm intelligence rarely ships as reproducible, hardware-friendly code.

HiveMorph bridges this gap with two core primitives:

1. **Real-Time Neural Self-Modeling** — Estimates residual kinematics and dynamics directly from high-frequency IMU, actuator, and ESC telemetry, continuously recalibrating the vehicle's internal state representation.
2. **Decentralized Hive Neural Mesh** — Nodes exchange quantized latent adaptation vectors over a peer-to-peer gossip layer. When one UAV learns to stabilize under a specific disturbance (such as wind shear or localized turbulence), neighboring agents integrate that prior immediately.

---

## Key Features

- **Online Dynamics Adaptation:** Residual neural dynamics layer running alongside baseline flight controllers without requiring offline system identification.
- **Zero-Coordinator Swarm Consensus:** Peer-to-peer latent state synchronization designed for intermittent links and constrained bandwidth.
- **Deterministic Embedded Core:** C++20 runtime (`core/`) built with fixed-size buffers and no dynamic memory allocation in the inner control loop.
- **Fault-Injection Benchmark Suite:** Reproducible multi-agent simulation scenarios (`sim/`) testing rotor degradation, center-of-gravity shifts, and communication dropouts.
- **Hardware-Agnostic Bridge:** Modular transport abstraction designed to interface with MAVLink-compatible stacks (PX4 / ArduPilot) and companion computers.

---

## System Pipeline

1. **Telemetry Ingestion** — Reads synchronized IMU, angular rates, motor RPM, and control setpoints.
2. **Self-Model Inference** — Predicts expected state transition and computes the physical residual error against observed motion.
3. **Online Latent Update** — Updates the compact morphology/dynamics embedding to capture current airframe health and load.
4. **Adaptive Control Mixing** — Injects compensated control allocations into the baseline flight controller.
5. **Hive State Gossip** — Broadcasts compressed adaptation priors to neighboring UAVs and merges incoming peer vectors via confidence-weighted consensus.

---

## Repository Layout

| Directory | Purpose |
| :--- | :--- |
| `core/` | Real-time C++20 self-modeling runtime and transport interfaces |
| `hive/` | Decentralized swarm consensus, gossip transport, and latent codecs |
| `models/` | Neural self-modeling networks and ONNX export utilities |
| `sim/` | Multi-agent simulation environments and fault-injection benchmarks |
| `docs/` | Architecture notes, mathematical formulation, and protocol specs |
| `tests/` | Unit tests for dynamics estimators, codecs, and swarm convergence |

---

## Getting Started

### Prerequisites

- **C++20 compiler** (GCC 12+, Clang 15+, or MSVC 2022) and **CMake 3.22+**
- **Python 3.11+**

### Clone and Setup

    git clone https://github.com/luizhlessa14/hivemorph.git
    cd hivemorph
    python -m venv .venv
    pip install -e ".[dev]"

### Build Embedded Core (C++)

    cmake -S core -B build -DCMAKE_BUILD_TYPE=Release
    cmake --build build --parallel
    ctest --test-dir build --output-on-failure

### Run a Fault-Injection Simulation

    python sim/run_benchmark.py --scenario rotor_degradation --agents 5

---

## Roadmap

- [ ] **v0.1 — Core Foundation:** Baseline rigid-body residual estimator, synthetic fault scenarios, and single-agent self-modeling loop.
- [ ] **v0.2 — Hive Mesh Protocol:** Quantized latent vector codec, peer-to-peer gossip layer, and multi-agent convergence tests.
- [ ] **v0.3 — Embedded Runtime:** C++20 inference bridge (ONNX Runtime / quantized weights) with strict latency budgets.
- [ ] **v0.4 — SITL & Hardware Bridge:** MAVLink integration for PX4/ArduPilot Software-in-the-Loop and companion board validation.

---

## Contributing

Contributions are welcome—whether in control theory, embedded C++ optimization, swarm networking, or simulation scenarios.

1. Fork the repository and create a feature branch.
2. Add or update unit tests covering your changes.
3. Open a Pull Request describing the motivation, benchmarks, and edge cases considered.

---

## License

Licensed under the [Apache License 2.0](LICENSE).
