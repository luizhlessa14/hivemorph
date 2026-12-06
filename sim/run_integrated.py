"""Integrated 3D/C++/authenticated-hive research benchmark. Never use for flight."""
from __future__ import annotations
import argparse
from dataclasses import asdict, dataclass
import hashlib
import json
import math
from pathlib import Path
import random
import statistics
from contextlib import ExitStack

from core.binding import CoreModel
from hive.consensus import HiveNode
from hive.wind import WindInbox, encode_wind
from sim.math3d import rotate
from sim.quad3d import QuadParams, hover_state, step
from sim.quad3d_control import ResidualEstimator3D, baseline_control


@dataclass(frozen=True)
class PipelineMetrics:
    wind_rmse_m_s2: float
    altitude_rmse_m: float
    health_rmse: float
    max_horizontal_drift_m: float
    core_updates: int
    core_invalid: int
    messages_sent: int
    messages_lost: int
    messages_delivered: int
    messages_accepted: int
    messages_stale: int
    messages_in_flight: int
    final_local_health: tuple
    final_core_latents: tuple
    final_shared_winds: tuple


def simulate(*, seed: int, use_hive: bool, library: str | Path | None = None, agents: int = 4,
             steps: int = 300, dt: float = 0.02, loss: float = 0.2,
             max_delay: int = 12, send_interval: int = 5) -> PipelineMetrics:
    """Run simultaneous heterogeneous agents with a shared environmental wind.

    The legacy C++ estimator is driven by each local IMU/command as diagnostics;
    its latent and each rotor-health estimate stay local and are never serialized.
    The simulated network uses public deterministic demonstration keys.
    """
    if type(seed) is not int or type(use_hive) is not bool:
        raise ValueError("seed must be an integer and use_hive must be boolean")
    if type(agents) is not int or not 2 <= agents <= 8:
        raise ValueError("agents must be an integer between 2 and 8")
    if type(steps) is not int or not 110 <= steps <= 2000:
        raise ValueError("steps must be an integer between 110 and 2000")
    if not math.isfinite(dt) or not 0.001 <= dt <= 0.05:
        raise ValueError("dt must be in [0.001, 0.05]")
    if not math.isfinite(loss) or not 0 <= loss <= 1:
        raise ValueError("loss must be in [0, 1]")
    if type(max_delay) is not int or not 0 <= max_delay <= 1000:
        raise ValueError("max_delay must be an integer in [0, 1000]")
    if type(send_interval) is not int or not 1 <= send_interval <= 100:
        raise ValueError("send_interval must be an integer in [1, 100]")

    p = QuadParams()
    ids = [f"uav-{i}" for i in range(agents)]
    # Public deterministic test keys. They provide no real network security.
    keys = {name: hashlib.sha256(("PUBLIC-SIMULATION-ONLY:" + name).encode()).digest() for name in ids}
    sensors = [random.Random(seed*1009 + i) for i in range(agents)]
    links = random.Random(seed ^ 0x48495645)
    states = [hover_state(p) for _ in ids]
    estimators = [ResidualEstimator3D(p, seed*101+i) for i in range(agents)]
    wind_nodes = [HiveNode(name, [0.,0.,0.], learning_rate=0.12) for name in ids]
    inboxes = [WindInbox(node, peer_keys={name: keys[name] for name in ids if name != node.agent_id})
               for node in wind_nodes] if use_hive else []
    gyro = [(0.001,-0.001,0.0005) for _ in ids]
    core_ready = [False] * agents
    pending: dict[int, list[tuple[int, bytes]]] = {}
    wind_truth = (0.4,-0.2,-0.6)  # N, same spatially uniform force for all agents.
    sent = lost = delivered = accepted = stale = core_updates = core_invalid = 0
    squared_wind = squared_alt = squared_health = 0.0
    count = 0

    with ExitStack() as stack:
        cores = [stack.enter_context(CoreModel(library)) for _ in ids]
        for tick in range(steps):
            event = tick >= 100
            true_wind = wind_truth if event else (0.,0.,0.)
            for i in range(agents):
                # Heterogeneous and strictly local: one healthy, the rest have different damaged rotors.
                local_efficiency = 1.0 if i % 4 == 0 else (0.75, 0.85, 0.60)[(i-1) % 3]
                true_health = tuple(local_efficiency if event and r == i % 4 else 1.0 for r in range(4))
                predicted_health = estimators[i].efficiency()
                wind_est = tuple(wind_nodes[i].latent)
                command, _ = baseline_control(p, states[i], gyro[i], predicted_health, wind_est)
                before = states[i]
                result = step(p, before, command, true_health, true_wind, dt)
                states[i] = result.state
                rng = sensors[i]
                gyro[i] = tuple(states[i].omega_rad_s[j] + (0.001,-0.001,0.0005)[j] + rng.gauss(0,0.0005) for j in range(3))
                accel = tuple(result.specific_force_body[j] + (0.02,-0.01,0.03)[j] + rng.gauss(0,0.02) for j in range(3))
                measured_world_specific = rotate(before.quaternion, accel)
                linear_accel = (measured_world_specific[0], measured_world_specific[1], measured_world_specific[2]-p.gravity_m_s2)
                core_result = cores[i].update(gyro[i], linear_accel, command, dt)
                core_invalid += core_result.status == -1
                core_updates += core_result.status == 1
                core_ready[i] = core_result.status == 1
                estimators[i].update(before, states[i].motor_speed, gyro[i], accel, dt)
                # Only local neural estimates of environmental acceleration enter this node.
                wind_nodes[i].adapt_local(list(estimators[i].wind_accel(states[i].motor_speed, states[i].velocity_m_s)))
                if event:
                    count += 1
                    squared_alt += (states[i].position_m[2]-1.0)**2
                    squared_wind += sum((wind_est[j]-true_wind[j]/p.mass_kg)**2 for j in range(3))/3
                    squared_health += sum((predicted_health[j]-true_health[j])**2 for j in range(4))/4
            if use_hive and tick % send_interval == 0:
                for sender, node in enumerate(wind_nodes):
                    # No broadcast on initialization or rejected local telemetry.
                    if not core_ready[sender]:
                        continue
                    frame = encode_wind(ids[sender], tick, node.latent, node.confidence, key=keys[ids[sender]])
                    for recipient in range(agents):
                        if recipient == sender:
                            continue
                        sent += 1
                        if links.random() < loss:
                            lost += 1
                        else:
                            due = tick + links.randint(0, max_delay)
                            pending.setdefault(due, []).append((recipient, frame))
            for recipient, frame in pending.pop(tick, []):
                delivered += 1
                if inboxes[recipient].receive(frame):
                    accepted += 1
                else:
                    stale += 1
        final_core = tuple(core.state()[0] for core in cores)
    return PipelineMetrics(math.sqrt(squared_wind/count), math.sqrt(squared_alt/count),
                           math.sqrt(squared_health/count),
                           max(math.hypot(*state.position_m[:2]) for state in states),
                           core_updates, core_invalid, sent, lost, delivered, accepted, stale,
                           sum(len(x) for x in pending.values()),
                           tuple(est.efficiency() for est in estimators), final_core,
                           tuple(tuple(node.latent) for node in wind_nodes))


def evaluate(*, seeds: list[int], library: str | Path | None = None, agents=4, steps=300,
             dt=0.02, loss=0.2, max_delay=12, send_interval=5) -> dict:
    if not seeds or len(seeds) > 20 or len(set(seeds)) != len(seeds) or any(type(s) is not int for s in seeds):
        raise ValueError("seeds must contain 1–20 unique integers")
    if len(seeds)*agents*agents*steps > 1_000_000:
        raise ValueError("evaluation budget exceeded")
    runs = []
    for seed in seeds:
        options = dict(seed=seed, library=library, agents=agents, steps=steps, dt=dt, loss=loss,
                       max_delay=max_delay, send_interval=send_interval)
        runs.append({"seed": seed, "solo": asdict(simulate(**options, use_hive=False)),
                     "hive": asdict(simulate(**options, use_hive=True))})
    summary = {}
    for mode in ("solo", "hive"):
        summary[mode] = {name: statistics.mean(run[mode][name] for run in runs)
                         for name in ("wind_rmse_m_s2", "altitude_rmse_m", "health_rmse", "max_horizontal_drift_m")}
    for metric in ("wind_rmse_m_s2", "altitude_rmse_m", "health_rmse", "max_horizontal_drift_m"):
        summary["hive"][f"runs_with_lower_{metric}"] = sum(
            run["hive"][metric] < run["solo"][metric] for run in runs)
    return {"warning": "Simulation only; public test keys, no real transport or flight validation.",
            "settings": {"seeds": seeds, "agents": agents, "steps": steps, "dt": dt, "loss": loss,
                         "max_delay_steps": max_delay, "send_interval_steps": send_interval,
                         "wind_force_n_after_step_100": [0.4,-0.2,-0.6]},
            "summary": summary, "runs": runs}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--library", type=Path, help="path to CMake-built C ABI shared library")
    parser.add_argument("--seeds", type=int, default=3)
    parser.add_argument("--seed-start", type=int, default=0)
    parser.add_argument("--agents", type=int, default=4)
    parser.add_argument("--steps", type=int, default=300)
    parser.add_argument("--dt", type=float, default=0.02)
    parser.add_argument("--loss", type=float, default=0.2)
    parser.add_argument("--max-delay", type=int, default=12)
    parser.add_argument("--send-interval", type=int, default=5)
    args = parser.parse_args()
    if not 1 <= args.seeds <= 20:
        parser.error("--seeds must be between 1 and 20")
    try:
        result = evaluate(seeds=list(range(args.seed_start,args.seed_start+args.seeds)), library=args.library,
                          agents=args.agents, steps=args.steps, dt=args.dt, loss=args.loss,
                          max_delay=args.max_delay, send_interval=args.send_interval)
    except (ValueError, RuntimeError) as exc:
        parser.error(str(exc))
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
