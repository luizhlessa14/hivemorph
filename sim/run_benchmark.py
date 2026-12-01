"""Multi-agent fault-injection benchmark comparing solo vs. hive adaptation."""

from __future__ import annotations

import argparse
import random
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from hive.consensus import HiveNode

SCENARIOS: dict[str, list[float]] = {
    "rotor_degradation": [0.35, -0.20, 0.15, -0.45, -0.30, 0.05, 0.05, 0.05],
    "cg_shift": [0.40, 0.25, -0.05, -0.10, -0.15, 0.15, 0.10, -0.10],
    "wind_shear": [-0.50, 0.30, 0.20, -0.25, 0.10, 0.10, -0.10, -0.10],
}


def run_simulation(scenario: str, num_agents: int, steps: int, use_hive: bool) -> float:
    rng = random.Random(42)
    base_disturbance = SCENARIOS[scenario]
    dim = len(base_disturbance)

    nodes = [
        HiveNode(agent_id=f"uav-{idx}", latent=[0.0] * dim)
        for idx in range(num_agents)
    ]

    final_errors: list[float] = []
    for step in range(steps):
        packets = []
        step_errors = []
        for idx, node in enumerate(nodes):
            # Agent 0 encounters the disturbance immediately; peers enter progressively.
            onset = idx * 4
            if step >= onset:
                noisy_target = [v + rng.gauss(0.0, 0.02) for v in base_disturbance]
                err = node.adapt_local(noisy_target)
            else:
                err = (sum(v * v for v in base_disturbance) / dim) ** 0.5
            step_errors.append(err)
            if use_hive and step >= onset:
                packets.append(node.broadcast())

        if use_hive and packets:
            for node in nodes:
                for pkt in packets:
                    node.merge_peer(pkt)

        if step == steps - 1:
            final_errors = step_errors

    return sum(final_errors) / len(final_errors)


def main() -> None:
    parser = argparse.ArgumentParser(description="Run HiveMorph fault-injection benchmark.")
    parser.add_argument(
        "--scenario",
        choices=tuple(SCENARIOS.keys()),
        default="rotor_degradation",
    )
    parser.add_argument("--agents", type=int, default=5)
    parser.add_argument("--steps", type=int, default=25)
    args = parser.parse_args()

    solo_rmse = run_simulation(args.scenario, args.agents, args.steps, use_hive=False)
    hive_rmse = run_simulation(args.scenario, args.agents, args.steps, use_hive=True)
    improvement = ((solo_rmse - hive_rmse) / solo_rmse) * 100.0 if solo_rmse > 0 else 0.0

    print(f"Scenario: {args.scenario} | Agents: {args.agents} | Steps: {args.steps}")
    print(f"  Solo Self-Model final RMSE : {solo_rmse:.4f}")
    print(f"  Hive Neural Mesh final RMSE: {hive_rmse:.4f}")
    print(f"  Convergence gain           : {improvement:.1f}%")


if __name__ == "__main__":
    main()
