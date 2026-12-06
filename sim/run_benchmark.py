"""Synthetic vector experiment, not a flight dynamics simulator."""

from __future__ import annotations

import argparse
import math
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


def run_simulation(scenario: str, num_agents: int, steps: int, use_hive: bool, *, seed: int = 42) -> float:
    """Return mean per-agent RMSE after the final local update and peer merges.

    Before onset each agent's true target is zero; afterward it is the shared,
    noise-free scenario vector. Observations used to adapt are noisy.
    """
    if scenario not in SCENARIOS:
        raise ValueError(f"unknown scenario: {scenario}")
    if num_agents < 1 or steps < 1:
        raise ValueError("num_agents and steps must be positive")
    rng = random.Random(seed)
    target = SCENARIOS[scenario]
    dim = len(target)
    nodes = [HiveNode(agent_id=f"uav-{idx}", latent=[0.0] * dim) for idx in range(num_agents)]

    for step in range(steps):
        packets = []
        for idx, node in enumerate(nodes):
            if step >= idx * 4:
                node.adapt_local([v + rng.gauss(0.0, 0.02) for v in target])
                if use_hive:
                    packets.append(node.broadcast())
        if use_hive:
            for node in nodes:
                for packet in packets:
                    node.merge_peer(packet)

    errors = []
    for idx, node in enumerate(nodes):
        truth = target if steps - 1 >= idx * 4 else [0.0] * dim
        errors.append(math.hypot(*(v - t for v, t in zip(node.latent, truth))) / math.sqrt(dim))
    return sum(errors) / len(errors)


def positive_int(value: str) -> int:
    try:
        result = int(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("must be a positive integer") from exc
    if result < 1:
        raise argparse.ArgumentTypeError("must be a positive integer")
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description="Run a synthetic HiveMorph vector experiment (not a flight simulation).")
    parser.add_argument("--scenario", choices=tuple(SCENARIOS), default="rotor_degradation")
    parser.add_argument("--agents", type=positive_int, default=5)
    parser.add_argument("--steps", type=positive_int, default=25)
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()
    solo_rmse = run_simulation(args.scenario, args.agents, args.steps, False, seed=args.seed)
    hive_rmse = run_simulation(args.scenario, args.agents, args.steps, True, seed=args.seed)
    improvement = ((solo_rmse - hive_rmse) / solo_rmse) * 100.0 if solo_rmse > 0 else 0.0
    print(f"Scenario: {args.scenario} | Agents: {args.agents} | Steps: {args.steps} | Seed: {args.seed}")
    print(f"  Solo mean final per-agent RMSE: {solo_rmse:.4f}")
    print(f"  Hive mean final per-agent RMSE: {hive_rmse:.4f}")
    print(f"  Relative change in RMSE       : {improvement:+.1f}% (positive is better)")


if __name__ == "__main__":
    main()
