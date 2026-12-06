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
from hive.protocol import MAX_PEERS, Message, PeerInbox, SYNTHETIC_VECTOR_SCHEMA, encode

SCENARIOS: dict[str, list[float]] = {
    "rotor_degradation": [0.35, -0.20, 0.15, -0.45, -0.30, 0.05, 0.05, 0.05],
    "cg_shift": [0.40, 0.25, -0.05, -0.10, -0.15, 0.15, 0.10, -0.10],
    "wind_shear": [-0.50, 0.30, 0.20, -0.25, 0.10, 0.10, -0.10, -0.10],
}


def run_simulation(scenario: str, num_agents: int, steps: int, use_hive: bool, *, seed: int = 42,
                   packet_loss: float = 0.0, delay_steps: int = 0, topology: str = "full") -> float:
    """Return mean per-agent RMSE after the final local update and peer merges.

    Before onset each agent's true target is zero; afterward it is the shared,
    noise-free scenario vector. Observations used to adapt are noisy. Encoded
    peer frames have independent per-link loss and a fixed delivery delay.
    """
    if scenario not in SCENARIOS:
        raise ValueError(f"unknown scenario: {scenario}")
    if type(num_agents) is not int or not 1 <= num_agents <= MAX_PEERS + 1:
        raise ValueError(f"num_agents must be between 1 and {MAX_PEERS + 1}")
    if type(steps) is not int or steps < 1:
        raise ValueError("steps must be a positive integer")
    if not math.isfinite(packet_loss) or not 0 <= packet_loss <= 1:
        raise ValueError("packet_loss must be between 0 and 1")
    if type(delay_steps) is not int or not 0 <= delay_steps <= 1000:
        raise ValueError("delay_steps must be an integer between 0 and 1000")
    if topology not in ("full", "ring"):
        raise ValueError("topology must be full or ring")
    rng = random.Random(seed)
    link_rng = random.Random(seed ^ 0x48564D50)
    target = SCENARIOS[scenario]
    dim = len(target)
    nodes = [HiveNode(agent_id=f"uav-{idx}", latent=[0.0] * dim) for idx in range(num_agents)]

    if topology == "full":
        neighbor_indices = [set(range(num_agents)) - {i} for i in range(num_agents)]
    else:
        neighbor_indices = [{(i - 1) % num_agents, (i + 1) % num_agents} - {i}
                            for i in range(num_agents)]
    inboxes = [PeerInbox(node, allowed_senders={nodes[i].agent_id for i in neighbor_indices[idx]},
                         schema=SYNTHETIC_VECTOR_SCHEMA)
               for idx, node in enumerate(nodes)] if use_hive else []
    pending: dict[int, list[tuple[int, bytes]]] = {}
    for step in range(steps):
        packets: list[tuple[int, bytes]] = []
        for idx, node in enumerate(nodes):
            if step >= idx * 4:
                node.adapt_local([v + rng.gauss(0.0, 0.02) for v in target])
                if use_hive:
                    packets.append((idx, encode(Message(SYNTHETIC_VECTOR_SCHEMA, step, node.broadcast()))))
        if use_hive:
            delivery_step = step + delay_steps
            if delivery_step < steps:
                pending.setdefault(delivery_step, []).extend(packets)
            for sender_idx, packet in pending.pop(step, []):
                for receiver_idx in range(num_agents):
                    if sender_idx in neighbor_indices[receiver_idx] and link_rng.random() >= packet_loss:
                        inboxes[receiver_idx].receive(packet)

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
    parser.add_argument("--packet-loss", type=float, default=0.0, help="per-link loss probability, 0–1")
    parser.add_argument("--delay-steps", type=int, default=0, help="fixed delivery delay in steps")
    parser.add_argument("--topology", choices=("full", "ring"), default="full")
    args = parser.parse_args()
    try:
        solo_rmse = run_simulation(args.scenario, args.agents, args.steps, False, seed=args.seed,
                                   packet_loss=args.packet_loss, delay_steps=args.delay_steps, topology=args.topology)
        hive_rmse = run_simulation(args.scenario, args.agents, args.steps, True, seed=args.seed,
                                   packet_loss=args.packet_loss, delay_steps=args.delay_steps, topology=args.topology)
    except ValueError as exc:
        parser.error(str(exc))
    improvement = ((solo_rmse - hive_rmse) / solo_rmse) * 100.0 if solo_rmse > 0 else 0.0
    print(f"Scenario: {args.scenario} | Agents: {args.agents} | Steps: {args.steps} | Seed: {args.seed} | Loss: {args.packet_loss} | Delay: {args.delay_steps} | Topology: {args.topology}")
    print(f"  Solo mean final per-agent RMSE: {solo_rmse:.4f}")
    print(f"  Hive mean final per-agent RMSE: {hive_rmse:.4f}")
    print(f"  Relative change in RMSE       : {improvement:+.1f}% (positive is better)")


if __name__ == "__main__":
    main()
