"""Synthetic vector experiment, not a flight dynamics simulator."""

from __future__ import annotations

import argparse
import hashlib
import math
import random
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from hive.auth import AuthenticatedPeerInbox, encode_authenticated
from hive.consensus import HiveNode
from hive.policy import SelectivePolicy
from hive.protocol import MAX_PEERS, SYNTHETIC_VECTOR_SCHEMA, Message, PeerInbox, encode

SCENARIOS: dict[str, list[float]] = {
    "rotor_degradation": [0.35, -0.20, 0.15, -0.45, -0.30, 0.05, 0.05, 0.05],
    "cg_shift": [0.40, 0.25, -0.05, -0.10, -0.15, 0.15, 0.10, -0.10],
    "wind_shear": [-0.50, 0.30, 0.20, -0.25, 0.10, 0.10, -0.10, -0.10],
}


def run_simulation(scenario: str, num_agents: int, steps: int, use_hive: bool, *, seed: int = 42,
                   packet_loss: float = 0.0, delay_steps: int = 0, topology: str = "full",
                   authenticated: bool = False, population: str = "shared",
                   selective: bool = False, min_local_updates: int = 3, max_peer_rmse: float = 0.15) -> float:
    """Return mean per-agent RMSE after the final local update and peer merges.

    Before onset each agent's true target is zero; afterward it is either the
    shared vector or its sign-flipped version for odd agents in a mixed population.
    Encoded peer frames have independent per-link loss and a fixed delivery delay.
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
    if type(authenticated) is not bool or type(selective) is not bool:
        raise ValueError("authenticated and selective must be bools")
    if population not in ("shared", "mixed"):
        raise ValueError("population must be shared or mixed")
    policy = SelectivePolicy(min_local_updates, max_peer_rmse) if selective else None
    if topology not in ("full", "ring"):
        raise ValueError("topology must be full or ring")
    rng = random.Random(seed)
    link_rng = random.Random(seed ^ 0x48564D50)
    target = SCENARIOS[scenario]
    dim = len(target)
    targets = [[-v if population == "mixed" and idx % 2 else v for v in target]
               for idx in range(num_agents)]
    nodes = [HiveNode(agent_id=f"uav-{idx}", latent=[0.0] * dim) for idx in range(num_agents)]

    if topology == "full":
        neighbor_indices = [set(range(num_agents)) - {i} for i in range(num_agents)]
    else:
        neighbor_indices = [{(i - 1) % num_agents, (i + 1) % num_agents} - {i}
                            for i in range(num_agents)]
    # Public, deterministic keys are exclusively for exercising the code in
    # this simulation. They do not protect real messages and must not be reused.
    demo_keys = {node.agent_id: hashlib.sha256(
        ("simulation-only-public-key:" + node.agent_id).encode("ascii")).digest() for node in nodes}
    if use_hive and authenticated:
        inboxes = [AuthenticatedPeerInbox(node,
                    peer_keys={nodes[i].agent_id: demo_keys[nodes[i].agent_id] for i in neighbor_indices[idx]},
                    schema=SYNTHETIC_VECTOR_SCHEMA, policy=policy) for idx, node in enumerate(nodes)]
    elif use_hive:
        inboxes = [PeerInbox(node, allowed_senders={nodes[i].agent_id for i in neighbor_indices[idx]},
                             schema=SYNTHETIC_VECTOR_SCHEMA, policy=policy) for idx, node in enumerate(nodes)]
    else:
        inboxes = []
    pending: dict[int, list[tuple[int, bytes]]] = {}
    for step in range(steps):
        packets: list[tuple[int, bytes]] = []
        for idx, node in enumerate(nodes):
            if step >= idx * 4:
                node.adapt_local([v + rng.gauss(0.0, 0.02) for v in targets[idx]])
                if use_hive:
                    message = Message(SYNTHETIC_VECTOR_SCHEMA, step, node.broadcast())
                    frame = encode_authenticated(message, key=demo_keys[node.agent_id]) if authenticated else encode(message)
                    packets.append((idx, frame))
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
        truth = targets[idx] if steps - 1 >= idx * 4 else [0.0] * dim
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
    parser.add_argument("--authenticated", action="store_true", help="exercise HMAC with public simulation-only keys")
    parser.add_argument("--population", choices=("shared", "mixed"), default="shared")
    parser.add_argument("--selective", action="store_true", help="require local observations and peer agreement")
    parser.add_argument("--min-local-updates", type=positive_int, default=3)
    parser.add_argument("--max-peer-rmse", type=float, default=0.15)
    args = parser.parse_args()
    try:
        solo_rmse = run_simulation(args.scenario, args.agents, args.steps, False, seed=args.seed,
                                   packet_loss=args.packet_loss, delay_steps=args.delay_steps, topology=args.topology, authenticated=args.authenticated, population=args.population,
                                   selective=args.selective, min_local_updates=args.min_local_updates,
                                   max_peer_rmse=args.max_peer_rmse)
        hive_rmse = run_simulation(args.scenario, args.agents, args.steps, True, seed=args.seed,
                                   packet_loss=args.packet_loss, delay_steps=args.delay_steps, topology=args.topology, authenticated=args.authenticated, population=args.population,
                                   selective=args.selective, min_local_updates=args.min_local_updates,
                                   max_peer_rmse=args.max_peer_rmse)
    except ValueError as exc:
        parser.error(str(exc))
    improvement = ((solo_rmse - hive_rmse) / solo_rmse) * 100.0 if solo_rmse > 0 else 0.0
    print(f"Scenario: {args.scenario} | Agents: {args.agents} | Steps: {args.steps} | Seed: {args.seed} | Loss: {args.packet_loss} | Delay: {args.delay_steps} | Topology: {args.topology} | HMAC simulation: {args.authenticated} | Population: {args.population} | Selective: {args.selective}")
    print(f"  Solo mean final per-agent RMSE: {solo_rmse:.4f}")
    print(f"  Hive mean final per-agent RMSE: {hive_rmse:.4f}")
    print(f"  Relative change in RMSE       : {improvement:+.1f}% (positive is better)")


if __name__ == "__main__":
    main()
