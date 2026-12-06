"""Paired synthetic swarm comparisons; not a flight or network security test."""
from __future__ import annotations

import argparse
import json
import statistics

from hive.policy import SelectivePolicy
from sim.run_benchmark import SCENARIOS, run_simulation


def evaluate(*, seeds: list[int], scenario: str = "rotor_degradation", agents: int = 5,
             steps: int = 25, populations: tuple[str, ...] = ("shared", "mixed"),
             topology: str = "full", packet_loss: float = 0.0, delay_steps: int = 0,
             authenticated: bool = False, min_local_updates: int = 3,
             max_peer_rmse: float = 0.15) -> dict:
    """Return per-seed results and paired descriptive statistics per population."""
    if not 1 <= len(seeds) <= 100 or any(type(seed) is not int for seed in seeds) or len(set(seeds)) != len(seeds):
        raise ValueError("seeds must contain 1–100 unique integers")
    if type(agents) is not int or not 1 <= agents <= 64:
        raise ValueError("agents must be an integer in [1, 64]")
    if type(steps) is not int or not 1 <= steps <= 10000:
        raise ValueError("steps must be an integer in [1, 10000]")
    if not populations or len(populations) > 2 or len(set(populations)) != len(populations) or any(p not in ("shared", "mixed") for p in populations):
        raise ValueError("populations must contain unique shared and/or mixed values")
    if len(seeds) * len(populations) * agents * agents * steps > 20_000_000:
        raise ValueError("evaluation budget exceeded; reduce seeds, agents or steps")
    SelectivePolicy(min_local_updates, max_peer_rmse)
    groups = []
    for population in populations:
        runs = []
        for seed in seeds:
            options = {"scenario": scenario, "num_agents": agents, "steps": steps, "seed": seed,
                           "population": population, "topology": topology, "packet_loss": packet_loss,
                           "delay_steps": delay_steps, "authenticated": authenticated,
                           "min_local_updates": min_local_updates, "max_peer_rmse": max_peer_rmse}
            solo = run_simulation(**options, use_hive=False)
            always = run_simulation(**options, use_hive=True)
            selective = run_simulation(**options, use_hive=True, selective=True)
            runs.append({"seed": seed, "solo_rmse": solo, "always_rmse": always, "selective_rmse": selective})
        summary = {}
        for mode in ("solo", "always", "selective"):
            results = [row[f"{mode}_rmse"] for row in runs]
            summary[mode] = {"mean_rmse": statistics.mean(results), "population_std": statistics.pstdev(results)}
            if mode != "solo":
                summary[mode]["lower_than_solo_count"] = sum(row[f"{mode}_rmse"] < row["solo_rmse"] for row in runs)
        groups.append({"population": population, "summary": summary, "runs": runs})
    return {"warning": "Synthetic vector experiment; not flight or security validation.",
            "settings": {"seeds": seeds, "scenario": scenario, "agents": agents, "steps": steps,
                         "topology": topology, "packet_loss": packet_loss, "delay_steps": delay_steps,
                         "authenticated": authenticated, "min_local_updates": min_local_updates,
                         "max_peer_rmse": max_peer_rmse}, "groups": groups}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", type=int, default=5, help="number of consecutive seeds, 1–100")
    parser.add_argument("--seed-start", type=int, default=0)
    parser.add_argument("--scenario", choices=tuple(SCENARIOS), default="rotor_degradation")
    parser.add_argument("--agents", type=int, default=5)
    parser.add_argument("--steps", type=int, default=25)
    parser.add_argument("--populations", nargs="+", choices=("shared", "mixed"), default=["shared", "mixed"])
    parser.add_argument("--topology", choices=("full", "ring"), default="full")
    parser.add_argument("--packet-loss", type=float, default=0.0)
    parser.add_argument("--delay-steps", type=int, default=0)
    parser.add_argument("--authenticated", action="store_true", help="HMAC with public simulation-only keys")
    parser.add_argument("--min-local-updates", type=int, default=3)
    parser.add_argument("--max-peer-rmse", type=float, default=0.15)
    args = parser.parse_args()
    if not 1 <= args.seeds <= 100:
        parser.error("--seeds must be between 1 and 100")
    try:
        result = evaluate(seeds=list(range(args.seed_start, args.seed_start + args.seeds)),
                          scenario=args.scenario, agents=args.agents, steps=args.steps,
                          populations=tuple(args.populations), topology=args.topology,
                          packet_loss=args.packet_loss, delay_steps=args.delay_steps,
                          authenticated=args.authenticated, min_local_updates=args.min_local_updates,
                          max_peer_rmse=args.max_peer_rmse)
    except ValueError as exc:
        parser.error(str(exc))
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
