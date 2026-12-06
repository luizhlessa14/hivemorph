"""Batch evaluation of the vertical-only simulation, not a flight-readiness test."""
from __future__ import annotations

import argparse
from dataclasses import asdict
import json
import statistics

from sim.vertical import Experiment, Vehicle, simulate


def evaluate(*, seeds: list[int], efficiencies: list[float], duration_s: float = 12.0,
             fault_time_s: float = 3.0, dt_s: float = 0.01,
             accel_noise_std: float = 0.1) -> dict:
    """Return per-seed metrics and descriptive statistics, grouped by fault level."""
    if not 1 <= len(seeds) <= 100 or any(type(seed) is not int for seed in seeds):
        raise ValueError("provide between 1 and 100 integer seeds")
    if len(set(seeds)) != len(seeds):
        raise ValueError("seeds must be unique")
    if not 1 <= len(efficiencies) <= 10:
        raise ValueError("provide between 1 and 10 fault efficiencies")
    vehicle = Vehicle()
    groups = []
    for efficiency in efficiencies:
        runs = []
        for seed in seeds:
            config = Experiment(seed=seed, fault_efficiency=efficiency, duration_s=duration_s,
                                fault_time_s=fault_time_s, dt_s=dt_s,
                                accel_noise_std=accel_noise_std)
            results = {}
            for mode in ("baseline", "adaptive", "neural"):
                metrics, _ = simulate(vehicle, config, adaptive=(mode == "adaptive"),
                                      neural=(mode == "neural"))
                results[mode] = asdict(metrics)
            runs.append({"seed": seed, "metrics": results})
        summary = {}
        for mode in ("baseline", "adaptive", "neural"):
            errors = [run["metrics"][mode]["post_fault_altitude_rmse_m"] for run in runs]
            summary[mode] = {"mean_post_fault_altitude_rmse_m": statistics.mean(errors),
                             "population_std_m": statistics.pstdev(errors)}
        for mode in ("adaptive", "neural"):
            summary[mode]["runs_with_lower_rmse_than_baseline"] = sum(
                run["metrics"][mode]["post_fault_altitude_rmse_m"] <
                run["metrics"]["baseline"]["post_fault_altitude_rmse_m"] for run in runs)
        groups.append({"fault_efficiency": efficiency, "summary": summary, "runs": runs})
    return {"warning": "Vertical-only simulation; not evidence of flight readiness.",
            "vehicle": asdict(vehicle),
            "experiment": {"duration_s": duration_s, "fault_time_s": fault_time_s,
                           "dt_s": dt_s, "accel_noise_std": accel_noise_std,
                           "fault_rotor": 0, "target_m": 1.0, "seeds": seeds},
            "groups": groups}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", type=int, default=5, help="number of consecutive seeds, 1–100")
    parser.add_argument("--seed-start", type=int, default=0)
    parser.add_argument("--efficiencies", type=float, nargs="+", default=[0.4, 0.7, 1.0],
                        help="remaining rotor efficiencies, each in [0, 1]")
    parser.add_argument("--duration", type=float, default=12.0)
    parser.add_argument("--fault-time", type=float, default=3.0)
    parser.add_argument("--dt", type=float, default=0.01)
    parser.add_argument("--noise", type=float, default=0.1)
    args = parser.parse_args()
    if not 1 <= args.seeds <= 100:
        parser.error("--seeds must be between 1 and 100")
    try:
        result = evaluate(seeds=list(range(args.seed_start, args.seed_start + args.seeds)),
                          efficiencies=args.efficiencies, duration_s=args.duration,
                          fault_time_s=args.fault_time, dt_s=args.dt, accel_noise_std=args.noise)
    except ValueError as exc:
        parser.error(str(exc))
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
