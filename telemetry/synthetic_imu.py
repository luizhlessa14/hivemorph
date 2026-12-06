"""Export selected agent telemetry from the actual integrated 3D hive loop."""
from __future__ import annotations

import argparse
import csv
from pathlib import Path

from sim.run_integrated import simulate
from telemetry.imu_log import RAW_FIELDS, UNITS


def generate(path: str | Path, *, seeds, library=None, agents=4, steps=300):
    """Generate one selected-agent session per independent integrated simulation.

    Agent zero is logged; the other agents and authenticated network still run.
    Quaternion/velocity are pre-step noisy navigation readings, acceleration is
    noisy interval specific force, and gyro is post-step, matching the native loop.
    This synthetic timing convention must not be assumed for real sensors.
    """
    if not seeds or len(set(seeds)) != len(seeds):
        raise ValueError("seeds must be nonempty and unique")
    results = {}
    with Path(path).open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=RAW_FIELDS)
        writer.writeheader()
        for seed in seeds:
            session_id = f"flight-{seed}"
            def sink(tick, agent, q, velocity, gyro, accel, command, session_id=session_id):
                if agent != "uav-0":
                    return
                values = ((tick + 1) * 0.02, *accel, *gyro, *q, *velocity, *command)
                writer.writerow({"session_id": session_id, **UNITS, **dict(zip(RAW_FIELDS[len(UNITS)+1:], values))})
            results[session_id] = simulate(seed=seed, use_hive=True, library=library,
                                           agents=agents, steps=steps, telemetry_sink=sink)
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--library", type=Path)
    parser.add_argument("--seeds", type=int, default=2)
    parser.add_argument("--agents", type=int, default=4)
    parser.add_argument("--steps", type=int, default=300)
    args = parser.parse_args()
    if not 1 <= args.seeds <= 20:
        parser.error("seeds must be in [1, 20]")
    generate(args.output, seeds=list(range(args.seeds)), library=args.library, agents=args.agents, steps=args.steps)


if __name__ == "__main__":
    main()
