"""Export synthetic vertical-model samples to the offline telemetry CSV format."""
from __future__ import annotations

import argparse
import csv
from dataclasses import asdict
import json
from pathlib import Path

from sim.vertical import Experiment, Sample, Vehicle, simulate
from telemetry.dataset import FIELDS, MAX_SAMPLES, TelemetryRow, validate_row


def export_trace(trace: list[Sample], path: str | Path) -> None:
    """Export aligned motor states, pre-step velocity and measured acceleration."""
    if not 3 <= len(trace) <= MAX_SAMPLES:
        raise ValueError(f"trace must contain 3 to {MAX_SAMPLES} samples")
    # Validate before opening output so malformed traces do not truncate a file.
    rows = [TelemetryRow(s.time_s, s.measured_acceleration_m_s2,
                         s.velocity_at_measurement_m_s, s.motor_state) for s in trace]
    previous = None
    for row in rows:
        validate_row(row, previous_timestamp=previous)
        previous = row.timestamp_s
    with Path(path).open("w", encoding="utf-8", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(FIELDS)
        for row in rows:
            writer.writerow((row.timestamp_s, row.accel_z_m_s2, row.velocity_z_m_s, *row.motor_state))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--mode", choices=("baseline", "adaptive", "neural"), default="baseline")
    parser.add_argument("--duration", type=float, default=12.0)
    parser.add_argument("--dt", type=float, default=0.01)
    parser.add_argument("--fault-time", type=float, default=3.0)
    parser.add_argument("--fault-efficiency", type=float, default=0.4)
    parser.add_argument("--noise", type=float, default=0.1)
    parser.add_argument("--accel-bias", type=float, default=0.0)
    parser.add_argument("--wind-force", type=float, default=0.0)
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()
    try:
        vehicle = Vehicle()
        config = Experiment(duration_s=args.duration, dt_s=args.dt, fault_time_s=args.fault_time,
                            fault_efficiency=args.fault_efficiency, accel_noise_std=args.noise,
                            accel_bias_m_s2=args.accel_bias, wind_force_n=args.wind_force, seed=args.seed)
        metrics, trace = simulate(vehicle, config, adaptive=args.mode == "adaptive", neural=args.mode == "neural")
        export_trace(trace, args.output)
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    print(json.dumps({"warning": "Synthetic telemetry; not flight data.", "output": str(args.output),
                      "mode": args.mode, "vehicle": asdict(vehicle), "experiment": asdict(config),
                      "metrics": asdict(metrics)}, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
