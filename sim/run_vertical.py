"""Compare baseline, aggregate-adaptive and neural controllers in a vertical toy model."""
from __future__ import annotations

import argparse
import csv
import json
import sys
from dataclasses import asdict, fields, replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from sim.vertical import Experiment, Sample, Vehicle, simulate


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mass", type=float, default=1.0, help="vehicle mass in kg")
    parser.add_argument("--rotor-thrust", type=float, default=5.0, help="maximum thrust per rotor in N")
    parser.add_argument("--motor-tau", type=float, default=0.08, help="motor lag time constant in seconds")
    parser.add_argument("--drag", type=float, default=0.3, help="vertical linear drag coefficient in N/(m/s)")
    parser.add_argument("--assumed-mass", type=float, help="controller model mass in kg (default: true mass)")
    parser.add_argument("--assumed-rotor-thrust", type=float, help="controller model thrust per rotor in N")
    parser.add_argument("--assumed-drag", type=float, help="controller model vertical drag in N/(m/s)")
    parser.add_argument("--target", type=float, default=1.0, help="starting and target altitude in meters")
    parser.add_argument("--duration", type=float, default=12.0, help="duration in seconds")
    parser.add_argument("--dt", type=float, default=0.01, help="integration step in seconds")
    parser.add_argument("--fault-time", type=float, default=3.0, help="fault onset in seconds")
    parser.add_argument("--fault-rotor", type=int, default=0, help="rotor index 0–3")
    parser.add_argument("--fault-efficiency", type=float, default=0.4, help="remaining rotor efficiency (0–1)")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--noise", type=float, default=0.1, help="acceleration noise standard deviation in m/s²")
    parser.add_argument("--accel-bias", type=float, default=0.0, help="constant accelerometer bias in m/s²")
    parser.add_argument("--wind-force", type=float, default=0.0, help="vertical wind force in N after fault-time")
    parser.add_argument("--csv", type=Path, help="optional output path for all traces")
    args = parser.parse_args()
    try:
        config = Experiment(duration_s=args.duration, dt_s=args.dt, target_m=args.target, fault_time_s=args.fault_time,
                            fault_rotor=args.fault_rotor, fault_efficiency=args.fault_efficiency,
                            accel_noise_std=args.noise, accel_bias_m_s2=args.accel_bias,
                            wind_force_n=args.wind_force, seed=args.seed)
        vehicle = Vehicle(mass_kg=args.mass, max_thrust_per_rotor_n=args.rotor_thrust,
                          motor_tau_s=args.motor_tau, vertical_drag_n_per_m_s=args.drag)
        assumed = replace(vehicle,
                          mass_kg=vehicle.mass_kg if args.assumed_mass is None else args.assumed_mass,
                          max_thrust_per_rotor_n=vehicle.max_thrust_per_rotor_n if args.assumed_rotor_thrust is None else args.assumed_rotor_thrust,
                          vertical_drag_n_per_m_s=vehicle.vertical_drag_n_per_m_s if args.assumed_drag is None else args.assumed_drag)
        baseline, baseline_trace = simulate(vehicle, config, adaptive=False, model_vehicle=assumed)
        adaptive, adaptive_trace = simulate(vehicle, config, adaptive=True, model_vehicle=assumed)
        neural, neural_trace = simulate(vehicle, config, adaptive=False, neural=True, model_vehicle=assumed)
        if args.csv:
            with args.csv.open("w", newline="", encoding="utf-8") as file:
                writer = csv.writer(file)
                writer.writerow(["mode", *(f.name for f in fields(Sample))])
                for mode, trace in (("baseline", baseline_trace), ("adaptive", adaptive_trace), ("neural", neural_trace)):
                    for sample in trace:
                        writer.writerow([mode, *asdict(sample).values()])
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    print(json.dumps({"model": "vertical-only research simulation; not for flight",
                      "vehicle": asdict(vehicle), "assumed_vehicle": asdict(assumed), "experiment": asdict(config),
                      "baseline": asdict(baseline), "adaptive": asdict(adaptive),
                      "neural": asdict(neural)}, indent=2))


if __name__ == "__main__":
    main()
