"""Offline time-split evaluation of a neural vertical residual predictor."""
from __future__ import annotations

import argparse
import csv
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path

from models.residual import ResidualMLP
from sim.vertical import GRAVITY, Vehicle
from telemetry.dataset import MAX_SAMPLES, TelemetryRow, load_csv, validate_row


@dataclass(frozen=True)
class Prediction:
    timestamp_s: float
    observed_residual_m_s2: float
    neural_residual_m_s2: float


@dataclass(frozen=True)
class Report:
    samples: int
    train_samples: int
    training_updates: int
    train_targets_clipped: int
    holdout_samples: int
    holdout_start_s: float
    holdout_end_s: float
    baseline_rmse_m_s2: float
    neural_rmse_m_s2: float
    baseline_mae_m_s2: float
    neural_mae_m_s2: float


def evaluate(rows: list[TelemetryRow], vehicle: Vehicle, *, train_fraction: float = 0.7,
             seed: int = 42) -> tuple[Report, list[Prediction]]:
    """Train on the chronological prefix, then freeze weights for the suffix.

    Metrics use measured residuals, including sensor noise/bias, rather than
    unknown physical truth. No labels from holdout update the predictor.
    """
    if not math.isfinite(train_fraction) or not 0 < train_fraction < 1:
        raise ValueError("train_fraction must be strictly between 0 and 1")
    if type(seed) is not int:
        raise ValueError("seed must be an integer")
    if not 3 <= len(rows) <= MAX_SAMPLES:
        raise ValueError(f"dataset must contain 3 to {MAX_SAMPLES} samples")
    train_count = int(len(rows) * train_fraction)
    if train_count < 2 or train_count >= len(rows):
        raise ValueError("split requires at least two training samples and one holdout sample")
    previous = None
    for row in rows:
        validate_row(row, previous_timestamp=previous)
        previous = row.timestamp_s
    model = ResidualMLP(seed=seed)
    predictions: list[Prediction] = []
    clipped_count = 0
    for index, row in enumerate(rows):
        mean_motor = sum(row.motor_state) / 4.0
        features = [2.0 * mean_motor - 1.0, max(-1.0, min(1.0, row.velocity_z_m_s / 5.0))]
        nominal = (vehicle.max_thrust_per_rotor_n * sum(row.motor_state) -
                   vehicle.mass_kg * GRAVITY - vehicle.vertical_drag_n_per_m_s * row.velocity_z_m_s) / vehicle.mass_kg
        residual = row.accel_z_m_s2 - nominal
        if not math.isfinite(residual) or abs(residual) > 1e9:
            raise ValueError("model parameters and telemetry produce an unsupported residual")
        prediction = model.predict(features)
        if index < train_count:
            if index > 0:  # The first sample has no preceding dt in the dataset.
                target = max(-5.0, min(5.0, residual))
                clipped_count += target != residual
                dt = row.timestamp_s - rows[index - 1].timestamp_s
                model.train(features, target, learning_rate=min(0.25, -math.expm1(-2.0 * dt)))
        else:
            predictions.append(Prediction(row.timestamp_s, residual, prediction))
    n = len(predictions)
    baseline_errors = [p.observed_residual_m_s2 for p in predictions]
    neural_errors = [p.neural_residual_m_s2 - p.observed_residual_m_s2 for p in predictions]
    report = Report(len(rows), train_count, train_count - 1, clipped_count, n,
                    predictions[0].timestamp_s, predictions[-1].timestamp_s,
                    math.hypot(*baseline_errors) / math.sqrt(n), math.hypot(*neural_errors) / math.sqrt(n),
                    sum(abs(e) for e in baseline_errors) / n, sum(abs(e) for e in neural_errors) / n)
    return report, predictions


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path, help="aligned vertical telemetry CSV")
    parser.add_argument("--mass", type=float, default=1.0, help="assumed mass, kg")
    parser.add_argument("--rotor-thrust", type=float, default=5.0, help="assumed maximum thrust per rotor, N")
    parser.add_argument("--drag", type=float, default=0.3, help="assumed vertical drag, N/(m/s)")
    parser.add_argument("--train-fraction", type=float, default=0.7)
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()
    try:
        vehicle = Vehicle(mass_kg=args.mass, max_thrust_per_rotor_n=args.rotor_thrust,
                          vertical_drag_n_per_m_s=args.drag)
        rows = load_csv(args.csv)
        report, _ = evaluate(rows, vehicle, train_fraction=args.train_fraction, seed=args.seed)
    except (ValueError, OSError, csv.Error) as exc:
        parser.error(str(exc))
    print(json.dumps({"warning": "Offline measured-residual evaluation; not flight validation.",
                      "assumed_vehicle": asdict(vehicle), "train_fraction": args.train_fraction,
                      "seed": args.seed, "report": asdict(report)}, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
