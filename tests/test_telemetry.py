"""Offline telemetry validation and time-split neural evaluation."""
import csv
import json
import math
import subprocess
import sys
from dataclasses import replace

import pytest

from sim.vertical import Experiment, Vehicle, simulate
from telemetry.dataset import FIELDS, TelemetryRow, load_csv, validate_row
from telemetry.evaluate import evaluate
from telemetry.from_sim import export_trace


def test_synthetic_export_is_aligned_and_evaluated(tmp_path):
    config = Experiment(fault_time_s=1, accel_noise_std=0)
    _, trace = simulate(Vehicle(), config, adaptive=False)
    path = tmp_path / "telemetry.csv"
    export_trace(trace, path)
    rows = load_csv(path)
    assert len(rows) == len(trace)
    for row, sample in zip(rows, trace):
        assert row.accel_z_m_s2 == sample.measured_acceleration_m_s2
        assert row.velocity_z_m_s == sample.velocity_at_measurement_m_s
        assert row.motor_state == sample.motor_state
    report, predictions = evaluate(rows, Vehicle(), train_fraction=0.7)
    assert report.training_updates == report.train_samples - 1
    assert report.holdout_samples == len(predictions)
    assert report.neural_rmse_m_s2 < report.baseline_rmse_m_s2  # Specific synthetic case only.
    assert (report, predictions) == evaluate(rows, Vehicle(), train_fraction=0.7)


def test_holdout_labels_never_train_model():
    rows = [TelemetryRow(i * 0.01, -1.0, 0.0, (0.5,) * 4) for i in range(20)]
    report, predictions = evaluate(rows, Vehicle(), train_fraction=0.5)
    modified = rows[:10] + [replace(row, accel_z_m_s2=10.0) for row in rows[10:]]
    report2, predictions2 = evaluate(modified, Vehicle(), train_fraction=0.5)
    assert [p.neural_residual_m_s2 for p in predictions] == [p.neural_residual_m_s2 for p in predictions2]
    assert report.neural_rmse_m_s2 != report2.neural_rmse_m_s2


def test_split_and_finite_validation():
    rows = [TelemetryRow(i * 0.1, 0, 0, (0.5,) * 4) for i in range(5)]
    for fraction in (0, 1, float("nan"), -1, 0.1):
        with pytest.raises(ValueError):
            evaluate(rows, Vehicle(), train_fraction=fraction)
    with pytest.raises(ValueError):
        evaluate(rows[:2], Vehicle())
    with pytest.raises(ValueError):
        evaluate(rows, Vehicle(), seed=True)
    for row in (replace(rows[0], timestamp_s=float("nan")), replace(rows[0], accel_z_m_s2=float("inf")),
                replace(rows[0], motor_state=(0.2, 0.3, 0.4, 1.1)), replace(rows[0], velocity_z_m_s=1001)):
        with pytest.raises(ValueError):
            validate_row(row)
    with pytest.raises(ValueError):
        validate_row(rows[0], previous_timestamp=rows[0].timestamp_s)
    with pytest.raises(ValueError):
        validate_row(rows[2], previous_timestamp=-2.0)


@pytest.mark.parametrize("contents", [
    "a,b\n1,2\n",
    ",".join(FIELDS[:-1]) + "\n",
    ",".join(FIELDS + ("motor_0",)) + "\n",
    ",".join(FIELDS) + "\n0,0,0,0,0,0,0\n0,0,0,0,0,0,0\n1,0,0,0,0,0,0\n",
    ",".join(FIELDS) + "\n0,nan,0,0,0,0,0\n",
    ",".join(FIELDS) + "\n0,0,0,0,0,0,0,extra\n",
])
def test_bad_csv_rejected(tmp_path, contents):
    path = tmp_path / "bad.csv"
    path.write_text(contents, encoding="utf-8")
    with pytest.raises(ValueError):
        load_csv(path)


def test_cli_pipeline_and_invalid_file(tmp_path):
    path = tmp_path / "telemetry.csv"
    generated = subprocess.run([sys.executable, "-m", "telemetry.from_sim", str(path), "--fault-time", "1"],
                               capture_output=True, text=True, check=True)
    assert json.loads(generated.stdout)["mode"] == "baseline"
    result = subprocess.run([sys.executable, "-m", "telemetry.evaluate", str(path)],
                            capture_output=True, text=True, check=True)
    assert json.loads(result.stdout)["report"]["holdout_samples"] > 0
    with path.open(newline="", encoding="utf-8") as file:
        assert next(csv.reader(file)) == list(FIELDS)
    bad = subprocess.run([sys.executable, "-m", "telemetry.evaluate", str(tmp_path / "missing.csv")],
                         capture_output=True, check=False, text=True)
    assert bad.returncode != 0
    assert "error:" in bad.stderr
    assert "Traceback" not in bad.stderr


def test_large_measured_residuals_are_scored_unclipped():
    rows = [TelemetryRow(i * 0.01, 20, 0, (0.5,) * 4) for i in range(10)]
    report, preds = evaluate(rows, Vehicle(), train_fraction=0.5)
    assert report.train_targets_clipped == report.training_updates
    assert report.baseline_rmse_m_s2 > 5
    assert all(math.isfinite(p.neural_residual_m_s2) for p in preds)
