"""Checks for the explicitly simplified vertical dynamics experiment."""
import csv
import json
import math
import subprocess
import sys

import pytest

from sim.vertical import Experiment, GRAVITY, Vehicle, simulate


def test_hover_at_equilibrium_without_fault():
    vehicle = Vehicle()
    config = Experiment(duration_s=4, fault_time_s=1, fault_efficiency=1, accel_noise_std=0)
    for adaptive in (False, True):
        metrics, trace = simulate(vehicle, config, adaptive=adaptive)
        assert metrics.post_fault_altitude_rmse_m < 1e-10
        assert metrics.final_estimated_efficiency == pytest.approx(1) if adaptive else metrics.final_estimated_efficiency is None
        assert all(s.altitude_m == pytest.approx(config.target_m) for s in trace)
        assert all(s.acceleration_m_s2 == pytest.approx(0, abs=1e-10) for s in trace)
    assert vehicle.hover_command * vehicle.max_thrust_per_rotor_n * 4 == pytest.approx(vehicle.mass_kg * GRAVITY)


def test_fault_produces_downward_acceleration_and_bounded_commands():
    config = Experiment(duration_s=2, fault_time_s=0.5, fault_efficiency=0, accel_noise_std=0)
    _, trace = simulate(Vehicle(), config, adaptive=False)
    first_fault = next(s for s in trace if s.true_efficiency < 1)
    assert first_fault.acceleration_m_s2 == pytest.approx(-GRAVITY / 4, abs=1e-8)
    assert all(0 <= s.command <= 1 and math.isfinite(s.altitude_m) for s in trace)
    assert trace[-1].altitude_m < config.target_m


def test_estimator_and_comparison_are_reproducible():
    config = Experiment()
    baseline, _ = simulate(Vehicle(), config, adaptive=False)
    metrics, trace = simulate(Vehicle(), config, adaptive=True)
    assert (metrics, trace) == simulate(Vehicle(), config, adaptive=True)
    assert metrics.final_estimated_efficiency == pytest.approx(0.85, abs=0.02)
    assert metrics.post_fault_altitude_rmse_m < baseline.post_fault_altitude_rmse_m
    assert metrics.post_fault_max_abs_error_m < baseline.post_fault_max_abs_error_m


def test_fault_onset_splits_integration_interval():
    config = Experiment(duration_s=1, dt_s=0.05, fault_time_s=0.125, accel_noise_std=0)
    _, trace = simulate(Vehicle(), config, adaptive=False)
    index = next(i for i, s in enumerate(trace) if s.true_efficiency < 1)
    assert trace[index - 1].time_s == pytest.approx(config.fault_time_s)
    assert trace[index].time_s == pytest.approx(config.fault_time_s + config.dt_s)
    assert trace[-1].time_s == pytest.approx(config.duration_s)


@pytest.mark.parametrize("kwargs", [
    {"dt_s": 0}, {"dt_s": float("nan")}, {"duration_s": 0},
    {"fault_time_s": 12}, {"fault_time_s": -1}, {"fault_efficiency": 1.1},
    {"fault_rotor": 4}, {"accel_noise_std": -1}, {"seed": 2.5},
])
def test_invalid_experiment_rejected(kwargs):
    with pytest.raises(ValueError):
        Experiment(**kwargs)


@pytest.mark.parametrize("kwargs", [
    {"mass_kg": 0}, {"mass_kg": float("inf")}, {"motor_tau_s": 0},
    {"vertical_drag_n_per_m_s": -1}, {"max_thrust_per_rotor_n": 1},
])
def test_invalid_vehicle_rejected(kwargs):
    with pytest.raises(ValueError):
        Vehicle(**kwargs)


def test_cli_json_csv_and_invalid_input(tmp_path):
    output = tmp_path / "trace.csv"
    command = [sys.executable, "-m", "sim.run_vertical", "--duration", "2", "--fault-time", "0.5", "--csv", str(output)]
    result = subprocess.run(command, check=True, capture_output=True, text=True)
    payload = json.loads(result.stdout)
    assert payload["experiment"]["fault_time_s"] == 0.5
    with output.open(newline="", encoding="utf-8") as file:
        rows = list(csv.DictReader(file))
    assert {row["mode"] for row in rows} == {"baseline", "adaptive", "neural"}
    assert "altitude_m" in rows[0]
    bad = subprocess.run([sys.executable, "-m", "sim.run_vertical", "--dt", "0"], capture_output=True, text=True)
    assert bad.returncode != 0
    assert "dt_s" in bad.stderr


def test_simulation_is_consistent_under_smaller_time_steps():
    coarse, _ = simulate(Vehicle(), Experiment(dt_s=0.02, accel_noise_std=0), adaptive=True)
    fine, _ = simulate(Vehicle(), Experiment(dt_s=0.005, accel_noise_std=0), adaptive=True)
    assert coarse.post_fault_altitude_rmse_m == pytest.approx(fine.post_fault_altitude_rmse_m, rel=0.05)
    assert coarse.final_estimated_efficiency == pytest.approx(fine.final_estimated_efficiency, abs=0.005)
