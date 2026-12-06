"""Checks for the explicitly simplified vertical dynamics experiment."""
import csv
import json
import math
import subprocess
import sys

import pytest

from sim.vertical import GRAVITY, Experiment, Vehicle, simulate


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
    bad = subprocess.run([sys.executable, "-m", "sim.run_vertical", "--dt", "0"], capture_output=True, check=False, text=True)
    assert bad.returncode != 0
    assert "dt_s" in bad.stderr


def test_simulation_is_consistent_under_smaller_time_steps():
    coarse, _ = simulate(Vehicle(), Experiment(dt_s=0.02, accel_noise_std=0), adaptive=True)
    fine, _ = simulate(Vehicle(), Experiment(dt_s=0.005, accel_noise_std=0), adaptive=True)
    assert coarse.post_fault_altitude_rmse_m == pytest.approx(fine.post_fault_altitude_rmse_m, rel=0.05)
    assert coarse.final_estimated_efficiency == pytest.approx(fine.final_estimated_efficiency, abs=0.005)


def test_constant_sensor_bias_can_create_false_fault_estimate_and_hurt_control():
    vehicle = Vehicle()
    config = Experiment(duration_s=8, fault_time_s=1, fault_efficiency=1, accel_noise_std=0,
                        accel_bias_m_s2=-1.0)
    baseline, baseline_trace = simulate(vehicle, config, adaptive=False)
    adaptive, trace = simulate(vehicle, config, adaptive=True)
    neural, _ = simulate(vehicle, config, adaptive=False, neural=True)
    assert baseline.post_fault_altitude_rmse_m == pytest.approx(0, abs=1e-10)
    assert adaptive.post_fault_altitude_rmse_m > 0.1
    assert neural.post_fault_altitude_rmse_m > 0.1
    assert adaptive.final_estimated_efficiency < 0.95
    assert all(sample.true_efficiency == 1 for sample in trace)
    assert baseline_trace[0].measured_acceleration_m_s2 == pytest.approx(-1.0)


def test_wind_event_has_expected_force_and_is_not_rotor_fault():
    vehicle = Vehicle()
    config = Experiment(duration_s=2, fault_time_s=0.125, dt_s=0.05, fault_efficiency=1,
                        accel_noise_std=0, wind_force_n=-1)
    metrics, trace = simulate(vehicle, config, adaptive=False)
    first = next(i for i, sample in enumerate(trace) if sample.wind_force_n != 0)
    assert trace[first - 1].time_s == pytest.approx(config.fault_time_s)
    assert trace[first].acceleration_m_s2 == pytest.approx(-1 / vehicle.mass_kg)
    assert trace[first].actual_residual_m_s2 == pytest.approx(-1 / vehicle.mass_kg)
    assert all(sample.true_efficiency == 1 for sample in trace)
    assert metrics.post_fault_altitude_rmse_m > 0


def test_parameter_mismatch_changes_controller_without_changing_true_vehicle():
    vehicle = Vehicle()
    config = Experiment(duration_s=2, fault_time_s=1, fault_efficiency=1, accel_noise_std=0)
    perfect, perfect_trace = simulate(vehicle, config, adaptive=False)
    mismatched, trace = simulate(vehicle, config, adaptive=False, model_vehicle=Vehicle(mass_kg=1.1))
    assert perfect.post_fault_altitude_rmse_m == pytest.approx(0, abs=1e-10)
    assert mismatched.post_fault_altitude_rmse_m > 0
    assert trace[0].command != perfect_trace[0].command
    assert abs(trace[0].actual_residual_m_s2) > 0
    assert all(0 <= sample.command <= 1 for sample in trace)


@pytest.mark.parametrize("kwargs", [
    {"wind_force_n": float("nan")}, {"wind_force_n": 100.1},
    {"accel_bias_m_s2": float("inf")}, {"accel_bias_m_s2": -10.1},
])
def test_invalid_environment_rejected(kwargs):
    with pytest.raises(ValueError):
        Experiment(**kwargs)


def test_uncertain_parameters_are_recorded_in_cli_and_batch():
    from sim.evaluate import evaluate

    command = [sys.executable, "-m", "sim.run_vertical", "--fault-efficiency", "1",
               "--accel-bias", "-1", "--wind-force", "-0.5", "--assumed-mass", "1.1"]
    output = subprocess.run(command, check=True, capture_output=True, text=True)
    data = json.loads(output.stdout)
    assert data["vehicle"]["mass_kg"] == 1
    assert data["assumed_vehicle"]["mass_kg"] == 1.1
    assert data["experiment"]["accel_bias_m_s2"] == -1
    assert data["experiment"]["wind_force_n"] == -0.5
    options = {"seeds": [4, 5], "efficiencies": [1], "duration_s": 2, "fault_time_s": 0.5,
                   "accel_bias_m_s2": -0.5, "wind_force_n": -0.2, "assumed_mass_kg": 1.1}
    result = evaluate(**options)
    assert result == evaluate(**options)
    assert result["assumed_vehicle"]["mass_kg"] == 1.1
    assert result["experiment"]["wind_force_n"] == -0.2


def test_default_assumptions_match_explicit_ideal_configuration():
    vehicle = Vehicle()
    default = Experiment()
    explicit = Experiment(accel_bias_m_s2=0.0, wind_force_n=0.0)
    for adaptive, neural in ((False, False), (True, False), (False, True)):
        assert simulate(vehicle, default, adaptive=adaptive, neural=neural) == simulate(
            vehicle, explicit, adaptive=adaptive, neural=neural, model_vehicle=vehicle)
