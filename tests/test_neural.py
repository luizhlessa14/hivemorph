"""Tests for the experimental neural residual learner and its simulation use."""
import math

import pytest

from models.residual import ResidualMLP
from sim.vertical import Experiment, Vehicle, simulate


def test_online_learning_and_reproducibility():
    a = ResidualMLP(seed=7)
    b = ResidualMLP(seed=7)
    assert a.predict([0.1, -0.2]) == 0.0
    for _ in range(200):
        assert a.train([0.1, -0.2], -1.5, learning_rate=0.02) == b.train(
            [0.1, -0.2], -1.5, learning_rate=0.02)
    assert a.predict([0.1, -0.2]) == pytest.approx(-1.5, abs=0.03)
    assert a.predict([0.1, -0.2]) == b.predict([0.1, -0.2])


@pytest.mark.parametrize("inputs,target,rate", [
    ([0.0], 1.0, 0.02), ([0, 0, 0], 1.0, 0.02),
    ([float("nan"), 0], 1.0, 0.02), ([2.0, 0], 1.0, 0.02),
    ([0, 0], float("inf"), 0.02), ([0, 0], 6, 0.02),
    ([0, 0], 1.0, 0), ([0, 0], 1.0, float("nan")),
])
def test_invalid_training_input_does_not_mutate_model(inputs, target, rate):
    model = ResidualMLP(seed=3)
    model.train([0.2, 0.3], 1.0, learning_rate=0.1)
    before = [model.predict([x, 0.3]) for x in (-1.0, 0.0, 1.0)]
    with pytest.raises(ValueError):
        model.train(inputs, target, learning_rate=rate)
    assert before == [model.predict([x, 0.3]) for x in (-1.0, 0.0, 1.0)]


def test_neural_simulation_causal_and_repeatable():
    config = Experiment(seed=42)
    vehicle = Vehicle()
    baseline, _ = simulate(vehicle, config, adaptive=False)
    neural, trace = simulate(vehicle, config, adaptive=False, neural=True)
    assert (neural, trace) == simulate(vehicle, config, adaptive=False, neural=True)
    assert trace[0].predicted_residual_m_s2 == 0.0
    assert all(0 <= sample.command <= 1 and math.isfinite(sample.altitude_m) for sample in trace)
    # Regression for this specific synthetic scenario, not a general claim.
    assert neural.post_fault_altitude_rmse_m < baseline.post_fault_altitude_rmse_m
    assert neural.post_fault_residual_rmse_m_s2 < baseline.post_fault_residual_rmse_m_s2
    with pytest.raises(ValueError):
        simulate(vehicle, config, adaptive=True, neural=True)


def test_neural_model_is_bounded_under_repeated_extreme_targets():
    model = ResidualMLP()
    for _ in range(1000):
        model.train([1.0, -1.0], 5.0, learning_rate=0.25)
    assert -5 <= model.predict([1.0, -1.0]) <= 5


def test_batch_comparison_reports_reproducible_paired_runs():
    from sim.evaluate import evaluate

    options = {"seeds": [1, 2], "efficiencies": [0.4, 1.0], "duration_s": 2, "fault_time_s": 0.5}
    result = evaluate(**options)
    assert result == evaluate(**options)
    assert len(result["groups"]) == 2
    group = result["groups"][0]
    assert [run["seed"] for run in group["runs"]] == [1, 2]
    assert 0 <= group["summary"]["neural"]["runs_with_lower_rmse_than_baseline"] <= 2
    with pytest.raises(ValueError):
        evaluate(seeds=[], efficiencies=[0.4])
    with pytest.raises(ValueError):
        evaluate(seeds=[1, 1], efficiencies=[0.4])
    with pytest.raises(ValueError):
        evaluate(seeds=[1], efficiencies=[float("nan")])


def test_batch_cli_outputs_valid_json():
    import json
    import subprocess
    import sys

    command = [sys.executable, "-m", "sim.evaluate", "--seeds", "1", "--efficiencies", "0.4",
               "--duration", "1", "--fault-time", "0.5"]
    result = subprocess.run(command, check=True, capture_output=True, text=True)
    assert json.loads(result.stdout)["groups"][0]["runs"][0]["seed"] == 0
    invalid = subprocess.run([sys.executable, "-m", "sim.evaluate", "--seeds", "0"],
                             capture_output=True, check=False, text=True)
    assert invalid.returncode != 0
    assert "--seeds" in invalid.stderr
