"""Vertical-only quadrotor research model. Never use this controller for flight."""
from __future__ import annotations

from dataclasses import dataclass, field
import math
import random

from models.residual import ResidualMLP

GRAVITY = 9.80665
ROTOR_COUNT = 4


def _finite(value: float, name: str) -> None:
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")


@dataclass(frozen=True)
class Vehicle:
    """SI parameters for a level vehicle with linear normalized-command thrust."""
    mass_kg: float = 1.0
    max_thrust_per_rotor_n: float = 5.0
    motor_tau_s: float = 0.08
    vertical_drag_n_per_m_s: float = 0.3

    def __post_init__(self) -> None:
        for name, value in vars(self).items():
            _finite(value, name)
        if self.mass_kg <= 0 or self.max_thrust_per_rotor_n <= 0 or self.motor_tau_s <= 0:
            raise ValueError("mass, rotor thrust and motor time constant must be positive")
        if self.vertical_drag_n_per_m_s < 0:
            raise ValueError("drag must be non-negative")
        if self.mass_kg * GRAVITY >= ROTOR_COUNT * self.max_thrust_per_rotor_n:
            raise ValueError("vehicle must have positive thrust margin for hover")

    @property
    def hover_command(self) -> float:
        return self.mass_kg * GRAVITY / (ROTOR_COUNT * self.max_thrust_per_rotor_n)


@dataclass(frozen=True)
class Experiment:
    duration_s: float = 12.0
    dt_s: float = 0.01
    target_m: float = 1.0
    fault_time_s: float = 3.0
    fault_rotor: int = 0
    fault_efficiency: float = 0.4
    accel_noise_std: float = 0.1
    accel_bias_m_s2: float = 0.0
    wind_force_n: float = 0.0
    seed: int = 42

    def __post_init__(self) -> None:
        for name in ("duration_s", "dt_s", "target_m", "fault_time_s", "fault_efficiency",
                     "accel_noise_std", "accel_bias_m_s2", "wind_force_n"):
            _finite(getattr(self, name), name)
        if not 0.001 <= self.dt_s <= 0.05:
            raise ValueError("dt_s must be between 0.001 and 0.05 seconds")
        if not 0 < self.duration_s <= 600 or self.duration_s / self.dt_s > 600_000:
            raise ValueError("duration must be positive and at most 600 seconds / 600000 steps")
        if not 0 <= self.fault_time_s < self.duration_s:
            raise ValueError("fault_time_s must be within the experiment")
        if type(self.fault_rotor) is not int or not 0 <= self.fault_rotor < ROTOR_COUNT:
            raise ValueError("fault_rotor must be between 0 and 3")
        if not 0 <= self.fault_efficiency <= 1:
            raise ValueError("fault_efficiency must be between 0 and 1")
        if not 0 <= self.accel_noise_std <= 10:
            raise ValueError("accel_noise_std must be between 0 and 10 m/s²")
        if abs(self.accel_bias_m_s2) > 10:
            raise ValueError("accel_bias_m_s2 must be within ±10 m/s²")
        if abs(self.wind_force_n) > 100:
            raise ValueError("wind_force_n must be within ±100 N")
        if type(self.seed) is not int:
            raise ValueError("seed must be an integer")
        if abs(self.target_m) > 1000:
            raise ValueError("target_m must be within ±1000 m")


@dataclass
class State:
    altitude_m: float
    velocity_m_s: float = 0.0
    motor: list[float] = field(default_factory=list)


@dataclass(frozen=True)
class Sample:
    time_s: float
    altitude_m: float
    velocity_m_s: float
    acceleration_m_s2: float
    command: float
    estimated_efficiency: float | None
    true_efficiency: float
    predicted_residual_m_s2: float | None
    actual_residual_m_s2: float
    measured_acceleration_m_s2: float
    wind_force_n: float
    velocity_at_measurement_m_s: float
    motor_state: tuple[float, float, float, float]


@dataclass(frozen=True)
class Metrics:
    post_fault_altitude_rmse_m: float
    post_fault_max_abs_error_m: float
    post_fault_saturation_fraction: float
    command_squared_integral_s: float
    final_estimated_efficiency: float | None
    post_fault_residual_rmse_m_s2: float | None


def simulate(vehicle: Vehicle, config: Experiment, *, adaptive: bool, neural: bool = False,
             model_vehicle: Vehicle | None = None) -> tuple[Metrics, list[Sample]]:
    """Run an idealized vertical experiment and return post-fault metrics and trace.

    State starts at target with motors at healthy hover. All motors get the same
    command; only vertical motion is simulated. The adaptive variant estimates
    aggregate thrust effectiveness from noisy acceleration, assumed parameters,
    and exact motor state. A model mismatch or sensor bias can be mistaken for a
    fault. Neural mode learns a residual; neither mode identifies a rotor.
    """
    if adaptive and neural:
        raise ValueError("adaptive and neural modes are mutually exclusive")
    assumed = vehicle if model_vehicle is None else model_vehicle
    rng = random.Random(config.seed)
    model = ResidualMLP(seed=config.seed) if neural else None
    state = State(config.target_m, 0.0, [vehicle.hover_command] * ROTOR_COUNT)
    estimate = 1.0
    integral = 0.0
    elapsed = 0.0
    sq_error_time = 0.0
    sq_residual_time = 0.0
    max_error = 0.0
    saturation_time = 0.0
    post_fault_time = 0.0
    control_effort = 0.0
    trace: list[Sample] = []

    # Exact motor lag over the interval; semi-implicit Euler for translation.
    while elapsed < config.duration_s:
        # Split at fault onset so state and metrics use the requested fault time,
        # even if it is not aligned with the integration grid.
        dt = min(config.dt_s, config.duration_s - elapsed)
        if elapsed < config.fault_time_s < elapsed + dt:
            dt = config.fault_time_s - elapsed
        fault_active = elapsed >= config.fault_time_s
        efficiency = [1.0] * ROTOR_COUNT
        if fault_active:
            efficiency[config.fault_rotor] = config.fault_efficiency
        true_efficiency = sum(efficiency) / ROTOR_COUNT

        error = config.target_m - state.altitude_m
        # PI altitude and velocity feedback; anti-windup halts integration when
        # error would push an already saturated command further out of range.
        proposed_integral = max(-5.0, min(5.0, integral + error * dt))
        feedback = 1.5 * error - 1.8 * state.velocity_m_s + 0.4 * proposed_integral
        features = [2.0 * (sum(state.motor) / ROTOR_COUNT) - 1.0,
                    max(-1.0, min(1.0, state.velocity_m_s / 5.0))]
        predicted_residual = model.predict(features) if model is not None else 0.0
        denom = estimate if adaptive else 1.0
        raw = (assumed.mass_kg * (GRAVITY + feedback - predicted_residual) /
               (ROTOR_COUNT * assumed.max_thrust_per_rotor_n * denom))
        if (0.0 <= raw <= 1.0) or (raw > 1.0 and error < 0) or (raw < 0.0 and error > 0):
            integral = proposed_integral
        command = max(0.0, min(1.0, raw))
        lag = 1.0 - math.exp(-dt / vehicle.motor_tau_s)
        state.motor = [motor + lag * (command - motor) for motor in state.motor]
        thrust = vehicle.max_thrust_per_rotor_n * sum(
            motor * health for motor, health in zip(state.motor, efficiency)
        )
        wind = config.wind_force_n if fault_active else 0.0
        velocity_at_measurement = state.velocity_m_s
        acceleration = (thrust + wind - vehicle.mass_kg * GRAVITY -
                        vehicle.vertical_drag_n_per_m_s * state.velocity_m_s) / vehicle.mass_kg
        measured_acceleration = acceleration + config.accel_bias_m_s2 + rng.gauss(0.0, config.accel_noise_std)
        nominal_acceleration = (assumed.max_thrust_per_rotor_n * sum(state.motor) -
                                assumed.mass_kg * GRAVITY -
                                assumed.vertical_drag_n_per_m_s * state.velocity_m_s) / assumed.mass_kg
        actual_residual = acceleration - nominal_acceleration
        if model is not None:
            # The label arrives after the command and plant step; no ground-truth
            # fault parameter is supplied to the learner.
            train_features = [2.0 * (sum(state.motor) / ROTOR_COUNT) - 1.0,
                              max(-1.0, min(1.0, state.velocity_m_s / 5.0))]
            target = max(-5.0, min(5.0, measured_acceleration - nominal_acceleration))
            model.train(train_features, target, learning_rate=-math.expm1(-2.0 * dt))
        if adaptive:
            available_thrust = assumed.max_thrust_per_rotor_n * sum(state.motor)
            if available_thrust > 0.1 * assumed.mass_kg * GRAVITY:
                observed = (assumed.mass_kg * (measured_acceleration + GRAVITY) +
                            assumed.vertical_drag_n_per_m_s * state.velocity_m_s) / available_thrust
                observed = max(0.25, min(1.0, observed))
                alpha = 1.0 - math.exp(-dt / 0.5)
                estimate += alpha * (observed - estimate)
        state.velocity_m_s += acceleration * dt
        state.altitude_m += state.velocity_m_s * dt
        elapsed += dt
        trace.append(Sample(elapsed, state.altitude_m, state.velocity_m_s, acceleration,
                            command, estimate if adaptive else None, true_efficiency,
                            None if adaptive else predicted_residual, actual_residual,
                            measured_acceleration, wind, velocity_at_measurement,
                            (state.motor[0], state.motor[1], state.motor[2], state.motor[3])))
        control_effort += ROTOR_COUNT * command * command * dt
        if fault_active:
            error_after = state.altitude_m - config.target_m
            sq_error_time += error_after * error_after * dt
            sq_residual_time += (predicted_residual - actual_residual) ** 2 * dt
            post_fault_time += dt
            max_error = max(max_error, abs(error_after))
            if command <= 0.0 or command >= 1.0:
                saturation_time += dt

    metrics = Metrics(math.sqrt(sq_error_time / post_fault_time), max_error,
                      saturation_time / post_fault_time, control_effort, estimate if adaptive else None,
                      None if adaptive else math.sqrt(sq_residual_time / post_fault_time))
    return metrics, trace
