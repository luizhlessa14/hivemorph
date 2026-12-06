"""Paired 3D quadrotor research benchmark. Not a flight controller."""
from __future__ import annotations

import argparse
import json
import math
import random
import statistics
from dataclasses import asdict, dataclass

from sim.math3d import rotate
from sim.quad3d import QuadParams, hover_state, step
from sim.quad3d_control import ResidualEstimator3D, baseline_control

SCENARIOS = {
    "healthy": (1.0, (0.,0.,0.)),
    "wind": (1.0, (0.4,-0.2,-0.6)),
    "rotor": (0.6, (0.,0.,0.)),
    "rotor_wind": (0.6, (0.4,-0.2,-0.6)),
}


@dataclass(frozen=True)
class Metrics3D:
    altitude_rmse_m: float
    tilt_rmse_deg: float
    max_tilt_deg: float
    saturation_fraction: float
    horizontal_drift_m: float
    health_rmse: float
    wind_force_rmse_n: float
    final_health: tuple
    final_wind_force_n: tuple
    detected_rotor: int | None
    unsafe_envelope: bool


def simulate(*, scenario: str, seed: int, adaptive: bool, duration: float = 8., dt: float = 0.01,
             gyro_noise: float = 0.0005, accel_noise: float = 0.02,
             gyro_bias=(0.001,-0.001,0.0005), accel_bias=(0.02,-0.01,0.03),
             fault_rotor: int = 0, wind_override: tuple | None = None,
             fault_efficiency_override: float | None = None) -> Metrics3D:
    if scenario not in SCENARIOS:
        raise ValueError("unknown scenario")
    if type(seed) is not int or type(adaptive) is not bool:
        raise ValueError("seed must be an integer and adaptive must be a bool")
    if type(fault_rotor) is not int or not 0 <= fault_rotor < 4:
        raise ValueError("fault_rotor must be in [0, 3]")
    if wind_override is not None and (len(wind_override) != 3 or any(not math.isfinite(x) or abs(x) > 100 for x in wind_override)):
        raise ValueError("wind_override must contain three finite forces within ±100 N")
    if fault_efficiency_override is not None and (not math.isfinite(fault_efficiency_override) or not 0 <= fault_efficiency_override <= 1):
        raise ValueError("fault efficiency must be finite in [0, 1]")
    if not math.isfinite(dt) or not 0.001 <= dt <= 0.05:
        raise ValueError("dt must be in [0.001, 0.05]")
    if not math.isfinite(duration) or not 2.001 <= duration <= 60 or duration/dt > 60000:
        raise ValueError("duration must be >=2.001 and <=60 seconds with <=60000 steps")
    if (not math.isfinite(gyro_noise) or not 0 <= gyro_noise <= 1 or
        not math.isfinite(accel_noise) or not 0 <= accel_noise <= 10 or
        len(gyro_bias) != 3 or len(accel_bias) != 3 or
        any(not math.isfinite(x) or abs(x) > 10 for x in (*gyro_bias,*accel_bias))):
        raise ValueError("invalid IMU noise or bias")
    p = QuadParams()
    state = hover_state(p)
    rng = random.Random(seed)
    estimator = ResidualEstimator3D(p, seed)
    measured_gyro = gyro_bias
    elapsed = 0.
    sums = [0.]*5
    total = 0.
    max_tilt = 0.
    unsafe = False
    final_health = (1.,)*4
    final_wind = (0.,)*3
    fault_health, fault_wind = SCENARIOS[scenario]
    if fault_efficiency_override is not None and fault_health < 1:
        fault_health = fault_efficiency_override
    if wind_override is not None:
        fault_wind = tuple(wind_override)
    grid_index = 1
    while elapsed < duration:
        grid_end = min(grid_index * dt, duration)
        # Avoid near-zero sensor intervals from floating-point roundoff at the
        # event or the final grid point, where gyro differentiation amplifies noise.
        if abs(grid_end - 2.0) < 1e-12:
            grid_end = 2.0
        if abs(grid_end - duration) < 1e-12:
            grid_end = duration
        step_end = 2.0 if elapsed < 2.0 < grid_end else grid_end
        h = step_end - elapsed
        if step_end == grid_end:
            grid_index += 1
        active = elapsed >= 2.0
        health = tuple(fault_health if i == fault_rotor and active else 1.0 for i in range(4))
        wind = fault_wind if active else (0.,0.,0.)
        health_est = estimator.efficiency() if adaptive else (1.,)*4
        wind_est = estimator.wind_accel(state.motor_speed, state.velocity_m_s) if adaptive else (0.,)*3
        command, saturated = baseline_control(p, state, measured_gyro, health_est, wind_est)
        before = state
        result = step(p, before, command, health, wind, h)
        state = result.state
        measured_gyro = tuple(state.omega_rad_s[i]+gyro_bias[i]+rng.gauss(0,gyro_noise) for i in range(3))
        measured_accel = tuple(result.specific_force_body[i]+accel_bias[i]+rng.gauss(0,accel_noise) for i in range(3))
        if adaptive:
            estimator.update(before, state.motor_speed, measured_gyro, measured_accel, h)
        elapsed = step_end
        tilt = math.degrees(math.acos(max(-1., min(1., rotate(state.quaternion, (0.,0.,1.))[2]))))
        max_tilt = max(max_tilt, tilt)
        unsafe |= tilt > 45 or not 0 < state.position_m[2] < 5 or math.hypot(*state.position_m[:2]) > 5
        if active:
            total += h
            sums[0] += (state.position_m[2]-1.)**2*h
            sums[1] += tilt**2*h
            sums[2] += float(saturated)*h
            sums[3] += sum((health_est[i]-health[i])**2 for i in range(4))/4*h
            sums[4] += sum((p.mass_kg*wind_est[i]-wind[i])**2 for i in range(3))/3*h
        final_health = health_est
        final_wind = tuple(p.mass_kg*x for x in wind_est)
    idx = min(range(4), key=lambda i: final_health[i])
    return Metrics3D(math.sqrt(sums[0]/total), math.sqrt(sums[1]/total), max_tilt, sums[2]/total,
                     math.hypot(*state.position_m[:2]), math.sqrt(sums[3]/total),
                     math.sqrt(sums[4]/total), final_health, final_wind,
                     idx if final_health[idx] < 0.9 else None, unsafe)


def evaluate(seeds, scenarios=tuple(SCENARIOS), duration=8., dt=0.01, fault_rotor=0, wind_override=None,
             fault_efficiency_override=None, gyro_noise=0.0005, accel_noise=0.02,
             gyro_bias=(0.001,-0.001,0.0005), accel_bias=(0.02,-0.01,0.03)):
    if not seeds or len(seeds) > 50 or len(set(seeds)) != len(seeds) or any(type(s) is not int for s in seeds):
        raise ValueError("provide 1–50 unique integer seeds")
    if not scenarios or len(scenarios) > len(SCENARIOS) or len(set(scenarios)) != len(scenarios):
        raise ValueError("scenarios must be a nonempty unique subset")
    if not math.isfinite(duration) or not math.isfinite(dt) or dt <= 0:
        raise ValueError("duration and dt must be finite and dt positive")
    if len(seeds) * len(scenarios) * (duration / dt) * 2 > 250000:
        raise ValueError("evaluation budget exceeded; reduce seeds, scenarios or steps")
    groups = []
    for scenario in scenarios:
        if scenario not in SCENARIOS:
            raise ValueError("unknown scenario")
        runs = []
        fault_health = SCENARIOS[scenario][0]
        if fault_efficiency_override is not None and fault_health < 1:
            fault_health = fault_efficiency_override
        for seed in seeds:
            options = {"scenario": scenario, "seed": seed, "duration": duration, "dt": dt,
                           "fault_rotor": fault_rotor, "wind_override": wind_override,
                           "fault_efficiency_override": fault_efficiency_override,
                           "gyro_noise": gyro_noise, "accel_noise": accel_noise,
                           "gyro_bias": gyro_bias, "accel_bias": accel_bias}
            runs.append({"seed": seed, "baseline": asdict(simulate(**options, adaptive=False)),
                         "adaptive": asdict(simulate(**options, adaptive=True))})
        summary = {}
        for mode in ("baseline", "adaptive"):
            summary[mode] = {name: statistics.mean(r[mode][name] for r in runs) for name in
                             ("altitude_rmse_m", "tilt_rmse_deg", "saturation_fraction", "horizontal_drift_m", "health_rmse", "wind_force_rmse_n")}
            summary[mode]["unsafe_runs"] = sum(r[mode]["unsafe_envelope"] for r in runs)
            summary[mode]["correct_rotor_detections"] = sum(r[mode]["detected_rotor"] == fault_rotor for r in runs) if fault_health < 1 else None
            summary[mode]["false_detections"] = sum(r[mode]["detected_rotor"] is not None for r in runs) if fault_health == 1 else None
        groups.append({"scenario": scenario, "fault_efficiency": fault_health,
                       "event_wind_force_n": wind_override if wind_override is not None else SCENARIOS[scenario][1],
                       "summary": summary, "runs": runs})
    return {"warning": "Idealized 3D simulation; not flight readiness or real fault identification.",
            "vehicle": asdict(QuadParams()), "settings": {"seeds": list(seeds), "duration_s": duration,
            "dt_s": dt, "event_time_s": 2., "fault_rotor": fault_rotor, "gyro_noise_std_rad_s": gyro_noise,
            "accel_noise_std_m_s2": accel_noise, "gyro_bias_rad_s": gyro_bias,
            "accel_bias_m_s2": accel_bias}, "groups": groups}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", type=int, default=5)
    parser.add_argument("--seed-start", type=int, default=0)
    parser.add_argument("--scenarios", nargs="+", choices=tuple(SCENARIOS), default=list(SCENARIOS))
    parser.add_argument("--duration", type=float, default=8.)
    parser.add_argument("--dt", type=float, default=0.01)
    parser.add_argument("--rotor", type=int, choices=range(4), default=0)
    parser.add_argument("--wind", type=float, nargs=3, metavar=("X", "Y", "Z"), help="override event wind force in world N")
    parser.add_argument("--fault-efficiency", type=float, help="remaining efficiency for rotor-fault scenarios")
    parser.add_argument("--gyro-noise", type=float, default=0.0005, help="gyro noise stddev in rad/s")
    parser.add_argument("--accel-noise", type=float, default=0.02, help="accelerometer noise stddev in m/s²")
    parser.add_argument("--gyro-bias", type=float, nargs=3, default=(0.001,-0.001,0.0005), metavar=("X", "Y", "Z"))
    parser.add_argument("--accel-bias", type=float, nargs=3, default=(0.02,-0.01,0.03), metavar=("X", "Y", "Z"))
    args = parser.parse_args()
    if not 1 <= args.seeds <= 50:
        parser.error("--seeds must be between 1 and 50")
    try:
        output = evaluate(list(range(args.seed_start,args.seed_start+args.seeds)), args.scenarios, args.duration, args.dt, args.rotor, args.wind, args.fault_efficiency,
                          args.gyro_noise, args.accel_noise, args.gyro_bias, args.accel_bias)
    except ValueError as exc:
        parser.error(str(exc))
    print(json.dumps(output, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
