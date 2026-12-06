"""Integrated 3D/C++/authenticated-hive research benchmark. Never use for flight."""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import random
import statistics
from contextlib import ExitStack
from contextlib import closing as _closing
from dataclasses import asdict, dataclass, replace
from pathlib import Path

from core.binding import CoreModel, MixerProjector
from hive.auth import verify_authenticated
from hive.consensus import HiveNode
from hive.protocol import ProtocolError
from hive.wind import (
    HybridWindInbox,
    RobustWindInbox,
    SpectralWindInbox,
    encode_hybrid_sample,
    encode_masked_wind,
    encode_spectral_residual,
)
from sim.math3d import integrate_quaternion, rotate
from sim.quad3d import QuadParams, hover_state, step
from sim.quad3d_control import (
    KinematicMeasurement,
    ResidualEstimator3D,
    baseline_control,
)
from sim.wind_field import WindField


def sample_navigation(state, rng, *, position_noise, velocity_noise, attitude_noise, motor_noise):
    """Sensor boundary: noisy navigation/motor observations derived from plant state.

    Independent, unbiased Gaussian sensor errors; not a calibrated flight sensor model.
    """
    position = tuple(x + rng.gauss(0., position_noise) for x in state.position_m)
    velocity = tuple(x + rng.gauss(0., velocity_noise) for x in state.velocity_m_s)
    rotation_error = tuple(rng.gauss(0., attitude_noise) for _ in range(3))
    quaternion = integrate_quaternion(state.quaternion, rotation_error, 1.)
    motors = tuple(max(0., min(1., x + rng.gauss(0., motor_noise))) for x in state.motor_speed)
    return KinematicMeasurement(position, velocity, quaternion), motors


def _attack(values, kind, tick, interval):
    # Adversarial transmitter acts only on its own observable estimate, never truth.
    if kind == "inverted":
        return tuple(-v for v in values)
    if kind == "extreme":
        return (5., -5., 5.)
    sign = 1. if (tick//interval) % 2 == 0 else -1.
    return (4.*sign, -4.*sign, 4.*sign)


@dataclass(frozen=True)
class PipelineMetrics:
    wind_rmse_m_s2: float
    altitude_rmse_m: float
    trajectory_rmse_m: float
    per_agent_trajectory_rmse_m: tuple
    per_agent_recovery_s: tuple
    tilt_rmse_deg: float
    max_tilt_deg: float
    saturation_fraction: float
    unsafe_agents: int
    per_agent_altitude_rmse_m: tuple
    per_agent_tilt_rmse_deg: tuple
    per_agent_saturation_fraction: tuple
    per_agent_unsafe: tuple
    health_rmse: float
    max_horizontal_drift_m: float
    core_updates: int
    core_invalid: int
    messages_sent: int
    messages_lost: int
    messages_delivered: int
    messages_accepted: int
    messages_stale: int
    messages_invalid: int
    messages_z_masked: int
    axis_fusions: tuple
    spectral_windows: int
    spectral_ready: int
    spectral_anomalies: tuple
    spectral_local_faults: tuple
    spectral_quarantines: tuple
    spectral_last: tuple
    messages_in_flight: int
    final_local_health: tuple
    final_true_health: tuple
    final_core_latents: tuple
    final_shared_winds: tuple
    hybrid_windows: int = 0
    hybrid_ready: int = 0
    hybrid_predictions: int = 0
    hybrid_ever_suspicious: tuple = ()


def simulate(*, seed: int, use_hive: bool, library: str | Path | None = None, agents: int = 4,
             steps: int = 300, dt: float = 0.02, loss: float = 0.2,
             max_delay: int = 12, send_interval: int = 5, scenario: str = "heterogeneous",
             adaptive: bool = True, fault_agent: int = 0, fault_rotor: int = 0,
             fault_efficiency: float = 0.6, wind_force=(0.4, -0.2, -0.6),
             gyro_noise: float = 0.0005, accel_noise: float = 0.02,
             gyro_bias=(0.001, -0.001, 0.0005), accel_bias=(0.02, -0.01, 0.03),
             telemetry_sink=None, max_tilt_deg: float = 25., position_noise: float = 0.002,
             velocity_noise: float = 0.002, attitude_noise: float = 0.0002,
             motor_noise: float = 0.0002, aggregation: str = "robust", spectral_window: int = 16,
             attack_count: int = 0, attack_type: str = "extreme", environment: str = "uniform",
             visualization_sink=None, formation="hover") -> PipelineMetrics:
    """Run simultaneous heterogeneous agents with a shared environmental wind.

    The legacy C++ estimator is driven by each local IMU/command as diagnostics;
    its latent and each rotor-health estimate stay local and are never serialized.
    The simulated network uses public deterministic demonstration keys.
    Baseline disables adaptive correction, but still feeds the native core.
    """
    if type(seed) is not int or type(use_hive) is not bool or type(adaptive) is not bool:
        raise ValueError("seed must be an integer and use_hive/adaptive must be boolean")
    if formation not in ("hover", "column", "isolated_scout", "translating_column"):
        raise ValueError("invalid research formation")
    if formation != "hover" and agents != 4:
        raise ValueError("research formations require four agents")
    if aggregation not in ("robust", "spectral", "hybrid"):
        raise ValueError("aggregation must be robust, spectral or hybrid")
    if aggregation == "hybrid" and spectral_window > 64:
        raise ValueError("hybrid spectral_window must be at most 64")
    if type(spectral_window) is not int or not 2 <= spectral_window <= 128:
        raise ValueError("spectral_window must be in [2, 128]")
    if use_hive and not adaptive:
        raise ValueError("hive sharing requires adaptive mode")
    if scenario not in ("healthy", "rotor", "wind", "rotor_wind", "heterogeneous"):
        raise ValueError("unknown integrated scenario")
    if type(agents) is not int or not 1 <= agents <= 8:
        raise ValueError("agents must be an integer between 1 and 8")
    if any(not math.isfinite(x) or not 0 <= x <= 1 for x in
           (position_noise, velocity_noise, attitude_noise, motor_noise)):
        raise ValueError("navigation sensor noise standard deviations must be in [0,1]")
    if not math.isfinite(max_tilt_deg) or not 0 < max_tilt_deg <= 45:
        raise ValueError("max_tilt_deg must be in (0, 45]")
    if type(attack_count) is not int or not 0 <= attack_count < agents:
        raise ValueError("attack_count must leave at least one honest agent")
    if attack_type not in ("extreme", "inverted", "oscillatory"):
        raise ValueError("invalid attack type")
    if type(fault_agent) is not int or not 0 <= fault_agent < agents:
        raise ValueError("fault_agent must identify an existing agent")
    if type(fault_rotor) is not int or not 0 <= fault_rotor < 4:
        raise ValueError("fault_rotor must be between 0 and 3")
    if not math.isfinite(fault_efficiency) or not 0 <= fault_efficiency <= 1:
        raise ValueError("fault_efficiency must be in [0, 1]")
    if len(wind_force) != 3 or any(not math.isfinite(v) or abs(v) > 100 for v in wind_force):
        raise ValueError("wind_force must be three finite values within ±100 N")
    if (not math.isfinite(gyro_noise) or not 0 <= gyro_noise <= 1 or
            not math.isfinite(accel_noise) or not 0 <= accel_noise <= 10 or
            len(gyro_bias) != 3 or len(accel_bias) != 3 or
            any(not math.isfinite(v) or abs(v) > 10 for v in (*gyro_bias, *accel_bias))):
        raise ValueError("invalid IMU noise or bias")
    if type(steps) is not int or not 110 <= steps <= 2000:
        raise ValueError("steps must be an integer between 110 and 2000")
    if not math.isfinite(dt) or not 0.001 <= dt <= 0.05:
        raise ValueError("dt must be in [0.001, 0.05]")
    if not math.isfinite(loss) or not 0 <= loss <= 1:
        raise ValueError("loss must be in [0, 1]")
    if type(max_delay) is not int or not 0 <= max_delay <= 1000:
        raise ValueError("max_delay must be an integer in [0, 1000]")
    if type(send_interval) is not int or not 1 <= send_interval <= 100:
        raise ValueError("send_interval must be an integer in [1, 100]")

    p = QuadParams()
    environment_field = WindField(kind=environment, seed=seed, base_force_n=wind_force,
                                  advection_m_s=(0.,0.,0.) if formation == "translating_column" else (.5,0.,0.))
    ids = [f"uav-{i}" for i in range(agents)]
    # Public deterministic test keys. They provide no real network security.
    keys = {name: hashlib.sha256(("PUBLIC-SIMULATION-ONLY:" + name).encode()).digest() for name in ids}
    sensors = [random.Random(seed*1009 + i) for i in range(agents)]
    nav_sensors = [random.Random(seed*3001 + i + 0x4E4156) for i in range(agents)]
    links = random.Random(seed ^ 0x48495645)
    target_xy = ([(0.,0.)]*agents if formation == "hover" else
                 [(0.,0.),(.8,0.),(1.6,0.),(2.4,0.)] if formation == "column" else
                 [(-2.,0.),(-3.2,0.),(-4.4,0.),(-5.6,0.)] if formation == "translating_column" else
                 [(-4.6,0.),(.5,0.),(1.5,0.),(2.5,0.)])
    target_origins = tuple(target_xy)
    target_velocity_xy = (.7,0.) if formation == "translating_column" else (0.,0.)
    states = [replace(hover_state(p), position_m=(*target_xy[i],1.),
                      velocity_m_s=(*target_velocity_xy,0.)) for i in range(agents)]
    estimators = [ResidualEstimator3D(p, seed*101+i) for i in range(agents)]
    wind_nodes = [HiveNode(name, [0.,0.,0.], learning_rate=0.12) for name in ids]
    inboxes = [RobustWindInbox(node, peer_keys={name: keys[name] for name in ids if name != node.agent_id})
               for node in wind_nodes] if use_hive and aggregation == "robust" else []
    spectral_inboxes = [None] * agents
    hybrid_inboxes = [None] * agents
    hybrid_observations = [None] * agents
    hybrid_samples = [None] * agents
    hybrid_projector = MixerProjector(library) if use_hive and aggregation == "hybrid" else None
    gyro = [tuple(gyro_bias[j] + nav_sensors[i].gauss(0, gyro_noise) for j in range(3)) for i in range(agents)]
    noise_options = {"position_noise": position_noise, "velocity_noise": velocity_noise,
                         "attitude_noise": attitude_noise, "motor_noise": motor_noise}
    measurements = [sample_navigation(state, nav_sensors[i], **noise_options) for i, state in enumerate(states)]
    core_ready = [False] * agents
    pending: dict[int, list[tuple[int, bytes]]] = {}
    observed_edges = []  # Only populated when an outbound visualization observer is enabled.
    sent = lost = delivered = accepted = stale = invalid = masked_z = core_updates = core_invalid = 0
    squared_wind = squared_alt = squared_trajectory = squared_health = squared_tilt = 0.0
    saturated_count = count = 0
    max_tilt = 0.0
    unsafe = [False] * agents
    per_alt = [0.0] * agents
    per_trajectory = [0.0] * agents
    last_unsettled_tick = [99] * agents
    per_tilt = [0.0] * agents
    per_saturated = [0] * agents
    final_true_health = [(1.,) * 4 for _ in ids]

    with ExitStack() as stack:
        cores = [stack.enter_context(CoreModel(library)) for _ in ids]
        for tick in range(steps):
            event = tick >= 100
            # A preplanned route, not an observed or true state, brings an
            # isolated scout within neighbor range after the event starts.
            if formation == "isolated_scout" and event:
                target_xy[0] = (-1.5,0.)
            if formation == "translating_column":
                target_xy = [(origin[0]+target_velocity_xy[0]*(tick+1)*dt, origin[1]) for origin in target_origins]
            for i in range(agents):
                true_wind = (environment_field.force(states[i].position_m, (tick-100)*dt)
                             if event and scenario in ("wind", "rotor_wind", "heterogeneous") else (0.,0.,0.))
                # Heterogeneous case retains the original population; rotor scenarios
                # inject a single configurable fault into one agent and rotor.
                if scenario == "heterogeneous":
                    local_efficiency = 1.0 if i % 4 == 0 else (0.75, 0.85, 0.60)[(i-1) % 3]
                    local_rotor = i % 4
                elif scenario in ("rotor", "rotor_wind") and i == fault_agent:
                    local_efficiency, local_rotor = fault_efficiency, fault_rotor
                else:
                    local_efficiency, local_rotor = 1.0, 0
                true_health = tuple(local_efficiency if event and r == local_rotor else 1.0 for r in range(4))
                final_true_health[i] = true_health
                observation, measured_motors = measurements[i]
                predicted_health = estimators[i].latent(measured_motors, observation.velocity_m_s).local.rotor_efficiency if adaptive else (1.,) * 4
                wind_est = tuple(wind_nodes[i].latent) if adaptive else (0.,) * 3
                if aggregation == "hybrid" and use_hive and hybrid_inboxes[i] is not None:
                    inbox = hybrid_inboxes[i]
                    # Only measured navigation and the LODO field are used.
                    if (inbox.last_result is not None and inbox.last_result.gamma[inbox.index] > 0
                            and tick-inbox.last_processed <= inbox.ttl):
                        forecast = inbox.predict_future(observation.position_m, observation.velocity_m_s, tick)
                        if forecast is not None and forecast.used:
                            inbox.prediction_count += 1
                            local_sample = hybrid_samples[i]
                            valid_z = local_sample is not None and not local_sample[1]
                            correction = inbox.correction(forecast, axis_valid=(True, True, valid_z), local=wind_est)
                            wind_est = tuple(wind_est[a]+correction[a] for a in range(3))
                            for a in range(3):
                                inbox.fusion_count[a] += abs(correction[a]) > 1e-12
                command, saturated = baseline_control(p, observation, gyro[i], predicted_health, wind_est,
                                                      max_tilt_rad=math.radians(max_tilt_deg), target_xy=target_xy[i], target_velocity_xy=target_velocity_xy)
                before = states[i]
                result = step(p, before, command, true_health, true_wind, dt)
                states[i] = result.state
                rng = sensors[i]
                gyro[i] = tuple(states[i].omega_rad_s[j] + gyro_bias[j] + rng.gauss(0, gyro_noise) for j in range(3))
                accel = tuple(result.specific_force_body[j] + accel_bias[j] + rng.gauss(0, accel_noise) for j in range(3))
                next_observation, measured_motors = sample_navigation(states[i], nav_sensors[i], **noise_options)
                measurements[i] = (next_observation, measured_motors)
                measured_world_specific = rotate(observation.quaternion, accel)
                linear_accel = (measured_world_specific[0], measured_world_specific[1], measured_world_specific[2]-p.gravity_m_s2)
                if telemetry_sink is not None:
                    telemetry_sink(tick, ids[i], observation.quaternion, observation.velocity_m_s, gyro[i], accel, command)
                core_result = cores[i].update(gyro[i], linear_accel, command, dt)
                core_invalid += core_result.status == -1
                core_updates += core_result.status == 1
                core_ready[i] = core_result.status == 1
                if adaptive:
                    estimators[i].update(observation, measured_motors, gyro[i], accel, dt)
                    if hybrid_projector is not None and estimators[i].residual_ready:
                        # Build nominal mixer columns from measured motor speeds,
                        # assumed vehicle parameters and measured attitude only.
                        matrix = p.allocation_matrix()
                        columns = []
                        for rotor, motor in enumerate(measured_motors):
                            world = rotate(observation.quaternion, (0., 0., p.max_thrust_n*motor*motor/p.mass_kg))
                            columns.append((*world, *(matrix[a][rotor]*motor*motor for a in (1,2,3))))
                        projection = hybrid_projector.project(estimators[i].nominal_sample_residual,
                                                              estimators[i].torque_residual, columns)
                        hybrid_observations[i] = observation
                        hybrid_samples[i] = (tuple(max(-5., min(5., v)) for v in projection.environmental_acceleration),
                                             projection.fault_suspected or not projection.explained or
                                             estimators[i].fault_suspected or max(estimators[i].loss) > .04)
                    # Only local neural environmental estimates enter the wind node.
                    latent = estimators[i].latent(measured_motors, next_observation.velocity_m_s)
                    wind_nodes[i].adapt_local(list(latent.environment.wind_accel_m_s2))
                tilt = math.degrees(math.acos(max(-1., min(1., rotate(states[i].quaternion, (0., 0., 1.))[2]))))
                if i >= attack_count:
                    max_tilt = max(max_tilt, tilt)
                unsafe[i] |= tilt > 45 or not 0 < states[i].position_m[2] < 5 or math.hypot(states[i].position_m[0]-target_xy[i][0], states[i].position_m[1]-target_xy[i][1]) > 5
                if event:
                    is_honest = i >= attack_count
                    count += is_honest
                    trajectory_sq = sum((states[i].position_m[j] - (1.0 if j == 2 else target_xy[i][j]))**2 for j in range(3))
                    squared_trajectory += trajectory_sq * is_honest
                    per_trajectory[i] += trajectory_sq
                    if trajectory_sq > 0.5**2 or tilt > 5.0:
                        last_unsettled_tick[i] = tick
                    squared_alt += (states[i].position_m[2]-1.0)**2 * is_honest
                    squared_tilt += tilt**2 * is_honest
                    saturated_count += saturated * is_honest
                    per_alt[i] += (states[i].position_m[2]-1.0)**2
                    per_tilt[i] += tilt**2
                    per_saturated[i] += saturated
                    squared_wind += sum((wind_est[j]-true_wind[j]/p.mass_kg)**2 for j in range(3))/3 * is_honest
                    squared_health += sum((predicted_health[j]-true_health[j])**2 for j in range(4))/4 * is_honest
            if use_hive and tick % send_interval == 0:
                for sender, node in enumerate(wind_nodes):
                    # No broadcast on initialization or rejected local telemetry.
                    if not core_ready[sender]:
                        continue
                    # Local actuator suspicion blocks the vertical axis entirely;
                    # it is never represented as a zero-valued wind sample.
                    est = estimators[sender]
                    valid_z = not (est.fault_suspected or max(est.loss) > 0.04)
                    attacker = tick >= 100 and sender < attack_count
                    if aggregation == "hybrid":
                        if agents < 2 or est.calibration_samples < 50:
                            continue
                        if hybrid_inboxes[sender] is None:
                            inbox = HybridWindInbox(node, peer_keys={name: keys[name] for name in ids if name != node.agent_id},
                                own_key=keys[ids[sender]], sigma=tuple(max(.005, v) for v in est.noise_std),
                                library=library, window=spectral_window, dt=dt, ttl_steps=max(60, max_delay+send_interval))
                            hybrid_inboxes[sender] = stack.enter_context(_closing(inbox))
                        if hybrid_samples[sender] is None:
                            continue
                        values, projected_fault = hybrid_samples[sender]
                        if attacker:
                            values = _attack(values, attack_type, tick, send_interval)
                            projected_fault = False  # insider may lie about health
                        try:
                            frame = encode_hybrid_sample(ids[sender], tick, hybrid_observations[sender].position_m,
                                                         values, projected_fault, node.confidence, key=keys[ids[sender]])
                        except ProtocolError:
                            invalid += 1
                            continue
                        hybrid_inboxes[sender].add_local(frame, tick)
                    elif aggregation == "spectral":
                        # Sigma is calibrated from each receiver's observed residuals,
                        # never from injected simulator noise or true fault/wind.
                        if agents < 2 or est.calibration_samples < 50:
                            continue
                        if spectral_inboxes[sender] is None:
                            inbox = SpectralWindInbox(node, peer_keys={name: keys[name] for name in ids if name != node.agent_id},
                                own_key=keys[ids[sender]], sigma=tuple(max(.005, v) for v in est.noise_std),
                                library=library, window=spectral_window, ttl_steps=max(60, max_delay+send_interval))
                            spectral_inboxes[sender] = stack.enter_context(_closing(inbox))
                        values = tuple(est.sample_residual)
                        if attacker:
                            values = _attack(values, attack_type, tick, send_interval)
                        frame = encode_spectral_residual(ids[sender], tick, values, node.confidence, key=keys[ids[sender]])
                        spectral_inboxes[sender].add_local(frame, tick)
                    else:
                        values = tuple(node.latent)
                        if attacker:
                            values = _attack(values, attack_type, tick, send_interval)
                            valid_z = True  # malicious sender falsely claims validity
                        masked_z += not valid_z
                        frame = encode_masked_wind(ids[sender], tick, values, node.confidence,
                                                   key=keys[ids[sender]], axis_valid=(True, True, valid_z))
                    for recipient in range(agents):
                        if recipient == sender:
                            continue
                        sent += 1
                        if links.random() < loss:
                            lost += 1
                        else:
                            due = tick + links.randint(0, max_delay)
                            pending.setdefault(due, []).append((recipient, frame))
            for recipient, frame in pending.pop(tick, []):
                delivered += 1
                try:
                    target_inbox = (inboxes[recipient] if aggregation == "robust" else
                                    hybrid_inboxes[recipient] if aggregation == "hybrid" else spectral_inboxes[recipient])
                    if target_inbox is None:
                        stale += 1
                        continue
                    if target_inbox.receive(frame, now=tick):
                        accepted += 1
                        if visualization_sink is not None:
                            message, _ = verify_authenticated(frame, keys=keys)
                            observed_edges.append({'sender': message.packet.sender_id, 'recipient': ids[recipient],
                                                   'sequence': message.sequence, 'received_time_s': tick*dt})
                    else:
                        stale += 1
                except ProtocolError:
                    # Malformed, forged, wrong-schema or out-of-range traffic is dropped.
                    invalid += 1
            active_inboxes = inboxes if aggregation == "robust" else (hybrid_inboxes if aggregation == "hybrid" else spectral_inboxes)
            for i, inbox in enumerate(active_inboxes):
                if inbox is None:
                    continue
                est = estimators[i]
                reliable_z = not (est.fault_suspected or max(est.loss) > 0.04)
                inbox.fuse(tick, axis_valid=(True, True, reliable_z))
            # Outbound-only observer. Ground truth is isolated in the visualization
            # namespace and is never passed back into the control/fusion pipeline.
            if visualization_sink is not None and tick % max(1, round(.04/dt)) == 0:
                # Predictions and accepted anchor copies use observed data only.
                # Ground truth is evaluated separately, exclusively for the viewer.
                grid_positions = [(float(x), float(y), 1.) for x in (-2, 0, 2) for y in (-2, 0, 2)]
                viewer_inbox = hybrid_inboxes[0]
                anchors = []
                field_grid = []
                if viewer_inbox is not None and viewer_inbox.last_result is not None:
                    anchors = [viewer_inbox.filter.anchor(i) for i in range(viewer_inbox.last_result.anchors)]
                    for point in grid_positions:
                        prediction = viewer_inbox.filter.predict(viewer_inbox.index, point, tick*dt)
                        field_grid.append({'position_m': list(point), 'acceleration_m_s2': list(prediction.mean),
                                           'variance': list(prediction.variance), 'used_axis': list(prediction.used_axis)})
                real_grid = [{'position_m': list(point), 'acceleration_m_s2': [v/p.mass_kg for v in (
                    environment_field.force(point, (tick-100)*dt) if event and
                    scenario in ("wind", "rotor_wind", "heterogeneous") else (0.,0.,0.))]}
                    for point in grid_positions]
                visualization_sink({
                    "time_s": tick*dt,
                    "drones": [{'id': ids[i], 'position_m': list(measurements[i][0].position_m),
                                'quaternion': list(measurements[i][0].quaternion),
                                'estimated_rotor_efficiency': list(estimators[i].efficiency())} for i in range(agents)],
                    "anchors": anchors, "rbf_grid": field_grid, "authenticated_edges": list(observed_edges),
                    "measured_positions_m": [list(m[0].position_m) for m in measurements],
                    "planned_targets_xy": [list(v) for v in target_xy],
                    "visualization_ground_truth": {"positions_m": [list(s.position_m) for s in states],
                                                   "wind_grid": real_grid},
                    "hybrid_diagnostics": [None if x is None or x.last_result is None else {
                        "largest": list(x.last_result.largest), "critical": list(x.last_result.critical),
                        "effective": list(x.last_result.effective), "anchors": x.last_result.anchors,
                        "processed_time_s": x.last_processed*dt,
                        "degree": list(x.last_result.degree), "gamma": list(x.last_result.gamma),
                        "suspicious": list(x.last_result.suspicious),
                        "pending_scout": list(x.last_result.pending_scout),
                        "regime": [list(a) for a in x.last_result.regime],
                        "dirichlet": [list(a) for a in x.last_result.dirichlet],
                    } for x in hybrid_inboxes],
                })
                observed_edges.clear()
        active_inboxes = [x for x in (inboxes if aggregation == "robust" else (hybrid_inboxes if aggregation == "hybrid" else spectral_inboxes)) if x is not None]
        spectral_windows = sum(x.updates for x in spectral_inboxes if x is not None)
        spectral_ready = sum(x.ready for x in spectral_inboxes if x is not None)
        spectral_anomalies = tuple(tuple(x.last_result.anomaly) if x is not None and x.last_result else () for x in spectral_inboxes)
        spectral_local_faults = tuple(tuple(x.last_result.local_fault) if x is not None and x.last_result else () for x in spectral_inboxes)
        spectral_quarantines = tuple(tuple(x.ever_quarantined) if x is not None else () for x in spectral_inboxes)
        spectral_last = tuple(asdict(x.last_result) if x is not None and x.last_result else None for x in spectral_inboxes)
        final_core = tuple(core.state()[0] for core in cores)
    # A recovered trajectory must remain in the tight envelope to the end,
    # including at least one second of observations. Unrecovered is None.
    recovery = tuple((last + 1 - 100)*dt if (steps-1-last)*dt >= 1.0 else None
                     for last in last_unsettled_tick)
    return PipelineMetrics(math.sqrt(squared_wind/count), math.sqrt(squared_alt/count),
                           math.sqrt(squared_trajectory/count),
                           tuple(math.sqrt(v/(steps-100)) for v in per_trajectory), recovery,
                           math.sqrt(squared_tilt/count), max_tilt, saturated_count/count, sum(unsafe[attack_count:]),
                           tuple(math.sqrt(v/(steps-100)) for v in per_alt),
                           tuple(math.sqrt(v/(steps-100)) for v in per_tilt),
                           tuple(v/(steps-100) for v in per_saturated), tuple(unsafe),
                           math.sqrt(squared_health/count),
                           max(math.hypot(*state.position_m[:2]) for state in states[attack_count:]),
                           core_updates, core_invalid, sent, lost, delivered, accepted, stale, invalid, masked_z,
                           tuple(sum(inbox.fusion_count[i] for inbox in active_inboxes) for i in range(3)),
                           spectral_windows, spectral_ready, spectral_anomalies, spectral_local_faults, spectral_quarantines, spectral_last,
                           sum(len(x) for x in pending.values()),
                           tuple(est.efficiency() for est in estimators), tuple(final_true_health), final_core,
                           tuple(tuple(node.latent) for node in wind_nodes),
                           sum(x.updates for x in hybrid_inboxes if x is not None),
                           sum(x.ready for x in hybrid_inboxes if x is not None),
                           sum(x.prediction_count for x in hybrid_inboxes if x is not None),
                           tuple(tuple(x.ever_suspicious) if x is not None else () for x in hybrid_inboxes))


def evaluate(*, seeds: list[int], library: str | Path | None = None, agents=4, steps=300,
             dt=0.02, loss=0.2, max_delay=12, send_interval=5, scenario="heterogeneous",
             fault_agent=0, fault_rotor=0, fault_efficiency=0.6, wind_force=(0.4,-0.2,-0.6),
             gyro_noise=0.0005, accel_noise=0.02, gyro_bias=(0.001,-0.001,0.0005),
             accel_bias=(0.02,-0.01,0.03), max_tilt_deg=25., position_noise=0.002,
             velocity_noise=0.002, attitude_noise=0.0002, motor_noise=0.0002,
             include_spectral=False, include_hybrid=False, spectral_window=16, attack_count=0, attack_type="extreme", environment="uniform") -> dict:
    if not seeds or len(seeds) > 20 or len(set(seeds)) != len(seeds) or any(type(s) is not int for s in seeds):
        raise ValueError("seeds must contain 1–20 unique integers")
    if len(seeds)*agents*agents*steps*3 > 3_000_000:
        raise ValueError("evaluation budget exceeded")
    runs = []
    for seed in seeds:
        options = {"seed": seed, "library": library, "agents": agents, "steps": steps, "dt": dt, "loss": loss,
                       "max_delay": max_delay, "send_interval": send_interval, "scenario": scenario,
                       "fault_agent": fault_agent, "fault_rotor": fault_rotor, "fault_efficiency": fault_efficiency,
                       "wind_force": wind_force, "gyro_noise": gyro_noise, "accel_noise": accel_noise,
                       "gyro_bias": gyro_bias, "accel_bias": accel_bias, "max_tilt_deg": max_tilt_deg,
                       "position_noise": position_noise, "velocity_noise": velocity_noise,
                       "attitude_noise": attitude_noise, "motor_noise": motor_noise,
                       "attack_count": attack_count, "attack_type": attack_type, "spectral_window": spectral_window, "environment": environment}
        runs.append({"seed": seed, "baseline": asdict(simulate(**options, use_hive=False, adaptive=False)),
                     "solo": asdict(simulate(**options, use_hive=False)),
                     "hive": asdict(simulate(**options, use_hive=True))})
        if include_spectral:
            runs[-1]["spectral"] = asdict(simulate(**options, use_hive=True, aggregation="spectral"))
        if include_hybrid:
            runs[-1]["hybrid"] = asdict(simulate(**options, use_hive=True, aggregation="hybrid"))
    modes = ("baseline", "solo", "hive") + (("spectral",) if include_spectral else ()) + (("hybrid",) if include_hybrid else ())
    summary = {}
    for mode in modes:
        summary[mode] = {name: statistics.mean(run[mode][name] for run in runs)
                         for name in ("wind_rmse_m_s2", "altitude_rmse_m", "trajectory_rmse_m", "tilt_rmse_deg", "max_tilt_deg",
                                      "saturation_fraction", "unsafe_agents", "health_rmse", "max_horizontal_drift_m")}
    for mode in modes:
        recovery_values = [value for run in runs for value in run[mode]["per_agent_recovery_s"][attack_count:] if value is not None]
        summary[mode]["recovery_mean_s_recovered_only"] = statistics.mean(recovery_values) if recovery_values else None
        summary[mode]["recovered_agents"] = len(recovery_values)
        summary[mode]["total_agents"] = len(runs)*(agents-attack_count)
        summary[mode]["failure_rate"] = sum(run[mode]["unsafe_agents"] for run in runs)/(len(runs)*(agents-attack_count))
    pairs = (("solo", "baseline"), ("hive", "solo")) + ((("hybrid", "solo"),) if include_hybrid else ())
    summary["paired_regressions"] = {
        mode: {metric: sum(run[mode][metric] > run[reference][metric] + 1e-9 for run in runs)
               for metric in ("trajectory_rmse_m", "altitude_rmse_m", "tilt_rmse_deg", "unsafe_agents")}
        for mode, reference in pairs}
    for mode, reference in pairs:
        summary["paired_regressions"][mode]["agent_trajectory_rmse_m"] = sum(
            run[mode]["per_agent_trajectory_rmse_m"][i] > run[reference]["per_agent_trajectory_rmse_m"][i] + 1e-9
            for run in runs for i in range(attack_count, agents))
        summary["paired_regressions"][mode]["agent_altitude_rmse_m"] = sum(
            run[mode]["per_agent_altitude_rmse_m"][i] > run[reference]["per_agent_altitude_rmse_m"][i] + 1e-9
            for run in runs for i in range(attack_count, agents))
    if scenario in ("rotor", "rotor_wind"):
        for mode in ("baseline", "solo", "hive"):
            summary[mode]["fault_agent_altitude_rmse_m"] = statistics.mean(
                run[mode]["per_agent_altitude_rmse_m"][fault_agent] for run in runs)
            summary[mode]["fault_agent_tilt_rmse_deg"] = statistics.mean(
                run[mode]["per_agent_tilt_rmse_deg"][fault_agent] for run in runs)
    for metric in ("wind_rmse_m_s2", "altitude_rmse_m", "health_rmse", "max_horizontal_drift_m"):
        summary["hive"][f"runs_with_lower_{metric}"] = sum(
            run["hive"][metric] < run["solo"][metric] for run in runs)
    applied_wind = wind_force if scenario in ("wind", "rotor_wind", "heterogeneous") else (0., 0., 0.)
    return {"warning": "Simulation only; public test keys, no real transport or flight validation.",
            "vehicle": asdict(QuadParams()), "settings": {"seeds": seeds, "agents": agents, "steps": steps, "dt": dt, "loss": loss,
                         "max_delay_steps": max_delay, "send_interval_steps": send_interval,
                         "scenario": scenario, "environment": environment, "attack_count": attack_count, "attack_type": attack_type,
                         "spectral_window": spectral_window, "include_spectral": include_spectral, "include_hybrid": include_hybrid, "max_tilt_deg": max_tilt_deg, "event_step": 100, "fault_agent": fault_agent,
                         "fault_rotor": fault_rotor, "fault_efficiency": fault_efficiency,
                         "configured_wind_force_n": wind_force, "applied_event_wind_force_n": applied_wind if environment == "uniform" else None,
                         "gyro_noise_std": gyro_noise,
                         "accel_noise_std": accel_noise, "gyro_bias": gyro_bias, "accel_bias": accel_bias,
                         "position_noise_std_m": position_noise, "velocity_noise_std_m_s": velocity_noise,
                         "attitude_noise_std_rad": attitude_noise, "motor_noise_std": motor_noise},
            "summary": summary, "runs": runs}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--library", type=Path, help="path to CMake-built C ABI shared library")
    parser.add_argument("--seeds", type=int, default=3)
    parser.add_argument("--seed-start", type=int, default=0)
    parser.add_argument("--agents", type=int, default=4)
    parser.add_argument("--steps", type=int, default=300)
    parser.add_argument("--dt", type=float, default=0.02)
    parser.add_argument("--loss", type=float, default=0.2)
    parser.add_argument("--max-delay", type=int, default=12)
    parser.add_argument("--send-interval", type=int, default=5)
    parser.add_argument("--scenario", choices=("healthy", "rotor", "wind", "rotor_wind", "heterogeneous"), default="heterogeneous")
    parser.add_argument("--environment", choices=("uniform", "shear", "gust", "vortex"), default="uniform")
    parser.add_argument("--spectral", action="store_true")
    parser.add_argument("--hybrid", action="store_true", help="include experimental spatial-RBF mode")
    parser.add_argument("--spectral-window", type=int, default=16)
    parser.add_argument("--attack-count", type=int, default=0)
    parser.add_argument("--attack-type", choices=("extreme", "inverted", "oscillatory"), default="extreme")
    parser.add_argument("--max-tilt-deg", type=float, default=25.)
    parser.add_argument("--position-noise", type=float, default=.002)
    parser.add_argument("--velocity-noise", type=float, default=.002)
    parser.add_argument("--attitude-noise", type=float, default=.0002)
    parser.add_argument("--motor-noise", type=float, default=.0002)
    parser.add_argument("--fault-agent", type=int, default=0)
    parser.add_argument("--fault-rotor", type=int, default=0)
    parser.add_argument("--fault-efficiency", type=float, default=0.6)
    parser.add_argument("--wind", type=float, nargs=3, default=(0.4, -0.2, -0.6), metavar=("X", "Y", "Z"))
    parser.add_argument("--gyro-noise", type=float, default=0.0005)
    parser.add_argument("--accel-noise", type=float, default=0.02)
    parser.add_argument("--gyro-bias", type=float, nargs=3, default=(0.001, -0.001, 0.0005), metavar=("X", "Y", "Z"))
    parser.add_argument("--accel-bias", type=float, nargs=3, default=(0.02, -0.01, 0.03), metavar=("X", "Y", "Z"))
    args = parser.parse_args()
    if not 1 <= args.seeds <= 20:
        parser.error("--seeds must be between 1 and 20")
    try:
        result = evaluate(seeds=list(range(args.seed_start,args.seed_start+args.seeds)), library=args.library,
                          agents=args.agents, steps=args.steps, dt=args.dt, loss=args.loss,
                          max_delay=args.max_delay, send_interval=args.send_interval, scenario=args.scenario,
                          fault_agent=args.fault_agent, fault_rotor=args.fault_rotor,
                          fault_efficiency=args.fault_efficiency, wind_force=args.wind,
                          gyro_noise=args.gyro_noise, accel_noise=args.accel_noise,
                          gyro_bias=args.gyro_bias, accel_bias=args.accel_bias, max_tilt_deg=args.max_tilt_deg,
                          position_noise=args.position_noise, velocity_noise=args.velocity_noise,
                          attitude_noise=args.attitude_noise, motor_noise=args.motor_noise,
                          include_spectral=args.spectral, include_hybrid=args.hybrid, spectral_window=args.spectral_window,
                          attack_count=args.attack_count, attack_type=args.attack_type, environment=args.environment)
    except (ValueError, RuntimeError) as exc:
        parser.error(str(exc))
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
