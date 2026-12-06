"""Native ABI, environmental schema, and end-to-end simulation checks."""
import ctypes
import json
import math
import subprocess
import sys

import pytest

from core.binding import CoreModel
from hive.auth import AuthenticationError, encode_authenticated, verify_authenticated
from hive.consensus import HiveNode, quantize_latent
from hive.protocol import ENVIRONMENT_WIND_SCHEMA, Message, ProtocolError
from hive.wind import WindInbox, encode_wind
from sim.run_integrated import evaluate, simulate


def test_ctypes_core_parity_and_validation(core_library):
    with CoreModel(core_library, learning_rate=0.1, decay=1) as core:
        assert core.update((0,0,0), (0,0,0), (.25,)*4, .01).status == 0
        result = core.update((.01,0,0), (0,0,0), (.25,)*4, .01)
        assert result.status == 1
        assert result.residual == pytest.approx((1,0,0,0), abs=1e-5)
        latent, confidence = core.state()
        assert latent[0] == pytest.approx(.1, abs=1e-6)
        assert math.isfinite(confidence)
        before = core.state()
        for gyro, accel, motor, dt in [((float('nan'),0,0),(0,0,0),(.25,)*4,.01),
                                       ((0,0,0),(0,0,0),(1.01,0,0,0),.01),
                                       ((0,0,0),(0,0,0),(.25,)*4,0),
                                       ((0,0,0),(0,0,0),(.25,)*4,1.1)]:
            assert core.update(gyro,accel,motor,dt).status == -1
            assert core.state() == before
        with pytest.raises(ValueError):
            core.update((0,0),(0,0,0),(.25,)*4,.01)
        core.reset()
        assert core.state()[0] == (0.,)*8
    with pytest.raises(RuntimeError):
        core.state()
    with pytest.raises(ValueError):
        CoreModel(core_library, learning_rate=float('nan'))


def test_c_abi_rejects_bad_counts_and_null_pointers(core_library):
    lib = ctypes.CDLL(str(core_library))
    floatp = ctypes.POINTER(ctypes.c_float)
    lib.hm_create.argtypes = [ctypes.c_float,ctypes.c_float]
    lib.hm_create.restype = ctypes.c_void_p
    lib.hm_destroy.argtypes = [ctypes.c_void_p]
    lib.hm_update.argtypes = [ctypes.c_void_p,floatp,ctypes.c_size_t,floatp,ctypes.c_size_t,
                             floatp,ctypes.c_size_t,ctypes.c_float,floatp,ctypes.c_size_t]
    lib.hm_update.restype = ctypes.c_int
    handle = lib.hm_create(.1,1.)
    try:
        v = (ctypes.c_float*4)(0,0,0,0)
        assert lib.hm_update(handle,v,2,v,3,v,4,.01,v,4) == -2
        assert lib.hm_update(handle,None,3,v,3,v,4,.01,v,4) == -2
        assert lib.hm_update(None,v,3,v,3,v,4,.01,v,4) == -2
    finally:
        lib.hm_destroy(handle)


def test_environment_only_schema_and_authenticated_isolation():
    key = bytes(range(32))
    node = HiveNode('receiver',[0.,0.,0.])
    inbox = WindInbox(node,peer_keys={'peer': key})
    frame = encode_wind('peer',1,[.2,-.1,.4],.8,key=key)
    message, _ = verify_authenticated(frame,keys={'peer':key})
    assert message.schema == ENVIRONMENT_WIND_SCHEMA
    assert len(message.packet.payload) == 3  # No rotor health or native latent fields.
    assert inbox.receive(frame)
    assert not inbox.receive(frame)
    before = node.latent[:]
    local_health = quantize_latent('peer',[.5]*8,.8)
    wrong = encode_authenticated(Message(ENVIRONMENT_WIND_SCHEMA,2,local_health),key=key)
    with pytest.raises(ProtocolError):
        inbox.receive(wrong)
    wrong_schema = encode_authenticated(Message(1,2,quantize_latent('peer',[1.,1.,1.],.8)),key=key)
    with pytest.raises(ProtocolError):
        inbox.receive(wrong_schema)
    oversized = encode_authenticated(Message(ENVIRONMENT_WIND_SCHEMA,2,quantize_latent('peer',[6.,0.,0.],.8)),key=key)
    with pytest.raises(ProtocolError):
        inbox.receive(oversized)
    forged = encode_wind('peer',2,[0.,0.,0.],.8,key=bytes(reversed(key)))
    with pytest.raises(AuthenticationError):
        inbox.receive(forged)
    assert node.latent == before
    assert inbox.receive(encode_wind('peer',2,[0.,0.,0.],.8,key=key))


def test_paired_no_delivery_equals_solo_and_native_receives_telemetry(core_library):
    args = {'seed': 0,'library': core_library,'agents': 3,'steps': 120,'loss': 1.0,'max_delay': 12}
    solo = simulate(**args,use_hive=False)
    hive = simulate(**args,use_hive=True)
    assert solo.wind_rmse_m_s2 == hive.wind_rmse_m_s2
    assert solo.altitude_rmse_m == hive.altitude_rmse_m
    assert solo.final_core_latents == hive.final_core_latents
    assert hive.messages_sent == hive.messages_lost > 0
    assert hive.messages_accepted == hive.messages_delivered == 0
    assert hive.core_updates == 3*119 and hive.core_invalid == 0
    assert any(any(value != 0 for value in latent) for latent in hive.final_core_latents)


def test_reordering_and_loss_counters(core_library):
    opts = {'seed': 2,'library': core_library,'agents': 4,'steps': 160,'loss': .2,'max_delay': 12,'send_interval': 5}
    a = simulate(**opts,use_hive=True)
    assert a == simulate(**opts,use_hive=True)
    assert a.messages_sent == a.messages_lost + a.messages_delivered + a.messages_in_flight
    assert a.messages_delivered == a.messages_accepted + a.messages_stale
    assert a.messages_lost > 0 and a.messages_stale > 0 and a.messages_accepted > 0
    no_delay = simulate(**(opts | {'max_delay':0}),use_hive=True)
    assert no_delay.messages_stale == 0


def test_pipeline_benchmark_and_cli(core_library):
    options = {'seeds': [0,1],'library': core_library,'agents': 2,'steps': 120}
    report = evaluate(**options)
    assert report == evaluate(**options)
    assert len(report['runs']) == 2
    result = subprocess.run([sys.executable,'-m','sim.run_integrated','--library',str(core_library),
                             '--seeds','1','--agents','2','--steps','120'],capture_output=True,text=True,check=True)
    assert json.loads(result.stdout)['runs'][0]['hive']['core_updates'] == 238
    with pytest.raises(ValueError):
        simulate(seed=0,use_hive=True,library=core_library,steps=109)


def test_core_time_step_boundaries_and_local_extremes(core_library):
    with CoreModel(core_library) as model:
        assert model.update((0,0,0), (0,0,0), (0,0,0,0), 0.0001).status == 0
        assert model.update((0,0,0), (0,0,0), (0,0,0,0), 1.0).status == 1
        before = model.state()
        for dt in (0.00009, 1.0001, float('nan')):
            assert model.update((0,0,0), (0,0,0), (0,0,0,0), dt).status == -1
            assert model.state() == before
        assert model.update((1e38,0,0), (0,0,1e38), (1,1,1,1), 0.01).status == 1
        latent, confidence = model.state()
        assert all(math.isfinite(x) and abs(x) <= (2 if i < 4 else .5) for i,x in enumerate(latent))
        assert math.isfinite(confidence)


@pytest.mark.parametrize("rotor", range(4))
def test_integrated_baseline_healthy_vs_single_rotor_fault(core_library, rotor):
    options = {'seed': 11, 'library': core_library, 'agents': 1, 'steps': 180, 'use_hive': False,
                   'adaptive': False, 'gyro_noise': 0.0, 'accel_noise': 0.0,
                   'gyro_bias': (0., 0., 0.), 'accel_bias': (0., 0., 0.), 'fault_rotor': rotor,
                   'position_noise': 0., 'velocity_noise': 0., 'attitude_noise': 0., 'motor_noise': 0.}
    healthy = simulate(**options, scenario="healthy")
    fault = simulate(**options, scenario="rotor", fault_efficiency=0.6)
    assert healthy.altitude_rmse_m == pytest.approx(0, abs=1e-9)
    assert healthy.tilt_rmse_deg == pytest.approx(0, abs=1e-6)
    assert healthy.unsafe_agents == 0
    assert healthy.final_true_health == ((1., 1., 1., 1.),)
    assert fault.final_true_health[0][rotor] == 0.6
    assert all(v == 1 for i, v in enumerate(fault.final_true_health[0]) if i != rotor)
    assert fault.tilt_rmse_deg > 1.0
    assert fault.altitude_rmse_m > 0
    assert fault.core_updates == healthy.core_updates == 179
    assert fault.core_invalid == healthy.core_invalid == 0
    assert fault.final_core_latents != healthy.final_core_latents
    assert fault.per_agent_altitude_rmse_m[0] == pytest.approx(fault.altitude_rmse_m)


def test_scenarios_and_injection_parameters_are_reproducible(core_library):
    options = {'seed': 17, 'library': core_library, 'agents': 2, 'steps': 120, 'use_hive': False,
                   'scenario': "rotor_wind", 'fault_agent': 1, 'fault_rotor': 2, 'fault_efficiency': 0.4,
                   'wind_force': (0.2, -0.3, -0.5), 'gyro_noise': 0.002, 'accel_noise': 0.03}
    result = simulate(**options)
    assert result == simulate(**options)
    assert result.final_true_health == ((1., 1., 1., 1.), (1., 1., .4, 1.))
    bad = [{'scenario': "bad"}, {'fault_agent': 2}, {'fault_rotor': 4},
           {'fault_efficiency': float("nan")}, {'wind_force': (0., 0.)},
           {'gyro_noise': -1}, {'accel_bias': (0., 0., float("nan"))},
           {'use_hive': True, 'adaptive': False}]
    for change in bad:
        with pytest.raises(ValueError):
            simulate(**(options | change))


def test_paired_summary_exposes_baseline_and_fault_agent(core_library):
    report = evaluate(seeds=[0, 1], library=core_library, agents=1, steps=120,
                      scenario="rotor", fault_rotor=3)
    assert set(report["summary"]) == {"baseline", "solo", "hive", "paired_regressions"}
    for mode in ("baseline", "solo", "hive"):
        assert report["summary"][mode]["fault_agent_altitude_rmse_m"] >= 0
        assert report["summary"][mode]["fault_agent_tilt_rmse_deg"] > 0
        for run in report["runs"]:
            assert run[mode]["core_updates"] == 119
    assert report["settings"]["fault_rotor"] == 3


def test_stage_one_cli_records_true_scenario_and_vehicle(core_library):
    result = subprocess.run([sys.executable, '-m', 'sim.run_integrated', '--library', str(core_library),
                             '--seeds', '1', '--agents', '1', '--steps', '120', '--scenario', 'rotor',
                             '--fault-rotor', '2', '--fault-efficiency', '0.6'],
                            capture_output=True, text=True, check=True)
    data = json.loads(result.stdout)
    assert data['vehicle']['mass_kg'] > 0
    assert len(data['vehicle']['inertia_kg_m2']) == 3
    assert len(data['vehicle']['rotor_positions_m']) == 4
    assert data['settings']['scenario'] == 'rotor'
    assert data['settings']['applied_event_wind_force_n'] == [0., 0., 0.]
    assert data['runs'][0]['baseline']['final_true_health'] == [[1., 1., 0.6, 1.]]
    assert data['runs'][0]['baseline']['core_updates'] == 119
    assert data['runs'][0]['baseline']['messages_sent'] == 0


def test_integrated_world_wind_changes_flight_and_native_telemetry(core_library):
    options = {'seed': 5, 'library': core_library, 'agents': 1, 'steps': 150, 'use_hive': False, 'adaptive': False,
                   'gyro_noise': 0., 'accel_noise': 0., 'gyro_bias': (0., 0., 0.), 'accel_bias': (0., 0., 0.)}
    healthy = simulate(**options, scenario="healthy")
    wind = simulate(**options, scenario="wind", wind_force=(1., -0.5, -0.3))
    assert healthy.wind_rmse_m_s2 == 0
    assert wind.wind_rmse_m_s2 == pytest.approx(math.sqrt((1.0 + .25 + .09) / 3))
    assert wind.max_horizontal_drift_m > healthy.max_horizontal_drift_m
    assert wind.altitude_rmse_m > healthy.altitude_rmse_m
    assert wind.final_core_latents != healthy.final_core_latents
    assert wind.core_updates == 149 and wind.core_invalid == 0


def test_residual_latent_scopes_are_explicit():
    from sim.quad3d import QuadParams, hover_state
    from sim.quad3d_control import ResidualEstimator3D
    p = QuadParams()
    estimator = ResidualEstimator3D(p, 4)
    state = hover_state(p)
    estimator.loss[2] = .4
    estimator.torque_residual = [1., 2., 3.]
    latent = estimator.latent(state.motor_speed, state.velocity_m_s)
    assert latent.local.rotor_efficiency == (1., 1., .6, 1.)
    assert latent.local.torque_residual_nm == (1., 2., 3.)
    assert len(latent.environment.wind_accel_m_s2) == 3
    # Local snapshots are immutable and are not part of the wind-only frame.
    key = bytes(range(32))
    frame = encode_wind('agent', 1, latent.environment.wind_accel_m_s2, 1., key=key)
    message, _ = verify_authenticated(frame, keys={'agent': key})
    assert len(message.packet.payload) == 3
    estimator.loss[2] = 0.
    assert latent.local.rotor_efficiency[2] == .6


def test_pipeline_drops_forged_and_replayed_frames(core_library, monkeypatch):
    import sim.run_integrated as pipeline
    original = pipeline.encode_masked_wind
    cache = {}
    def corrupted_then_replayed(sender, sequence, wind, confidence, *, key, axis_valid):
        frame = original(sender, sequence, wind, confidence, key=key, axis_valid=axis_valid)
        if sequence == 5:
            return frame[:-1] + bytes([frame[-1] ^ 1])
        if sequence == 20:
            return encode_authenticated(Message(1, sequence, quantize_latent(sender, [0., 0., 0.], confidence)), key=key)
        if sequence == 10:
            cache[sender] = frame
        if sequence == 15:
            return cache[sender]
        return frame
    monkeypatch.setattr(pipeline, 'encode_masked_wind', corrupted_then_replayed)
    result = pipeline.simulate(seed=1, use_hive=True, library=core_library, agents=2,
                               steps=120, loss=0, max_delay=0)
    assert result.messages_invalid == 4
    assert result.messages_stale == 2
    assert result.messages_accepted > 0
    assert result.messages_delivered == result.messages_accepted + result.messages_stale + result.messages_invalid
    assert result.messages_sent == result.messages_lost + result.messages_delivered + result.messages_in_flight


def test_recovery_failure_metrics_and_regressions_are_visible(core_library):
    healthy = evaluate(seeds=[0, 1], library=core_library, agents=2, steps=160,
                       scenario='healthy', gyro_noise=0., accel_noise=0.,
                       gyro_bias=(0., 0., 0.), accel_bias=(0., 0., 0.),
                       position_noise=0., velocity_noise=0., attitude_noise=0., motor_noise=0.)
    base = healthy['summary']['baseline']
    assert base['trajectory_rmse_m'] == pytest.approx(0., abs=1e-9)
    assert base['recovered_agents'] == base['total_agents'] == 4
    assert base['recovery_mean_s_recovered_only'] == 0
    assert base['failure_rate'] == 0
    r = healthy['summary']['paired_regressions']
    expected = sum(run['hive']['per_agent_trajectory_rmse_m'][i] >
                   run['solo']['per_agent_trajectory_rmse_m'][i] + 1e-9
                   for run in healthy['runs'] for i in range(2))
    assert r['hive']['agent_trajectory_rmse_m'] == expected
    failed = simulate(seed=0, library=core_library, agents=1, steps=300,
                      scenario='rotor', adaptive=False, use_hive=False)
    assert failed.per_agent_recovery_s == (None,)
    assert failed.trajectory_rmse_m > 0.5


def test_horizontal_position_cascade_yaw_and_tilt_saturation():
    from dataclasses import replace

    from sim.math3d import rotate
    from sim.quad3d import QuadParams, hover_state
    from sim.quad3d_control import desired_horizontal_attitude
    p = QuadParams()
    state = replace(hover_state(p), position_m=(1., 0., 1.))
    roll, pitch = desired_horizontal_attitude(state)
    assert abs(roll) < 1e-12 and pitch < 0  # tilt to accelerate toward origin
    yaw = math.pi/2
    turned = replace(state, quaternion=(math.cos(yaw/2), 0., 0., math.sin(yaw/2)))
    roll2, pitch2 = desired_horizontal_attitude(turned)
    assert roll2 < 0 and abs(pitch2) < 1e-12
    roll3, pitch3 = desired_horizontal_attitude(replace(state, position_m=(100., 100., 1.)),
                                                max_tilt_rad=0.2)
    q = (math.cos(roll3/2)*math.cos(pitch3/2), math.sin(roll3/2)*math.cos(pitch3/2),
         math.cos(roll3/2)*math.sin(pitch3/2), -math.sin(roll3/2)*math.sin(pitch3/2))
    assert math.acos(rotate(q, (0., 0., 1.))[2]) <= .2 + 1e-12
    assert desired_horizontal_attitude(state, (.5, 0., 0.))[1] < pitch
    with pytest.raises(ValueError):
        desired_horizontal_attitude(state, max_tilt_rad=1.0)


def test_residual_nominal_calibration_hysteresis_and_leakage():
    from sim.quad3d import QuadParams, hover_state
    from sim.quad3d_control import ResidualEstimator3D
    p = QuadParams()
    state = hover_state(p)
    est = ResidualEstimator3D(p, 7)
    def sample(z):
        est.update(state, state.motor_speed, (0., 0., 0.), (0., 0., p.gravity_m_s2 + z), .02)
    for i in range(100):
        sample(.02 + (.01 if i % 2 else -.01))
    assert est.calibration_samples == 50 and not est.active[2]
    assert est.output == [0., 0., 0.]
    assert est.noise_std[2] > 0
    for _ in range(100):
        sample(.42)
    assert est.active[2] and est.output[2] > .2
    for _ in range(250):
        sample(.02)
    assert not est.active[2] and abs(est.output[2]) < .001


def test_robust_swarm_outlier_vertical_gate_and_ttl():
    from hive.wind import RobustWindInbox, encode_masked_wind
    keys = {s: bytes([i])*32 for i, s in enumerate(('a', 'b', 'c'), 1)}
    node = HiveNode('receiver', [0., 0., 0.])
    inbox = RobustWindInbox(node, peer_keys=keys, ttl_steps=5)
    def frame(sender, seq, values, mask=(True, True, True)):
        return encode_masked_wind(sender, seq, values, .8, key=keys[sender], axis_valid=mask)
    assert inbox.receive(frame('a', 1, (.2, .2, .01)), now=1)
    assert inbox.receive(frame('b', 1, (.2, .2, .01)), now=1)
    assert inbox.receive(frame('c', 1, (4., 4., 4.), (True, True, False)), now=1)
    inbox.fuse(1)
    assert 0 < node.latent[0] < .1 and 0 < node.latent[1] < .1
    assert node.latent[2] == 0  # one masked peer blocks vertical quorum
    assert not inbox.receive(frame('a', 1, (.2, .2, .01)), now=1)
    assert inbox.receive(frame('c', 2, (.2, .2, .01)), now=2)
    before = tuple(node.latent)
    inbox.fuse(2)
    assert node.latent[2] > 0
    assert inbox.fusion_count[2] == 1
    inbox.fuse(10)  # expired peers cannot contribute
    assert node.latent[2] > before[2]
    assert inbox.fusion_count[2] == 1
    with pytest.raises(ProtocolError):
        inbox.receive(frame('a', 20, (.2, .2, .01)), now=10)


def test_integrated_components_see_observations_not_wind_or_rotor_truth(core_library, monkeypatch):
    import sim.run_integrated as pipeline
    from sim.quad3d_control import KinematicMeasurement, ResidualEstimator3D
    real_control, real_update, real_encode = pipeline.baseline_control, ResidualEstimator3D.update, pipeline.encode_masked_wind
    calls = {'control': 0, 'estimator': 0, 'packet': 0}
    def control(params, obs, gyro, efficiency, wind, **kwargs):
        assert type(obs) is KinematicMeasurement
        assert not hasattr(obs, 'wind_force_world') and not hasattr(obs, 'true_health')
        assert not hasattr(obs, 'efficiency') and not hasattr(obs, 'rotor_efficiency')
        calls['control'] += 1
        return real_control(params, obs, gyro, efficiency, wind, **kwargs)
    def update(self, obs, motors, gyro, accel, dt):
        assert type(obs) is KinematicMeasurement
        assert not hasattr(obs, 'wind_force_world') and not hasattr(obs, 'true_health')
        calls['estimator'] += 1
        return real_update(self, obs, motors, gyro, accel, dt)
    def encode(sender, sequence, wind, confidence, *, key, axis_valid):
        assert len(wind) == 3 and len(axis_valid) == 3
        calls['packet'] += 1
        return real_encode(sender, sequence, wind, confidence, key=key, axis_valid=axis_valid)
    monkeypatch.setattr(pipeline, 'baseline_control', control)
    monkeypatch.setattr(ResidualEstimator3D, 'update', update)
    monkeypatch.setattr(pipeline, 'encode_masked_wind', encode)
    pipeline.simulate(seed=0, use_hive=True, library=core_library, agents=4, steps=120)
    assert all(n > 0 for n in calls.values())


def test_vertical_gate_does_not_encode_masked_value():
    from hive.consensus import dequantize_latent
    from hive.wind import ROBUST_WIND_SCHEMA, encode_masked_wind
    key = bytes(range(32))
    frame = encode_masked_wind('peer', 1, (.4, -.1, -3.5), .8,
                               key=key, axis_valid=(True, True, False))
    message, _ = verify_authenticated(frame, keys={'peer': key})
    decoded = dequantize_latent(message.packet)
    assert message.schema == ROBUST_WIND_SCHEMA
    assert decoded[2] == 0 and decoded[5] == 0


def test_healthy_adaptation_falls_back_to_baseline(core_library):
    result = evaluate(seeds=[0, 1, 2], library=core_library, scenario='healthy', agents=4)
    for run in result['runs']:
        for metric in ('altitude_rmse_m', 'trajectory_rmse_m'):
            assert run['solo'][metric] == pytest.approx(run['baseline'][metric], abs=1e-12)
            assert run['hive'][metric] == pytest.approx(run['baseline'][metric], abs=1e-12)


def test_fault_evidence_masks_vertical_transmissions(core_library, monkeypatch):
    import sim.run_integrated as pipeline
    from hive.consensus import dequantize_latent
    original = pipeline.encode_masked_wind
    observed = []
    def capture(sender, sequence, wind, confidence, *, key, axis_valid):
        frame = original(sender, sequence, wind, confidence, key=key, axis_valid=axis_valid)
        message, _ = verify_authenticated(frame, keys={sender: key})
        observed.append((sender, sequence, axis_valid, dequantize_latent(message.packet)))
        return frame
    monkeypatch.setattr(pipeline, 'encode_masked_wind', capture)
    metrics = pipeline.simulate(seed=0, use_hive=True, library=core_library, agents=4,
                                steps=200, scenario='heterogeneous')
    assert metrics.messages_z_masked > 0
    gated = [(sender, vector) for sender, tick, mask, vector in observed if tick >= 120 and not mask[2]]
    assert len({sender for sender, _ in gated}) >= 2
    assert all(vector[2] == 0 and vector[5] == 0 for _, vector in gated)


def test_paired_horizontal_recovery_and_nominal_fallback(core_library):
    result = evaluate(seeds=[0, 1], library=core_library, agents=4, scenario='heterogeneous')
    assert result['summary']['solo']['recovered_agents'] > 0
    assert result['summary']['hive']['recovered_agents'] > 0
    assert result['summary']['solo']['trajectory_rmse_m'] < result['summary']['baseline']['trajectory_rmse_m']
    assert result['summary']['hive']['trajectory_rmse_m'] < result['summary']['baseline']['trajectory_rmse_m']
    assert all(run['hive']['axis_fusions'][0] > 0 and run['hive']['axis_fusions'][1] > 0
               for run in result['runs'])


def test_navigation_observations_are_noisy_deterministic_and_bounded():
    import random

    from sim.quad3d import QuadParams, hover_state
    from sim.run_integrated import sample_navigation
    p = QuadParams()
    state = hover_state(p)
    noise = {'position_noise': .002, 'velocity_noise': .002, 'attitude_noise': .0002, 'motor_noise': .0002}
    obs, motors = sample_navigation(state, random.Random(7), **noise)
    assert (obs, motors) == sample_navigation(state, random.Random(7), **noise)
    assert obs.position_m != state.position_m
    assert obs.velocity_m_s != state.velocity_m_s
    assert obs.quaternion != state.quaternion
    assert motors != state.motor_speed and all(0 <= m <= 1 for m in motors)
    assert sum(x*x for x in obs.quaternion) == pytest.approx(1., abs=1e-12)
    with pytest.raises(ValueError):
        simulate(seed=0, use_hive=False, position_noise=-1.)
