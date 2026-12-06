import pytest

from hive.auth import AuthenticationError
from hive.consensus import HiveNode
from hive.protocol import ProtocolError
from hive.wind import HybridWindInbox, encode_hybrid_sample


def test_hybrid_hmac_replay_and_synchronized_update(core_library):
    key0, key1 = bytes(range(32)), bytes(range(1,33))
    node = HiveNode('a', [0.,0.,0.])
    inbox = HybridWindInbox(node, peer_keys={'b': key1}, own_key=key0,
                            sigma=(.1,.1,.1), library=core_library, window=2, dt=.02)
    try:
        for tick in range(2):
            local = encode_hybrid_sample('a', tick, (0,0,1), (.2,0,0), False, .8, key=key0)
            peer = encode_hybrid_sample('b', tick, (.1,0,1), (.2,0,0), False, .8, key=key1)
            inbox.add_local(local, tick)
            assert inbox.receive(peer, now=tick)
            assert not inbox.receive(peer, now=tick)
            inbox.fuse(tick)
        assert inbox.ready == 1 and inbox.last_result.anchors == 2
        prediction = inbox.predict_future((0,0,1), (0,0,0), 2)
        assert prediction.used == 1
        bad = bytearray(peer); bad[-1] ^= 1
        with pytest.raises(AuthenticationError):
            inbox.receive(bytes(bad), now=3)
    finally:
        inbox.close()


def test_bad_hybrid_sample_rejected():
    key = bytes(range(32))
    for pos, r, fault in [((float('nan'),0,0),(0,0,0),False), ((0,0,0),(6,0,0),False),
                          ((0,0,0),(0,0,0),2)]:
        with pytest.raises(ProtocolError):
            encode_hybrid_sample('a', 0, pos, r, fault, .8, key=key)


def test_hybrid_pipeline_uses_measured_positions_and_lookahead(core_library, monkeypatch):
    import sim.run_integrated as pipeline
    observations = []
    encoded = []
    forecasts = []
    residual_inputs = []
    projections = []
    vertical_corrections = []
    serialized_samples = set()
    nav = pipeline.sample_navigation
    encode = pipeline.encode_hybrid_sample

    def sample(*args, **kwargs):
        observation, motors = nav(*args, **kwargs)
        observations.append(observation)
        return observation, motors

    def capture(sender, sequence, position, residual, fault, confidence, *, key):
        assert any(position is x.position_m for x in observations)  # not State3D.position_m
        assert type(fault) is bool and len(residual) == 3
        encoded.append((sender, sequence))
        frame = encode(sender, sequence, position, residual, fault, confidence, key=key)
        from hive.auth import verify_authenticated
        from hive.wind import _decode_hybrid_sample
        message, _ = verify_authenticated(frame, keys={sender:key})
        serialized_samples.add(_decode_hybrid_sample(message))
        return frame

    from core.binding import SpatialRbfFilter
    hybrid_update = SpatialRbfFilter.update

    def update(self, positions, residuals, fault, timestamp):
        for p, r, f in zip(positions, residuals, fault):
            assert (tuple(p), tuple(r), f) in serialized_samples
        return hybrid_update(self, positions, residuals, fault, timestamp)

    monkeypatch.setattr(SpatialRbfFilter, 'update', update)
    estimator_update = pipeline.ResidualEstimator3D.update
    mixer_project = pipeline.MixerProjector.project

    def measured_update(self, observation, motors, gyro, accel, dt):
        assert isinstance(observation, pipeline.KinematicMeasurement)
        estimator_update(self, observation, motors, gyro, accel, dt)
        if self.residual_ready:
            residual_inputs.append((self.nominal_sample_residual, self.torque_residual, observation, motors, self.p))

    def project(self, acceleration, torque, columns):
        item = next((item for item in residual_inputs if acceleration is item[0] and torque is item[1]), None)
        assert item is not None  # local sensor-derived residuals, never simulator faults
        _, _, observation, motors, params = item
        matrix = params.allocation_matrix()
        for rotor, motor in enumerate(motors):
            expected_world = pipeline.rotate(observation.quaternion, (0., 0., params.max_thrust_n*motor*motor/params.mass_kg))
            assert columns[rotor] == pytest.approx((*expected_world, *(matrix[a][rotor]*motor*motor for a in (1,2,3))))
        projections.append(item)
        return mixer_project(self, acceleration, torque, columns)

    original_predict = HybridWindInbox.predict_future

    def predict(self, position, velocity, tick, horizon=.2):
        assert any(position is x.position_m and velocity is x.velocity_m_s for x in observations)
        forecasts.append(tick)
        return original_predict(self, position, velocity, tick, horizon)

    original_correction = HybridWindInbox.correction
    def correction(self, forecast, *, axis_valid=(True, True, True), **kwargs):
        value = original_correction(self, forecast, axis_valid=axis_valid, **kwargs)
        if value[2]:
            assert axis_valid[2] and not self.last_result.local_fault[self.index]
            assert 1 in self.last_result.regime[2]
            assert abs(forecast.mean[2]) > 2.5*forecast.variance[2]**.5
            vertical_corrections.append(value[2])
        return value
    monkeypatch.setattr(HybridWindInbox, 'correction', correction)
    monkeypatch.setattr(pipeline.ResidualEstimator3D, 'update', measured_update)
    monkeypatch.setattr(pipeline.MixerProjector, 'project', project)
    monkeypatch.setattr(HybridWindInbox, 'predict_future', predict)
    monkeypatch.setattr(pipeline, 'sample_navigation', sample)
    monkeypatch.setattr(pipeline, 'encode_hybrid_sample', capture)
    result = pipeline.simulate(seed=0, use_hive=True, library=core_library, agents=4, steps=220,
                               scenario='wind', environment='shear', aggregation='hybrid', spectral_window=4,
                               loss=0, max_delay=0)
    assert encoded and forecasts and projections and result.hybrid_windows > 0 and result.hybrid_ready > 0 and result.hybrid_predictions > 0
    assert result.axis_fusions[2] == len(vertical_corrections)  # every Z fusion passed local/smooth/SNR checks


def test_hybrid_complete_loss_falls_back_to_solo(core_library):
    from sim.run_integrated import simulate
    kwargs = {'seed': 3, 'library': core_library, 'agents': 4, 'steps': 220, 'scenario': 'wind',
                  'environment': 'vortex', 'aggregation': 'hybrid', 'spectral_window': 4, 'loss': 1}
    solo = simulate(**kwargs, use_hive=False)
    hive = simulate(**kwargs, use_hive=True)
    assert hive.hybrid_ready == 0 and hive.hybrid_predictions == 0
    assert hive.trajectory_rmse_m == solo.trajectory_rmse_m
    assert hive.altitude_rmse_m == solo.altitude_rmse_m


def test_opt_in_hybrid_demo_is_complete_json(core_library, tmp_path):
    import json

    from scripts.run_mvp_demo import run
    report = run(tmp_path, library=core_library, seeds=2, agents=2, steps=110, include_hybrid=True)
    serialized = json.loads((tmp_path / 'report.json').read_text())
    assert serialized['simulation']['summary'] == report['simulation']['summary']
    assert set(serialized['hybrid_scenarios']) == {'healthy', 'shear', 'vortex', 'gust_no_column',
                                                    'shear_rotor', 'shear_inverted'}
    assert all('hybrid' in result['summary'] for result in serialized['hybrid_scenarios'].values())
    assert 'not a scout/follower column' in (tmp_path / 'report.md').read_text()


def test_masked_fault_preserves_xy_and_removes_all_historical_z(core_library):
    from core.binding import SpatialRbfFilter
    with SpatialRbfFilter(2, 2, (.1, .1, .1), library=core_library, masked=True) as filt:
        pos = [(0., 0., 0.), (.1, 0., 0.)]
        for t in range(3):
            filt.update(pos, [(1., 2., 4.), (1., 2., 4.)], [False, False], t)
        before = filt.predict(0, pos[0], 2.5)
        assert before.used_axis[2] > 0 and before.mean[2] > 1
        filt.update(pos, [(1., 2., 4.), (1., 2., -900.)], [False, True], 3.)
        after = filt.predict(0, pos[0], 3.)
        assert after.used_axis[0] > 0 and after.used_axis[1] > 0
        assert after.mean[0] > .5 and after.mean[1] > 1
        assert after.used_axis[2] == 0 and after.mean[2] == 0 and after.variance[2] == 1


def test_fault_sample_does_not_publish_invalid_z():
    from hive.auth import verify_authenticated
    from hive.wind import _decode_hybrid_sample
    key = bytes(range(32))
    frame = encode_hybrid_sample('a', 1, (0., 0., 0.), (1., 2., 4.), True, .8, key=key)
    message, _ = verify_authenticated(frame, keys={'a': key})
    _, residual, fault = _decode_hybrid_sample(message)
    assert fault and residual[2] == 0 and residual[0] != 0 and residual[1] != 0


def test_soft_gate_per_axis_with_bulk_lock_and_z_isolation():
    from types import SimpleNamespace
    inbox = HybridWindInbox.__new__(HybridWindInbox)
    inbox.index = 0
    inbox.last_result = SimpleNamespace(status=1, largest=(2., 2., 2.), critical=(1., 1., 1.),
                                        local_fault=(False,), regime=((0,), (0,), (1,)))
    prediction = SimpleNamespace(used_axis=(2, 2, 2), recent_validated_axis=(2, 2, 2),
                                 mean=(2., .01, 1.), variance=(.01, .01, .01))
    actual = inbox.correction(prediction)
    assert actual[0] == pytest.approx(.1*2*(1-3.*.1/(2+1e-12))/1.01)
    assert actual[1] == 0.
    assert inbox.correction(prediction, local=(2., 0., 0.))[0] == 0.
    assert actual[2] == 0.  # Z is isolated even for a smooth, high-SNR mode.
    assert inbox.correction(prediction, axis_valid=(True, True, False))[2] == 0.
    inbox.last_result.local_fault = (True,)
    assert inbox.correction(prediction)[2] == 0.
    inbox.last_result.local_fault = (False,)
    # Continuous onset around the XY threshold; no hard jump at k*std.
    prediction.mean = (3.*.1-1e-6, .01, 1.)
    assert inbox.correction(prediction)[0] == 0.
    prediction.mean = (3.*.1+1e-6, .01, 1.)
    assert 0. < inbox.correction(prediction)[0] < 2e-7
    prediction.mean = (2., .01, 1.)
    inbox.last_result = SimpleNamespace(status=1, largest=(1., 1., 1.), critical=(1., 1., 1.),
                                        local_fault=(False,), regime=((0,), (0,), (0,)))
    # Recent validated anchors never override the spectral bulk lock.
    assert inbox.correction(prediction)[0] == 0.
    assert inbox.correction(prediction)[2] == 0.
    prediction.recent_validated_axis = (0, 0, 0)
    assert inbox.correction(prediction) == (0., 0., 0.)


def test_visualization_observer_does_not_change_pipeline(core_library):
    from dataclasses import asdict

    from sim.run_integrated import simulate
    opts = {'seed': 1, 'use_hive': True, 'library': core_library, 'agents': 2, 'steps': 120,
                'aggregation': 'hybrid', 'spectral_window': 4, 'scenario': 'wind', 'environment': 'shear'}
    without = asdict(simulate(**opts))
    frames = []
    def observer(frame):
        frames.append(frame)
        # Mutating outbound truth and measurements cannot modify controller state.
        frame['visualization_ground_truth']['positions_m'][0][0] = 999
        frame['measured_positions_m'][0][0] = 999
        frame['drones'][0]['position_m'][0] = 999
        frame['visualization_ground_truth']['wind_grid'][0]['acceleration_m_s2'][0] = 999
        frame['anchors'].clear()
        frame['rbf_grid'].clear()
        frame['authenticated_edges'].clear()
    assert asdict(simulate(**opts, visualization_sink=observer)) == without
    assert len(frames) == 60 and frames[-1]['time_s'] == pytest.approx(2.36)
    assert all('visualization_ground_truth' in frame for frame in frames)


def test_offline_export_escapes_script_and_reuses_webgl_buffer(tmp_path):
    from viz.export_html import export_html
    dest = tmp_path / 'replay.html'
    export_html({'frames': [], 'text': '</script><script>alert(1)</script>'}, dest)
    html = dest.read_text()
    assert '</script><script>alert(1)' not in html
    assert r'\u003c/script>' in html
    render = html.split('function render(now){', 1)[1]
    assert 'createBuffer(' not in render and 'bufferData(' not in render
    assert 'bufferSubData(' in render


def test_masked_z_never_changes_xy_or_diagnostics(core_library):
    from core.binding import SpatialRbfFilter
    positions = [(0., 0., 0.), (.1, 0., 0.), (.2, 0., 0.)]
    outputs = []
    for z in (-900., 900.):
        with SpatialRbfFilter(3, 2, (.1, .1, .1), library=core_library, masked=True) as filt:
            for t in range(3):
                filt.update(positions, [(1., 2., 1.)]*3, [False]*3, t)
            update = filt.update(positions, [(1., 2., 1.), (1., 2., z), (1., 2., 1.)],
                                 [False, True, False], 3.)
            outputs.append((update, filt.predict(0, positions[0], 3.)))
    assert outputs[0] == outputs[1]


def test_masked_robust_divergence_matches_weighted_median(core_library):
    import math

    from core.binding import SpatialRbfFilter
    positions = [(0., 0., 0.), (.2, 0., 0.), (.8, 0., 0.), (1.2, 0., 0.)]
    residuals = [(0., 0., 0.), (.1, 0., 0.), (.2, 0., 0.), (9., 0., 0.)]
    with SpatialRbfFilter(4, 2, (.1, .1, .1), library=core_library, masked=True) as filt:
        out = filt.update(positions, residuals, [False]*4, 0.)
        for i in range(4):
            vals = sorted((out.innovation[j][0], math.exp(-((positions[i][0]-positions[j][0])**2)/8))
                          for j in range(4) if j != i)
            half = sum(w for _, w in vals)/2
            cumulative = 0.
            for value, weight in vals:
                cumulative += weight
                if cumulative >= half:
                    break
            assert out.divergence[i][0] == pytest.approx(abs(out.innovation[i][0]-value), abs=1e-10)


def test_masked_scout_cap_and_persistent_contradiction(core_library):
    from core.binding import SpatialRbfFilter
    with SpatialRbfFilter(3, 2, (.1,)*3, radius=2, library=core_library, masked=True) as filt:
        positions = [(0.,0.,0.), (.2,0.,0.), (8.,0.,0.)]
        residual = [(0.,0.,0.), (0.,0.,0.), (10.,0.,0.)]
        filt.update(positions, residual, [False]*3, 0.)
        isolated = filt.update(positions, residual, [False]*3, .1)
        assert isolated.pending_scout[2] and isolated.gamma[2] == .35
        positions[1] = (8.1,0.,0.)
        first = filt.update(positions, residual, [False]*3, .2)
        second = filt.update(positions, residual, [False]*3, .3)
        assert not first.suspicious[2] and first.gamma[2] == .35
        assert second.suspicious[2] and second.gamma[2] == 0


def test_spatial_lookahead_uses_measured_velocity_at_current_time():
    from types import SimpleNamespace
    inbox = HybridWindInbox.__new__(HybridWindInbox)
    calls = []
    inbox.last_result = SimpleNamespace(status=1)
    inbox.index = 2
    inbox.dt = .02
    inbox.filter = SimpleNamespace(predict=lambda owner, position, timestamp: calls.append((owner, position, timestamp)) or 'ok')
    assert inbox.predict_future((1., 2., 3.), (.5, -1., .25), 30, .4) == 'ok'
    assert calls[0][0] == 2
    assert calls[0][1] == pytest.approx((1.2, 1.6, 3.1))
    assert calls[0][2] == pytest.approx(.6)
