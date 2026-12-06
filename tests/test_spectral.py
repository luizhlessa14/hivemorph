import ctypes
import math

import numpy as np
import pytest

from core.binding import SpectralFilter


def reference(data, sigma, c=2., alpha=.5, local_max=2., kappa=3.):
    data = np.asarray(data)
    t,n,_ = data.shape
    z = data / np.asarray(sigma)
    root_t, root_n = math.sqrt(t), math.sqrt(n)
    crit = (root_t+root_n)**2/t + c*(root_t+root_n)*((1/root_t+1/root_n)**(1/3))/t
    winds, largest, iprs, effective = [], [], [], []
    for axis in range(3):
        matrix = z[:,:,axis].T @ z[:,:,axis]/t
        eigen, vectors = np.linalg.eigh(matrix)
        val = eigen[-1]
        vec = vectors[:,-1]
        ipr = sum(vec**4)
        neff = 1/ipr
        wind = 0.
        if val > crit and neff >= alpha*n and neff > local_max:
            if np.median(vec) < 0:
                vec = -vec
            median = np.median(vec)
            mad = np.median(np.abs(vec-median))
            clean = np.where((vec > 0) & (np.abs(vec-median) <= kappa*max(mad,1e-6)), vec, 0.)
            if np.linalg.norm(clean) > 0:
                clean /= np.linalg.norm(clean)
                wind = sigma[axis]*max(0.,1-crit/val)*(clean @ z[-1,:,axis])/sum(abs(clean))
        winds.append(wind); largest.append(val); iprs.append(ipr); effective.append(neff)
    return winds, largest, [crit]*3, iprs, effective


def test_spectral_numpy_parity(core_library):
    rng = np.random.default_rng(42)
    n, t = 8, 48
    sigma = (.2, .3, .4)
    data = rng.normal(size=(t+5,n,3))*np.array(sigma) + np.array([1.,-.5,.8])
    data[:,0,0] *= -1
    with SpectralFilter(n,t,sigma,library=core_library) as f:
        for tick in range(len(data)):
            out = f.update(data[tick])
            if tick < t-1:
                assert out.status == 0
                continue
            expected = reference(data[tick-t+1:tick+1], sigma)
            for actual, want in zip((out.wind,out.largest,out.critical,out.ipr,out.effective),expected):
                assert actual == pytest.approx(want, abs=1e-9, rel=0)
        assert out.anomaly[0] > 0


def test_spectral_validation_reset_and_direct_c_abi(core_library):
    for kwargs in ({'nodes': 1, 'window': 4, 'sigma': [1]*3}, {'nodes': 4,'window': 129,'sigma': [1]*3},
                   {'nodes': 4,'window': 4,'sigma': [0,1,1]}, {'nodes': 4,'window': 4,'sigma': [float('nan')]*3}):
        with pytest.raises(ValueError):
            SpectralFilter(**kwargs, library=core_library)
    with SpectralFilter(4,4,[1]*3,library=core_library) as f:
        assert f.update([[0]*3]*4).samples == 1
        with pytest.raises(ValueError):
            f.update([[float('nan'),0,0]]*4)
        assert f.update([[0]*3]*4).samples == 2
        f.reset()
        assert f.update([[0]*3]*4).samples == 1
    with pytest.raises(RuntimeError):
        f.update([[0]*3]*4)
    lib = ctypes.CDLL(str(core_library))
    lib.hm_spectral_update.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_double), ctypes.c_size_t, ctypes.c_void_p]
    lib.hm_spectral_update.restype = ctypes.c_int
    assert lib.hm_spectral_update(None,None,0,None) == -2


def test_spectral_pipeline_complete_columns_and_no_imputation(core_library):
    from sim.run_integrated import simulate
    options = {'seed': 0, 'use_hive': True, 'library': core_library, 'agents': 4, 'steps': 300,
                   'scenario': 'heterogeneous', 'aggregation': 'spectral', 'spectral_window': 8}
    good = simulate(**options, loss=.2, max_delay=12)
    assert good.spectral_windows > 0 and good.spectral_ready > 0
    assert sum(good.axis_fusions) > 0
    assert good == simulate(**options, loss=.2, max_delay=12)
    isolated = simulate(**options, loss=1., max_delay=12)
    solo = simulate(seed=0, use_hive=False, library=core_library, agents=4, steps=300,
                    scenario='heterogeneous', loss=1., max_delay=12)
    assert isolated.spectral_windows == isolated.spectral_ready == 0
    assert isolated.final_core_latents == solo.final_core_latents
    assert isolated.trajectory_rmse_m == solo.trajectory_rmse_m


def test_spectral_inbox_authentication_replay_and_incomplete(core_library):
    from hive.auth import AuthenticationError
    from hive.consensus import HiveNode
    from hive.wind import SpectralWindInbox, encode_spectral_residual
    own, key = bytes([1])*32, bytes([2])*32
    node = HiveNode('self', [0., 0., 0.])
    box = SpectralWindInbox(node, peer_keys={'peer': key}, own_key=own, sigma=(1.,1.,1.),
                            library=core_library, window=2)
    try:
        a = encode_spectral_residual('self', 1, (1., 0., 0.), .8, key=own)
        peer = encode_spectral_residual('peer', 1, (1., 0., 0.), .8, key=key)
        box.add_local(a, 1)
        box.fuse(1)
        assert box.updates == 0  # no fabricated peer value
        with pytest.raises(AuthenticationError):
            box.receive(peer[:-1] + bytes([peer[-1] ^ 1]), now=1)
        assert box.receive(peer, now=1)
        assert not box.receive(peer, now=1)
        box.fuse(1)
        assert box.updates == 1 and box.ready == 0
    finally:
        box.close()


def test_spectral_outputs_only_from_measured_inputs(core_library):
    # Results are identical when independently created filters see the same
    # observations; no truth or attacker identity is an argument of the API.
    data = np.random.default_rng(2).normal(size=(20,4,3))
    with SpectralFilter(4, 8, (1.,1.,1.), library=core_library) as first, \
         SpectralFilter(4, 8, (1.,1.,1.), library=core_library) as second:
        for row in data:
            assert first.update(row) == second.update(row)


def test_varying_common_signal_matches_shrinkage_formula(core_library):
    n, t = 8, 32
    sigma = (1., 1., 1.)
    with SpectralFilter(n, t, sigma, library=core_library) as f:
        for k in range(t+10):
            value = 3. + .5 * math.sin(k/10)
            out = f.update([[value, 0., 0.]]*n)
            if out.status:
                assert out.wind[0] == pytest.approx(value * (1-out.critical[0]/out.largest[0]), abs=1e-9)
                assert out.wind[0] < value  # requested shrinkage is inherently biased


def test_recurrent_xy_anomaly_quarantines_but_local_z_does_not(core_library):
    n, t = 8, 16
    with SpectralFilter(n, t, (1.,1.,1.), library=core_library) as f:
        for _ in range(t+15):
            out = f.update([[(-3. if i == 1 else 3.), (-3. if i == 1 else 3.), 0.] for i in range(n)])
        assert out.anomaly[1] > .5 and out.quarantined[1] == 1
        assert sum(out.quarantined) == 1
        f.reset()
        for _ in range(t+15):
            out = f.update([[0., 0., 9. if i == 1 else 0.] for i in range(n)])
        assert out.local_fault[1] > .99
        assert out.anomaly[1] == 0 and out.quarantined[1] == 0


def test_attack_benchmark_scores_only_nonattacking_drones(core_library):
    from sim.run_integrated import evaluate
    result = evaluate(seeds=[0], library=core_library, agents=4, steps=300,
                      include_spectral=True, attack_count=1, attack_type='extreme')
    assert result['summary']['spectral']['total_agents'] == 3
    for mode in ('baseline', 'solo', 'hive', 'spectral'):
        metrics = result['runs'][0][mode]
        # Aggregate post-event error is the RMS over the three honest agents.
        expected = math.sqrt(sum(x*x for x in metrics['per_agent_trajectory_rmse_m'][1:])/3)
        assert metrics['trajectory_rmse_m'] == pytest.approx(expected)
    assert result['runs'][0]['spectral']['spectral_ready'] > 0


def test_active_filter_receives_only_observed_residuals(core_library, monkeypatch):
    from sim.run_integrated import simulate
    original = SpectralFilter.update
    captured = []
    def inspect(self, samples):
        assert len(samples) == 4 and all(len(s) == 3 for s in samples)
        assert all(math.isfinite(v) and abs(v) <= 5.000001 for s in samples for v in s)
        captured.append(tuple(tuple(row) for row in samples))
        return original(self, samples)
    monkeypatch.setattr(SpectralFilter, 'update', inspect)
    simulate(seed=2, library=core_library, use_hive=True, agents=4, steps=300,
             aggregation='spectral', attack_count=1, attack_type='inverted')
    assert len(captured) > 0
