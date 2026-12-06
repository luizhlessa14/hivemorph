"""Independent NumPy reference for bounded peeling; not a security proof."""
import ctypes

import numpy as np
import pytest


class Output(ctypes.Structure):
    _fields_ = [('removed', ctypes.c_ubyte*32), ('initial', ctypes.c_double), ('final', ctypes.c_double)]


def native(library, positions, mode, z, *, radius=4., degree=.01, energy=.35, delta=3., innovation=3.):
    n = len(z)
    lib = ctypes.CDLL(str(library))
    dp = ctypes.POINTER(ctypes.c_double)
    lib.hm_peel_spatial_mode.argtypes = [ctypes.c_size_t, dp, ctypes.c_size_t, dp, ctypes.c_size_t,
                                        dp, ctypes.c_size_t] + [ctypes.c_double]*6 + [ctypes.POINTER(Output)]
    lib.hm_peel_spatial_mode.restype = ctypes.c_int
    out = Output()
    rc = lib.hm_peel_spatial_mode(n, (ctypes.c_double*(3*n))(*np.asarray(positions).ravel()), 3*n,
                                  (ctypes.c_double*n)(*mode), n, (ctypes.c_double*n)(*z), n,
                                  2., radius, degree, energy, delta, innovation, ctypes.byref(out))
    assert rc == 1
    return np.array(out.removed[:n], dtype=bool), out.initial, out.final


def reference(positions, mode, z, *, radius=4., degree=.01, energy=.35, delta=3., innovation=3.):
    p, mode, z = map(np.asarray, (positions, mode, z))
    n = len(z)
    d2 = ((p[:, None, :]-p[None, :, :])**2).sum(axis=2)
    adjacency = (d2 <= radius**2) & ~np.eye(n, dtype=bool)
    removed = np.zeros(n, dtype=bool)
    initial = None
    final = 0.
    for _ in range(n):
        ids = np.flatnonzero(~removed)
        v = mode[ids]
        norm = np.linalg.norm(v)
        if not len(ids) or norm < 1e-12:
            final = 0.
            break
        v = v/norm
        w = np.exp(-d2[np.ix_(ids, ids)]/8.) * adjacency[np.ix_(ids, ids)]
        # Replicate weighted-core removal, not merely the original degree.
        for _ in range(len(ids)):
            bad = w.sum(axis=1) < degree
            if not np.any(bad & (w.sum(axis=1) > 0.)):
                break
            w[bad, :] = 0.; w[:, bad] = 0.
        degrees = w.sum(axis=1)
        u = np.divide(v, np.sqrt(degrees), out=np.zeros_like(v), where=degrees>0)
        final = sum(w[i,j]*(u[i]-u[j])**2 for i in range(len(ids)) for j in range(i+1,len(ids)))
        if initial is None:
            initial = final
        if final <= energy:
            break
        divergence = np.zeros(len(ids))
        for i in range(len(ids)):
            if not degrees[i]:
                continue
            values = sorted((z[ids[j]], w[i,j]) for j in range(len(ids)) if w[i,j] > 0.)
            total = 0.
            for k, (value, weight) in enumerate(values):
                total += weight
                if total >= degrees[i]/2:
                    if k+1 < len(values) and abs(total-degrees[i]/2) < 1e-12*degrees[i]:
                        value = (value+values[k+1][0])/2
                    break
            divergence[i] = abs(z[ids[i]]-value)
        idx = int(np.argmax(divergence)); target = ids[idx]
        if degrees[idx] < degree or divergence[idx] <= delta or abs(z[target]) <= innovation:
            break
        remaining_neighbors = np.count_nonzero(adjacency[target] & ~removed)
        removed_neighbors = np.count_nonzero(adjacency[target] & removed)
        if removed_neighbors >= remaining_neighbors//2:
            break
        removed[target] = True
    return removed, initial or 0., final


def test_peeling_numpy_parity_and_bounds(core_library):
    rng = np.random.default_rng(73)
    for n in (2, 3, 4, 8):
        for _ in range(20):
            p = rng.normal(0., .2, size=(n, 3))
            mode = rng.normal(size=n); mode /= np.linalg.norm(mode)
            z = rng.normal(0., 8., size=n)
            got = native(core_library, p, mode, z)
            expected = reference(p, mode, z)
            assert np.array_equal(got[0], expected[0])
            assert got[1:] == pytest.approx(expected[1:], abs=1e-8, rel=0)


def test_stops_after_attacker_and_isolated_node_is_not_accused(core_library):
    p = np.zeros((4, 3)); mode = np.array([1., 1., 1., -3.])/np.sqrt(12.)
    z = np.array([0., 0., 0., 100.])
    removed, initial, final = native(core_library, p, mode, z)
    assert removed.tolist() == [False, False, False, True]
    assert initial > .35 and final < 1e-12
    p[3, 0] = 20.
    removed, _, _ = native(core_library, p, mode, z)
    assert not removed[3]


def test_dual_speed_transient_and_persistent_rejections(core_library):
    from core.binding import SpatialRbfFilter
    p = [(0.,0.,0.)]*4
    good = [(0.,0.,0.)]*4
    attack = good[:3] + [(30.,0.,0.)]
    with SpatialRbfFilter(4, 2, (.1,)*3, library=core_library, masked=True) as filt:
        filt.update(p, attack, [False]*4, 0.)
        first = filt.update(p, attack, [False]*4, .1)
        assert first.gamma[3] == 0 and not first.suspicious[3] and first.anchors == 3
        # The rejected owner's new observation was not admitted.
        assert filt.predict(0, p[0], .1).used_axis[0] == 2
        recovered = filt.update(p, good, [False]*4, .2)
        assert not recovered.suspicious[3]
        filt.reset()
        filt.update(p, attack, [False]*4, 0.)
        first = filt.update(p, attack, [False]*4, .1)
        second = filt.update(p, attack, [False]*4, .2)
        assert first.gamma[3] == 0 and not first.suspicious[3]
        assert second.gamma[3] == 0 and second.suspicious[3]
        assert not any(second.suspicious[:3])


def test_recent_validated_axes_exclude_scouts_and_expire(core_library):
    from core.binding import SpatialRbfFilter
    with SpatialRbfFilter(3, 2, (.1,)*3, radius=2., library=core_library, masked=True) as filt:
        p = [(0.,0.,0.), (.1,0.,0.), (8.,0.,0.)]
        for tick in range(2):
            out = filt.update(p, [(0.,0.,0.)]*3, [False]*3, tick*.1)
        assert out.gamma[2] == .35
        prediction = filt.predict(0, p[0], .2)
        assert prediction.used_axis[0] == 2 and prediction.recent_validated_axis[0] == 1
        stale = filt.predict(0, p[0], 2.2)
        assert stale.used_axis[0] == 2 and stale.recent_validated_axis[0] == 0


def test_formations_are_planned_and_observer_does_not_change_control(core_library):
    from dataclasses import asdict

    from sim.run_integrated import simulate
    for formation in ('column', 'isolated_scout'):
        opts = {'seed': 2, 'use_hive': False, 'library': core_library, 'agents': 4, 'steps': 110,
                    'scenario': 'wind', 'formation': formation}
        plain = asdict(simulate(**opts))
        frames = []
        assert asdict(simulate(**opts, visualization_sink=frames.append)) == plain
        assert len(frames) == 55
        assert frames[0]['planned_targets_xy'][0] == ([0., 0.] if formation == 'column' else [-4.6, 0.])
        if formation == 'isolated_scout':
            assert frames[-1]['planned_targets_xy'][0] == [-1.5, 0.]


def test_neighborhood_budget_stops_peeling_before_second_removal(core_library):
    p = np.zeros((5, 3))
    mode = np.array([1., 1., 1., -2., -2.])/np.sqrt(11.)
    removed, initial, final = native(core_library, p, mode, np.array([0., 0., 0., 10., 20.]))
    assert removed.tolist() == [False, False, False, False, True]
    assert initial > .35 and final > .35  # budget, not a falsely smooth remainder


def test_translating_column_stationary_pocket_uses_navigation_observations(core_library, monkeypatch):
    from dataclasses import asdict

    import sim.run_integrated as pipeline
    from sim.wind_field import WindField
    frames, observed_velocities, centers = [], [], []
    nav, field_force = pipeline.sample_navigation, WindField.force

    def sample(*args, **kwargs):
        observation, motors = nav(*args, **kwargs)
        observed_velocities.append(observation.velocity_m_s)
        return observation, motors

    def force(self, position, elapsed):
        centers.append((self.center(elapsed), self.advection_m_s))
        return field_force(self, position, elapsed)

    monkeypatch.setattr(pipeline, 'sample_navigation', sample)
    monkeypatch.setattr(WindField, 'force', force)
    kwargs = {'seed': 3, 'use_hive': False, 'library': core_library, 'agents': 4, 'steps': 120,
                  'scenario': 'wind', 'environment': 'gust', 'formation': 'translating_column'}
    without = asdict(pipeline.simulate(**kwargs))
    observed_velocities.clear(); centers.clear()
    with_observer = asdict(pipeline.simulate(**kwargs, visualization_sink=frames.append))
    assert with_observer == without
    assert centers and all(c == centers[0][0] and v == (0., 0., 0.) for c, v in centers)
    assert len(observed_velocities) >= 4*120 and min(v[0] for v in observed_velocities) > 0.
    assert frames[0]['planned_targets_xy'][0][0] > frames[0]['planned_targets_xy'][1][0]
    assert frames[-1]['planned_targets_xy'][0][0] > frames[0]['planned_targets_xy'][0][0]


def test_translating_column_scout_crosses_and_anchors_before_first_follower(core_library):
    from scripts.run_t04_formations import run_one
    result = run_one(0, 'hybrid', 'translating_column', core_library, 500, .2)
    times = result['center_crossing_s']
    assert all(t is not None for t in times)
    assert times == sorted(times) and times[0] < times[1]
    assert result['scout_anchor_between_crossings']
