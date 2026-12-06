"""Research-only core checks; not claims about the simulator or flight safety."""
import ctypes

import numpy as np
import pytest

from core.binding import RbfField, SpatialRbfFilter


def test_hybrid_lodo_spectral_and_dirichlet_numpy_parity(core_library):
    n, window = 4, 6
    sigma = np.array([.3, .3, .3])
    pos = np.array([[0, 0, 0], [.2, 0, 0], [.4, 0, 0], [.6, 0, 0]], dtype=float)
    rng = np.random.default_rng(17)
    with SpatialRbfFilter(n, window, sigma, library=core_library) as f, RbfField(sigma, library=core_library) as ref:
        history = []
        for tick in range(window):
            t = tick*.1
            r = rng.normal(0, .05, (n, 3))
            expected = [ref.predict(i, pos[i], t) for i in range(n)]
            out = f.update(pos, r, [False]*n, t)
            for i in range(n):
                assert out.prediction[i] == pytest.approx(expected[i].mean, abs=1e-8, rel=0)
                assert out.variance[i] == pytest.approx(expected[i].variance, abs=1e-8, rel=0)
                z = (r[i]-expected[i].mean)/np.sqrt(np.array(expected[i].variance)+sigma**2)
                assert out.innovation[i] == pytest.approx(z, abs=1e-8, rel=0)
            history.append(out.innovation)
            for i in range(n):
                if out.gamma[i] > 0:
                    ref.add(i, pos[i], t, r[i], out.gamma[i])
        assert out.status == 1
        z = np.asarray(history)
        d2 = ((pos[:, None, :] - pos[None, :, :])**2).sum(axis=2)
        weights = np.exp(-d2/8); np.fill_diagonal(weights, 0)
        degree = weights.sum(axis=1)
        inv = 1 / np.sqrt(degree)
        lap = np.eye(n) - inv[:, None]*weights*inv[None, :]
        mode_risk = np.zeros(n, dtype=bool)
        for axis in range(3):
            cov = z[:, :, axis].T @ z[:, :, axis]/window
            vals, vecs = np.linalg.eigh(cov)
            assert out.eigenvalues[axis] == pytest.approx(vals[::-1], abs=1e-8, rel=0)
            energies = [vecs[:, -1-k] @ lap @ vecs[:, -1-k] for k in range(n)]
            assert out.dirichlet[axis] == pytest.approx(energies, abs=1e-8, rel=0)
            expected_regime = []
            for k in range(n):
                v = vecs[:, -1-k]
                if vals[-1-k] <= out.critical[axis]:
                    regime = 0
                elif 1/np.sum(v**4) <= 2:
                    regime = 2
                elif energies[k] <= .35:
                    regime = 1
                else:
                    regime = 3
                expected_regime.append(regime)
                if axis < 2 and regime in (2, 3):
                    mode_risk |= v*v >= .5/n
            assert out.regime[axis] == tuple(expected_regime)
            expected_delta = np.abs(z[-1, :, axis] - weights @ z[-1, :, axis]/degree)
            assert [row[axis] for row in out.divergence] == pytest.approx(expected_delta, abs=1e-8, rel=0)
        expected_suspicion = [bool(mode_risk[i] and any(abs(z[-1,i,a]) > 3 and
                              out.divergence[i][a] > 3 for a in (0,1))) for i in range(n)]
        assert list(map(bool, out.suspicious)) == expected_suspicion
        assert out.gamma == tuple(0. if x else 1. for x in expected_suspicion)


def test_scout_cap_confirmation_and_contradiction(core_library):
    with SpatialRbfFilter(3, 2, [.1]*3, radius=2, library=core_library) as f:
        positions = [(0,0,0), (.2,0,0), (8,0,0)]
        r = [(0,0,0), (0,0,0), (10,0,0)]
        out = f.update(positions, r, [False]*3, 0.)
        assert out.pending_scout[2] and out.gamma[2] <= .35
        assert f.predict(2, positions[2], 0.).used == 0  # no anchor admitted during spectral warmup
        out = f.update(positions, r, [False]*3, .1)
        assert out.gamma[2] == .35 and out.anchors == 3
        positions[1] = (8.1,0,0)
        out = f.update(positions, r, [False]*3, .2)
        assert out.suspicious[2] and out.gamma[2] == 0
        # Every previously inserted own anchor was revoked on contradiction.
        assert f.predict(0, positions[2], .2).active == out.anchors
        positions[0] = (8.2,0,0)
        r = [(10,0,0)]*3
        out = f.update(positions, r, [False]*3, .3)
        # In this intentionally abrupt change, spurious suspicion can persist;
        # report it rather than falsely asserting immediate safe confirmation.
        for tick in range(4, 10):
            out = f.update(positions, r, [False]*3, tick*.1)
        assert not out.pending_scout[2] and out.gamma[2] == 1


def test_fault_z_is_local_and_invalid_update_transactional(core_library):
    with SpatialRbfFilter(3, 3, [.1]*3, library=core_library) as f:
        p = [(0,0,0), (.1,0,0), (.2,0,0)]
        out = f.update(p, [(0,0,0), (0,0,0), (0,0,4)], [False,False,True], 1.)
        assert out.local_fault[2] and not out.suspicious[2] and out.gamma[2] == 0
        assert out.anchors == 0  # warmup does not admit anchors
        with pytest.raises(ValueError):
            f.update(p, [(0,0,0)]*3, [False]*3, 1.)
        with pytest.raises(ValueError):
            f.update(p, [(0,0,0), (0,0,0), (float('nan'),0,0)], [False]*3, 2.)
        assert f.update(p, [(0,0,0)]*3, [False]*3, 2.).samples == 2
        f.reset()
        assert f.predict(0, p[0], 0.).active == 0


def test_bad_hybrid_abi(core_library):
    lib = ctypes.CDLL(str(core_library))
    lib.hm_hybrid_reset.argtypes = [ctypes.c_void_p]
    lib.hm_hybrid_reset.restype = ctypes.c_int
    assert lib.hm_hybrid_reset(None) == -2
    with pytest.raises(ValueError):
        SpatialRbfFilter(4, 65, [.1]*3, library=core_library)


def test_mixer_c_abi_and_binding(core_library):
    from core.binding import MixerProjector
    columns = [(.3,-.2,2, .2,-.2,.08), (.3,-.2,2, .2,.2,-.08),
               (.3,-.2,2, -.2,.2,.08), (.3,-.2,2, -.2,-.2,-.08)]
    loss = .4
    wind = (.7,-.4,.1)
    acceleration = tuple(wind[a] - loss*columns[0][a] for a in range(3))
    torque = tuple(-loss*columns[0][a+3] for a in range(3))
    projector = MixerProjector(library=core_library)
    result = projector.project(acceleration, torque, columns)
    assert result.explained and result.fault_suspected and result.rotor == 0
    assert result.environmental_acceleration == pytest.approx(wind, abs=1e-10)
    with pytest.raises(ValueError):
        projector.project((float('nan'), 0, 0), torque, columns)
    lib = ctypes.CDLL(str(core_library))
    lib.hm_project_mixer_residual.argtypes = [ctypes.c_void_p, ctypes.c_size_t, ctypes.c_void_p, ctypes.c_size_t,
                                               ctypes.c_void_p, ctypes.c_size_t, ctypes.c_void_p]
    lib.hm_project_mixer_residual.restype = ctypes.c_int
    assert lib.hm_project_mixer_residual(None, 3, None, 3, None, 24, None) == -2
