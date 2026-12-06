"""Checks of a standalone prototype, not evidence of hybrid integration."""
import ctypes
import math

import numpy as np
import pytest

from core.binding import RbfField


def test_numpy_reference_and_lodo(core_library):
    rng = np.random.default_rng(32)
    p = rng.normal(size=(18, 3))
    r = rng.normal(size=(18, 3))
    t = np.arange(18)*0.1
    owners = np.arange(18) % 4
    gamma = rng.uniform(.2, 1., size=18)
    sig = np.array([.08, .1, .15])
    query = np.array([.2, -.3, .5])
    tq = 1.8
    with RbfField(sig, library=core_library, advection_scale_s=.3) as field:
        for i in range(len(t)):
            field.add(int(owners[i]), p[i], t[i], r[i], gamma[i])
        prediction = field.predict(2, query, tq)
        selected = owners != 2
        pp, tt, rr, gg = p[selected], t[selected], r[selected], gamma[selected]
        v = np.clip(np.median(rr, axis=0)*.3, -10, 10)
        def kernel(x, tx, y, ty):
            delta = x[:, None, :] - y[None, :, :] - (tx[:, None, None]-ty[None, :, None])*v
            dt = tx[:, None]-ty[None, :]
            return np.exp(-np.sum(delta**2, axis=2)/8 - dt**2/18)
        matrix = kernel(pp, tt, pp, tt)
        k = kernel(query[None, :], np.array([tq]), pp, tt)[0]
        for j in range(3):
            m = matrix + np.diag(sig[j]**2/gg + 1e-8)
            assert prediction.mean[j] == pytest.approx(k @ np.linalg.solve(m, rr[:, j]), abs=1e-8)
            assert prediction.variance[j] == pytest.approx(1-k @ np.linalg.solve(m, k), abs=1e-8)
        assert prediction.used == 14 and prediction.active == 18


def test_no_self_validation_pruning_and_validation(core_library):
    with RbfField((.1, .1, .1), library=core_library, max_age=1) as field:
        for t in (0., .1, .2):
            field.add(0, (0, 0, 0), t, (10, 10, 10))
        assert field.predict(0, (0, 0, 0), .2).mean == (0., 0., 0.)
        field.add(1, (0, 0, 0), .3, (1, 2, 3))
        assert field.predict(0, (0, 0, 0), .3).mean == pytest.approx((.990099, 1.980198, 2.970297), abs=1e-6)
        assert field.predict(0, (0, 0, 0), 2.).used == 0
        with pytest.raises(ValueError):
            field.add(1, (0, 0, 0), 0, (1, 2, 3))
        with pytest.raises(ValueError):
            field.add(1, (0, 0, 0), 1, (math.nan, 2, 3))
        field.reset()
        assert field.predict(0, (0, 0, 0), 1).active == 0
    with pytest.raises(RuntimeError):
        field.predict(0, (0, 0, 0), 1)


def test_null_c_api(core_library):
    lib = ctypes.CDLL(str(core_library))
    lib.hm_rbf_reset.argtypes = [ctypes.c_void_p]
    lib.hm_rbf_reset.restype = ctypes.c_int
    assert lib.hm_rbf_reset(None) == -2
