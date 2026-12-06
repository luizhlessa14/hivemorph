"""Parity for the graph primitive, not yet the hybrid classifier."""
import numpy as np
import pytest

from core.binding import spatial_diagnostics


def test_spatial_numpy_parity_and_isolated_scout(core_library):
    p = np.array([[0., 0., 0.], [1., 0., 0.], [2., .2, 0.], [30., 0., 0.]])
    v = np.array([.2, -.7, .5, .3]); v /= np.linalg.norm(v)
    z = np.array([1., 1.5, -2., 5.])
    result = spatial_diagnostics(p, v, z, length=2., radius=4., min_degree=.01, library=core_library)
    d2 = ((p[:, None] - p[None, :])**2).sum(axis=2)
    k = np.where(d2 <= 16., np.exp(-d2/8), 0.)
    np.fill_diagonal(k, 0.)
    d = k.sum(axis=1)
    inv = np.zeros_like(d); inv[d > 0] = 1/np.sqrt(d[d > 0])
    l = np.diag((d > 0).astype(float)) - inv[:, None]*k*inv[None, :]
    delta = np.zeros_like(d); delta[d > 0] = np.abs(z[d > 0] - (k @ z)[d > 0]/d[d > 0])
    assert result.dirichlet == pytest.approx(v @ l @ v, abs=1e-8)
    assert result.degree == pytest.approx(d, abs=1e-8)
    assert result.divergence == pytest.approx(delta, abs=1e-8)
    assert result.gamma == (1., 1., 1., .35)


def test_rejects_invalid_samples(core_library):
    for kwargs in [{'positions': [(0, 0, 0)], 'mode': [0], 'innovation': [0]},
                   {'positions': [(float('nan'), 0, 0)], 'mode': [1], 'innovation': [0]},
                   {'positions': [(0, 0, 0)], 'mode': [1], 'innovation': []},
                   {'positions': [(0, 0, 0)], 'mode': [1], 'innovation': [0], 'min_degree': 0}]:
        options = {'length': 1, 'radius': 2, 'min_degree': .1, 'library': core_library}
        options.update(kwargs)
        with pytest.raises(ValueError):
            spatial_diagnostics(**options)


def test_weighted_core_pruning_is_consistent(core_library):
    # Removing the weakly connected endpoint must cause its former neighbor
    # to be pruned as well; no vertex below threshold receives full weight.
    p = [(0., 0., 0.), (.1, 0., 0.), (2., 0., 0.)]
    result = spatial_diagnostics(p, [1/np.sqrt(3)]*3, [0., 0., 5.],
                                 length=1., radius=2.1, min_degree=.4, library=core_library)
    assert result.gamma == (1., 1., .35)
    assert result.degree[2] == 0.
    assert result.divergence == (0., 0., 0.)


def test_c_api_nulls(core_library):
    import ctypes

    lib = ctypes.CDLL(str(core_library))
    lib.hm_spatial_diagnostics.restype = ctypes.c_int
    lib.hm_spatial_diagnostics.argtypes = [ctypes.c_size_t, ctypes.c_void_p, ctypes.c_size_t,
                                           ctypes.c_void_p, ctypes.c_size_t, ctypes.c_void_p,
                                           ctypes.c_size_t, ctypes.c_double, ctypes.c_double,
                                           ctypes.c_double, ctypes.c_void_p]
    assert lib.hm_spatial_diagnostics(1, None, 3, None, 1, None, 1, 1, 2, .1, None) == -2
