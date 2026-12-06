"""Native spectral eigenmodes and graph energies; classification is not implemented."""
import ctypes

import numpy as np
import pytest

from core.binding import SpectralFilter, spatial_diagnostics


def test_modes_and_dirichlet_against_numpy(core_library):
    rng = np.random.default_rng(312)
    n, window = 6, 20
    sigma = np.array([.2, .3, .4])
    samples = rng.normal(size=(window, n, 3)) * sigma + rng.normal(size=(n, 3))
    positions = rng.normal(size=(n, 3))
    innovation = rng.normal(size=n)
    dist2 = ((positions[:, None, :] - positions[None, :, :])**2).sum(axis=2)
    k = np.exp(-dist2/8.); np.fill_diagonal(k, 0.)
    degree = k.sum(axis=1); inv = 1/np.sqrt(degree)
    lap = np.eye(n) - inv[:, None]*k*inv[None, :]
    with SpectralFilter(n, window, sigma, library=core_library) as native:
        for i, sample in enumerate(samples):
            result = native.update_with_modes(sample)
            assert result.spectral.status == (i == window-1)
        z = samples / sigma
        for axis in range(3):
            m = z[:, :, axis].T @ z[:, :, axis] / window
            eigen, vec = np.linalg.eigh(m)
            assert result.eigenvalues[axis] == pytest.approx(eigen[::-1], abs=1e-8, rel=0)
            for mode in range(n):
                actual = np.array(result.modes[axis][mode])
                want = vec[:, -1-mode]
                assert np.outer(actual, actual) == pytest.approx(np.outer(want, want), abs=1e-8, rel=0)
                graph = spatial_diagnostics(positions, actual, innovation, length=2, radius=100,
                                            min_degree=1e-9, library=core_library)
                assert graph.dirichlet == pytest.approx(want @ lap @ want, abs=1e-8, rel=0)


def test_legacy_update_matches_extended_and_rejects_bad_inputs(core_library):
    rng = np.random.default_rng(9)
    with SpectralFilter(4, 8, [1]*3, library=core_library) as legacy, \
         SpectralFilter(4, 8, [1]*3, library=core_library) as extended:
        for _ in range(12):
            values = rng.normal(size=(4, 3))
            assert extended.update_with_modes(values).spectral == legacy.update(values)
        with pytest.raises(ValueError):
            extended.update_with_modes([[float('nan'), 0, 0]]*4)
        assert extended.update_with_modes([[0., 0., 0.]]*4).spectral == legacy.update([[0., 0., 0.]]*4)
    lib = ctypes.CDLL(str(core_library))
    lib.hm_spectral_update_modes.restype = ctypes.c_int
    lib.hm_spectral_update_modes.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_size_t, ctypes.c_void_p,
                                              ctypes.c_void_p, ctypes.c_size_t, ctypes.c_void_p, ctypes.c_size_t]
    assert lib.hm_spectral_update_modes(None, None, 0, None, None, 0, None, 0) == -2


def test_bad_c_buffer_counts_do_not_advance_filter(core_library):
    from core.binding import _SpectralOutput

    with SpectralFilter(4, 8, [1]*3, library=core_library) as f:
        lib = f._lib
        lib.hm_spectral_update_modes.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_double), ctypes.c_size_t,
                                                  ctypes.POINTER(_SpectralOutput), ctypes.POINTER(ctypes.c_double),
                                                  ctypes.c_size_t, ctypes.POINTER(ctypes.c_double), ctypes.c_size_t]
        values = (ctypes.c_double*12)()
        eigen = (ctypes.c_double*12)()
        modes = (ctypes.c_double*48)()
        out = _SpectralOutput()
        out.samples = 99
        assert lib.hm_spectral_update_modes(f._handle, values, 12, ctypes.byref(out), eigen, 11, modes, 48) == -2
        assert out.samples == 99
        assert f.update([[0., 0., 0.]]*4).samples == 1
