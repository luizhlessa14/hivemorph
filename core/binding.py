"""Explicitly loaded ctypes binding to the C++ core C ABI."""
from __future__ import annotations
import ctypes
from dataclasses import dataclass
import math
import os
from pathlib import Path
import sys


@dataclass(frozen=True)
class CoreUpdate:
    status: int  # -1 invalid sample, 0 initialized, 1 updated
    residual: tuple[float, float, float, float]


def default_library_path() -> Path:
    configured = os.environ.get("HIVEMORPH_CORE_LIBRARY")
    if configured:
        return Path(configured)
    filename = "hivemorph_c_api.dll" if sys.platform == "win32" else (
        "libhivemorph_c_api.dylib" if sys.platform == "darwin" else "libhivemorph_c_api.so")
    return Path(__file__).resolve().parents[1] / "build" / filename


class CoreModel:
    """Owns one native model; call close() or use a context manager.

    Loading is explicit; this wrapper does not compile code or manage threads.
    The native legacy latent is diagnostic and is never sent over the hive.
    """
    def __init__(self, library: str | Path | None = None, *, learning_rate: float = 0.02, decay: float = 0.99):
        if not all(math.isfinite(v) and 0 <= v <= 1 for v in (learning_rate, decay)):
            raise ValueError("learning_rate and decay must be finite and in [0, 1]")
        path = Path(library) if library is not None else default_library_path()
        try:
            self._lib = ctypes.CDLL(str(path.resolve()))
        except OSError as exc:
            raise RuntimeError(f"cannot load core library at {path}; build it with CMake") from exc
        ptr = ctypes.POINTER(ctypes.c_float)
        self._lib.hm_api_version.argtypes = []
        self._lib.hm_api_version.restype = ctypes.c_int
        if self._lib.hm_api_version() != 1:
            raise RuntimeError("unsupported core ABI version")
        self._lib.hm_create.argtypes = [ctypes.c_float, ctypes.c_float]
        self._lib.hm_create.restype = ctypes.c_void_p
        self._lib.hm_destroy.argtypes = [ctypes.c_void_p]
        self._lib.hm_destroy.restype = None
        self._lib.hm_reset.argtypes = [ctypes.c_void_p]
        self._lib.hm_reset.restype = ctypes.c_int
        self._lib.hm_update.argtypes = [ctypes.c_void_p, ptr, ctypes.c_size_t, ptr, ctypes.c_size_t,
                                        ptr, ctypes.c_size_t, ctypes.c_float, ptr, ctypes.c_size_t]
        self._lib.hm_update.restype = ctypes.c_int
        self._lib.hm_get_state.argtypes = [ctypes.c_void_p, ptr, ctypes.c_size_t, ptr]
        self._lib.hm_get_state.restype = ctypes.c_int
        self._handle = self._lib.hm_create(learning_rate, decay)
        if not self._handle:
            raise RuntimeError("could not allocate core model")

    def _require_handle(self):
        if not self._handle:
            raise RuntimeError("core model is closed")
        return self._handle

    def update(self, gyro, accel, motor, dt: float) -> CoreUpdate:
        if len(gyro) != 3 or len(accel) != 3 or len(motor) != 4:
            raise ValueError("expected 3 gyro, 3 accel and 4 motor values")
        g = (ctypes.c_float * 3)(*gyro)
        a = (ctypes.c_float * 3)(*accel)
        m = (ctypes.c_float * 4)(*motor)
        out = (ctypes.c_float * 4)()
        status = self._lib.hm_update(self._require_handle(), g, 3, a, 3, m, 4, dt, out, 4)
        if status not in (-1, 0, 1):
            raise RuntimeError("native core update failed")
        return CoreUpdate(status, tuple(out))

    def state(self) -> tuple[tuple[float, ...], float]:
        latent, confidence = (ctypes.c_float * 8)(), ctypes.c_float()
        if self._lib.hm_get_state(self._require_handle(), latent, 8, ctypes.byref(confidence)) != 0:
            raise RuntimeError("native core state failed")
        return tuple(latent), confidence.value

    def reset(self) -> None:
        if self._lib.hm_reset(self._require_handle()) != 0:
            raise RuntimeError("native core reset failed")

    def close(self) -> None:
        handle = getattr(self, "_handle", None)
        if handle:
            self._lib.hm_destroy(handle)
            self._handle = None

    def __enter__(self):
        self._require_handle()
        return self

    def __exit__(self, *args):
        self.close()

    def __del__(self):
        self.close()


class _SpectralOutput(ctypes.Structure):
    _fields_ = [(name, ctypes.c_double * 3) for name in ('wind', 'largest', 'critical', 'ipr', 'effective')] + [
        ('local_fault', ctypes.c_double * 32), ('anomaly', ctypes.c_double * 32),
        ('quarantined', ctypes.c_double * 32), ('samples', ctypes.c_size_t)]


@dataclass(frozen=True)
class SpectralUpdate:
    status: int
    samples: int
    wind: tuple
    largest: tuple
    critical: tuple
    ipr: tuple
    effective: tuple
    local_fault: tuple
    anomaly: tuple
    quarantined: tuple


@dataclass(frozen=True)
class SpectralModesUpdate:
    spectral: SpectralUpdate
    eigenvalues: tuple
    modes: tuple  # axis, mode, node


class SpectralFilter:
    """Owns a native bounded-window spectral filter; no ground-truth inputs."""
    def __init__(self, nodes, window, sigma, *, library=None, c_tw=2.0, alpha=0.5, local_max=2., kappa=3.):
        if type(nodes) is not int or type(window) is not int or len(sigma) != 3:
            raise ValueError('nodes/window must be integers and sigma must have three values')
        path = Path(library) if library is not None else default_library_path()
        try:
            self._lib = ctypes.CDLL(str(path.resolve()))
        except OSError as exc:
            raise RuntimeError(f'cannot load core library at {path}; build it with CMake') from exc
        dp = ctypes.POINTER(ctypes.c_double)
        self._lib.hm_spectral_create.argtypes = [ctypes.c_size_t, ctypes.c_size_t, dp, ctypes.c_size_t,
                                                  ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double]
        self._lib.hm_spectral_create.restype = ctypes.c_void_p
        self._lib.hm_spectral_destroy.argtypes = [ctypes.c_void_p]
        self._lib.hm_spectral_destroy.restype = None
        self._lib.hm_spectral_reset.argtypes = [ctypes.c_void_p]
        self._lib.hm_spectral_reset.restype = ctypes.c_int
        self._lib.hm_spectral_update.argtypes = [ctypes.c_void_p, dp, ctypes.c_size_t, ctypes.POINTER(_SpectralOutput)]
        self._lib.hm_spectral_update.restype = ctypes.c_int
        self._handle = self._lib.hm_spectral_create(nodes, window, (ctypes.c_double*3)(*sigma), 3,
                                                    c_tw, alpha, local_max, kappa)
        if not self._handle:
            raise ValueError('invalid spectral filter configuration')
        self.nodes = nodes

    def update(self, residuals):
        if not self._handle:
            raise RuntimeError('spectral filter is closed')
        if len(residuals) != self.nodes or any(len(row) != 3 for row in residuals):
            raise ValueError('expected N vectors of 3 residuals')
        values = (ctypes.c_double * (3*self.nodes))(*(v for row in residuals for v in row))
        out = _SpectralOutput()
        status = self._lib.hm_spectral_update(self._handle, values, len(values), ctypes.byref(out))
        if status < 0:
            raise ValueError('invalid spectral sample or eigensolver failed')
        return SpectralUpdate(status, out.samples, *(tuple(getattr(out, name)) for name in
                              ('wind','largest','critical','ipr','effective')),
                              tuple(out.local_fault[:self.nodes]), tuple(out.anomaly[:self.nodes]),
                              tuple(out.quarantined[:self.nodes]))

    def update_with_modes(self, residuals):
        """Update once and return full eigensystems; not a spatial classifier."""
        if not self._handle:
            raise RuntimeError('spectral filter is closed')
        n = self.nodes
        if len(residuals) != n or any(len(row) != 3 for row in residuals):
            raise ValueError('expected N vectors of 3 residuals')
        values = (ctypes.c_double * (3*n))(*(v for row in residuals for v in row))
        eig = (ctypes.c_double * (3*n))()
        modes = (ctypes.c_double * (3*n*n))()
        out = _SpectralOutput()
        try:
            update_modes = self._lib.hm_spectral_update_modes
        except AttributeError as exc:
            raise RuntimeError('core library does not support spectral mode export') from exc
        dp = ctypes.POINTER(ctypes.c_double)
        update_modes.argtypes = [ctypes.c_void_p, dp, ctypes.c_size_t, ctypes.POINTER(_SpectralOutput),
                                 dp, ctypes.c_size_t, dp, ctypes.c_size_t]
        update_modes.restype = ctypes.c_int
        status = update_modes(self._handle, values, len(values), ctypes.byref(out),
                              eig, len(eig), modes, len(modes))
        if status < 0:
            raise ValueError('invalid spectral sample or eigensolver failed')
        spectral = SpectralUpdate(status, out.samples, *(tuple(getattr(out, name)) for name in
                                  ('wind', 'largest', 'critical', 'ipr', 'effective')),
                                  tuple(out.local_fault[:n]), tuple(out.anomaly[:n]), tuple(out.quarantined[:n]))
        return SpectralModesUpdate(spectral, tuple(tuple(eig[a*n+k] for k in range(n)) for a in range(3)),
                                   tuple(tuple(tuple(modes[(a*n+k)*n+i] for i in range(n)) for k in range(n))
                                         for a in range(3)))

    def reset(self):
        if not self._handle:
            raise RuntimeError('spectral filter is closed')
        self._lib.hm_spectral_reset(self._handle)

    def close(self):
        handle = getattr(self, '_handle', None)
        if handle:
            self._lib.hm_spectral_destroy(handle)
            self._handle = None

    def __enter__(self):
        if not self._handle:
            raise RuntimeError('spectral filter is closed')
        return self

    def __exit__(self, *args):
        self.close()

    def __del__(self):
        self.close()


class _RbfOutput(ctypes.Structure):
    _fields_ = [('mean', ctypes.c_double * 3), ('variance', ctypes.c_double * 3),
                ('used', ctypes.c_size_t), ('active', ctypes.c_size_t)]


@dataclass(frozen=True)
class RbfPrediction:
    mean: tuple
    variance: tuple
    used: int
    active: int


class RbfField:
    """Bounded experimental LODO residual field; caller supplies vetted observations."""
    def __init__(self, sigma, *, library=None, length_space=2., length_time=3., signal_std=1.,
                 jitter=1e-8, max_age=10., max_distance=20., advection_scale_s=0.):
        if len(sigma) != 3:
            raise ValueError('sigma must contain exactly three values')
        path = Path(library) if library is not None else default_library_path()
        try:
            self._lib = ctypes.CDLL(str(path.resolve()))
        except OSError as exc:
            raise RuntimeError(f'cannot load core library at {path}; build it with CMake') from exc
        self._lib.hm_api_version.argtypes = []
        self._lib.hm_api_version.restype = ctypes.c_int
        if self._lib.hm_api_version() != 1:
            raise RuntimeError("unsupported core ABI version")
        dp = ctypes.POINTER(ctypes.c_double)
        self._lib.hm_rbf_create.argtypes = [dp, ctypes.c_size_t] + [ctypes.c_double] * 7
        self._lib.hm_rbf_create.restype = ctypes.c_void_p
        self._lib.hm_rbf_destroy.argtypes = [ctypes.c_void_p]
        self._lib.hm_rbf_destroy.restype = None
        self._lib.hm_rbf_reset.argtypes = [ctypes.c_void_p]
        self._lib.hm_rbf_reset.restype = ctypes.c_int
        self._lib.hm_rbf_add.argtypes = [ctypes.c_void_p, ctypes.c_size_t, dp, ctypes.c_size_t,
                                        ctypes.c_double, dp, ctypes.c_size_t, ctypes.c_double]
        self._lib.hm_rbf_add.restype = ctypes.c_int
        self._lib.hm_rbf_predict.argtypes = [ctypes.c_void_p, ctypes.c_size_t, dp, ctypes.c_size_t,
                                            ctypes.c_double, ctypes.POINTER(_RbfOutput)]
        self._lib.hm_rbf_predict.restype = ctypes.c_int
        self._handle = self._lib.hm_rbf_create((ctypes.c_double*3)(*sigma), 3, length_space, length_time,
                                               signal_std, jitter, max_age, max_distance, advection_scale_s)
        if not self._handle:
            raise ValueError('invalid RBF configuration')

    def _require(self):
        if not self._handle:
            raise RuntimeError('RBF field is closed')
        return self._handle

    def add(self, owner, position, timestamp, residual, gamma=1.):
        if type(owner) is not int or not 0 <= owner < 32 or len(position) != 3 or len(residual) != 3:
            raise ValueError('invalid owner or vector dimensions')
        p, r = (ctypes.c_double*3)(*position), (ctypes.c_double*3)(*residual)
        if self._lib.hm_rbf_add(self._require(), owner, p, 3, timestamp, r, 3, gamma) != 1:
            raise ValueError('invalid RBF anchor')

    def predict(self, excluded_owner, position, timestamp):
        if type(excluded_owner) is not int or not 0 <= excluded_owner < 32 or len(position) != 3:
            raise ValueError('invalid owner or position dimensions')
        result = _RbfOutput()
        if self._lib.hm_rbf_predict(self._require(), excluded_owner, (ctypes.c_double*3)(*position),
                                    3, timestamp, ctypes.byref(result)) != 1:
            raise ValueError('invalid RBF query or non-positive covariance')
        return RbfPrediction(tuple(result.mean), tuple(result.variance), result.used, result.active)

    def reset(self):
        self._lib.hm_rbf_reset(self._require())

    def close(self):
        handle = getattr(self, '_handle', None)
        if handle:
            self._lib.hm_rbf_destroy(handle)
            self._handle = None

    def __enter__(self):
        self._require()
        return self

    def __exit__(self, *args):
        self.close()

    def __del__(self):
        self.close()


@dataclass(frozen=True)
class SpatialDiagnostics:
    dirichlet: float
    degree: tuple
    divergence: tuple
    gamma: tuple


class _SpatialOutput(ctypes.Structure):
    _fields_ = [('dirichlet', ctypes.c_double), ('degree', ctypes.c_double * 32),
                ('divergence', ctypes.c_double * 32), ('gamma', ctypes.c_double * 32)]


def spatial_diagnostics(positions, mode, innovation, *, length, radius, min_degree, library=None):
    """Standalone spatial diagnostics; does not classify or admit anchors."""
    n = len(positions)
    if not 1 <= n <= 32 or len(mode) != n or len(innovation) != n or any(len(p) != 3 for p in positions):
        raise ValueError('invalid spatial diagnostic dimensions')
    path = Path(library) if library is not None else default_library_path()
    try:
        lib = ctypes.CDLL(str(path.resolve()))
    except OSError as exc:
        raise RuntimeError(f'cannot load core library at {path}; build it with CMake') from exc
    lib.hm_api_version.argtypes = []
    lib.hm_api_version.restype = ctypes.c_int
    if lib.hm_api_version() != 1:
        raise RuntimeError('unsupported core ABI version')
    dp = ctypes.POINTER(ctypes.c_double)
    lib.hm_spatial_diagnostics.argtypes = [ctypes.c_size_t, dp, ctypes.c_size_t, dp, ctypes.c_size_t,
                                           dp, ctypes.c_size_t, ctypes.c_double, ctypes.c_double,
                                           ctypes.c_double, ctypes.POINTER(_SpatialOutput)]
    lib.hm_spatial_diagnostics.restype = ctypes.c_int
    p = (ctypes.c_double * (3*n))(*(x for point in positions for x in point))
    v = (ctypes.c_double * n)(*mode)
    z = (ctypes.c_double * n)(*innovation)
    out = _SpatialOutput()
    if lib.hm_spatial_diagnostics(n, p, 3*n, v, n, z, n, length, radius, min_degree, ctypes.byref(out)) != 1:
        raise ValueError('invalid spatial diagnostic sample')
    return SpatialDiagnostics(out.dirichlet, tuple(out.degree[:n]), tuple(out.divergence[:n]), tuple(out.gamma[:n]))
