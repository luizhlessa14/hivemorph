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
