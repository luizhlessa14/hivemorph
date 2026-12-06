"""Build the native C ABI once for integration tests when no library is supplied."""
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest


@pytest.fixture(scope="session")
def core_library(tmp_path_factory):
    configured = os.environ.get("HIVEMORPH_CORE_LIBRARY")
    if configured:
        path = Path(configured).resolve()
        if not path.is_file():
            pytest.fail(f"HIVEMORPH_CORE_LIBRARY does not exist: {path}")
        return path
    local_cmake = Path(sys.executable).parent / ("cmake.exe" if sys.platform == "win32" else "cmake")
    cmake = str(local_cmake) if local_cmake.is_file() else shutil.which("cmake")
    if not cmake:
        pytest.fail("CMake 3.22+ and a C++20 compiler are required for core integration tests")
    root = Path(__file__).resolve().parents[1]
    build = tmp_path_factory.mktemp("native-core")
    subprocess.run([cmake, "-S", str(root / "core"), "-B", str(build), "-DCMAKE_BUILD_TYPE=Release"], check=True)
    subprocess.run([cmake, "--build", str(build), "--config", "Release", "--parallel"], check=True)
    suffix = ".dll" if sys.platform == "win32" else (".dylib" if sys.platform == "darwin" else ".so")
    candidates = list(build.rglob("*hivemorph_c_api*" + suffix))
    if not candidates:
        pytest.fail("C ABI library was not produced by CMake")
    return candidates[0]
