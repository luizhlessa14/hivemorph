"""Deterministic spatial force fields for the quadrotor simulation only.

These produce force in newtons, not air velocity. Neither controllers nor hive
peers receive the field object; it is sampled only by the plant and scoring.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass


def _vector(values, label):
    if len(values) != 3 or any(not math.isfinite(v) or abs(v) > 100 for v in values):
        raise ValueError(f"{label} must have three finite components within ±100")
    return tuple(float(v) for v in values)


@dataclass(frozen=True)
class WindField:
    """World-frame force field, with fixed seeded offset for gust/vortex center."""
    kind: str = "uniform"
    seed: int = 0
    base_force_n: tuple = (0.4, -0.2, -0.6)
    advection_m_s: tuple = (0.5, 0., 0.)
    length_m: float = 2.0

    def __post_init__(self):
        if self.kind not in ("uniform", "shear", "gust", "vortex"):
            raise ValueError("unknown wind field")
        if type(self.seed) is not int:
            raise ValueError("seed must be an integer")
        _vector(self.base_force_n, "base force")
        _vector(self.advection_m_s, "advection")
        if not math.isfinite(self.length_m) or not 0.01 <= self.length_m <= 100:
            raise ValueError("length_m must be in [0.01, 100]")

    def center(self, elapsed_s):
        if not math.isfinite(elapsed_s) or abs(elapsed_s) > 1e6:
            raise ValueError("invalid elapsed time")
        rng = random.Random(self.seed ^ 0x57494E44)
        origin = (rng.uniform(-.3, .3), rng.uniform(-.3, .3), 1.)
        return tuple(origin[i] + self.advection_m_s[i] * elapsed_s for i in range(3))

    def force(self, position_m, elapsed_s):
        if len(position_m) != 3 or any(not math.isfinite(v) for v in position_m):
            raise ValueError("position must have three finite components")
        p = tuple(position_m)
        if not math.isfinite(elapsed_s) or abs(elapsed_s) > 1e6:
            raise ValueError("invalid elapsed time")
        if self.kind == "uniform":
            return tuple(self.base_force_n)
        x, y, z = p
        if self.kind == "shear":
            # Smooth and bounded; avoids unrealistic unbounded forces far away.
            return (self.base_force_n[0] + .8*math.tanh((z-1.)/self.length_m),
                    self.base_force_n[1] + .6*math.tanh(x/self.length_m),
                    self.base_force_n[2] + .3*math.tanh(y/self.length_m))
        center = self.center(elapsed_s)
        dx, dy, dz = (p[i]-center[i] for i in range(3))
        envelope = math.exp(-(dx*dx+dy*dy+dz*dz)/(2*self.length_m*self.length_m))
        if self.kind == "gust":
            return tuple(self.base_force_n[i] + a*envelope for i, a in enumerate((1.5, .4, -.3)))
        return (self.base_force_n[0] - .8*dy*envelope/self.length_m,
                self.base_force_n[1] + .8*dx*envelope/self.length_m,
                self.base_force_n[2])
