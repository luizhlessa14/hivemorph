"""Idealized 3D quadrotor rigid-body plant, for simulation only."""
from __future__ import annotations

import math
from dataclasses import dataclass

from sim.math3d import cross, dot, integrate_quaternion, matvec, rotate, solve, unrotate

G = 9.80665


@dataclass(frozen=True)
class QuadParams:
    mass_kg: float = 1.0
    inertia_kg_m2: tuple = ((0.02, 0.0, 0.0), (0.0, 0.02, 0.0), (0.0, 0.0, 0.04))
    # Rotor position in body coordinates (x forward, y left, z up), meters.
    rotor_positions_m: tuple = ((0.13, 0.13, 0.0), (-0.13, 0.13, 0.0),
                               (-0.13, -0.13, 0.0), (0.13, -0.13, 0.0))
    spin_directions: tuple = (1, -1, 1, -1)
    max_thrust_n: float = 6.0
    max_reaction_torque_nm: float = 0.08
    motor_tau_s: float = 0.06
    drag_n_per_m_s: float = 0.15
    gravity_m_s2: float = G

    def __post_init__(self):
        if len(self.inertia_kg_m2) != 3 or any(len(row) != 3 for row in self.inertia_kg_m2):
            raise ValueError("inertia must be a 3x3 matrix")
        if len(self.rotor_positions_m) != 4 or any(len(row) != 3 for row in self.rotor_positions_m):
            raise ValueError("exactly four 3D rotor positions are required")
        if len(self.spin_directions) != 4 or any(x not in (-1, 1) for x in self.spin_directions):
            raise ValueError("four spin directions must be +1 or -1")
        vals = [self.mass_kg, self.max_thrust_n, self.max_reaction_torque_nm,
                self.motor_tau_s, self.drag_n_per_m_s, self.gravity_m_s2]
        vals += [x for row in self.inertia_kg_m2 for x in row]
        vals += [x for row in self.rotor_positions_m for x in row]
        if not all(math.isfinite(x) for x in vals):
            raise ValueError("parameters must be finite")
        if min(self.mass_kg, self.max_thrust_n, self.max_reaction_torque_nm, self.motor_tau_s) <= 0:
            raise ValueError("mass, thrust, reaction torque and motor time constant must be positive")
        if self.drag_n_per_m_s < 0 or self.gravity_m_s2 < 0:
            raise ValueError("drag and gravity must be nonnegative")
        if self.mass_kg*self.gravity_m_s2 >= 4*self.max_thrust_n:
            raise ValueError("vehicle requires healthy hover thrust margin")
        I = self.inertia_kg_m2
        if any(abs(I[i][j]-I[j][i]) > 1e-10 for i in range(3) for j in range(3)):
            raise ValueError("inertia must be symmetric")
        det = (I[0][0]*(I[1][1]*I[2][2]-I[1][2]*I[2][1]) -
               I[0][1]*(I[1][0]*I[2][2]-I[1][2]*I[2][0]) +
               I[0][2]*(I[1][0]*I[2][1]-I[1][1]*I[2][0]))
        if I[0][0] <= 0 or I[0][0]*I[1][1]-I[0][1]*I[1][0] <= 0 or det <= 1e-12:
            raise ValueError("inertia must be positive definite")
        solve(self.allocation_matrix(), (0.0, 0.0, 0.0, 0.0))

    def allocation_matrix(self, efficiencies=(1.,1.,1.,1.)):
        return tuple(tuple(efficiencies[i] * coefficient for i, coefficient in enumerate(row)) for row in (
            (self.max_thrust_n,)*4,
            tuple(p[1]*self.max_thrust_n for p in self.rotor_positions_m),
            tuple(-p[0]*self.max_thrust_n for p in self.rotor_positions_m),
            tuple(s*self.max_reaction_torque_nm for s in self.spin_directions)))


@dataclass(frozen=True)
class State3D:
    position_m: tuple = (0., 0., 1.)
    velocity_m_s: tuple = (0., 0., 0.)
    quaternion: tuple = (1., 0., 0., 0.)
    omega_rad_s: tuple = (0., 0., 0.)
    motor_speed: tuple = (0., 0., 0., 0.)

    def __post_init__(self):
        if (len(self.position_m) != 3 or len(self.velocity_m_s) != 3 or
                len(self.quaternion) != 4 or len(self.omega_rad_s) != 3 or len(self.motor_speed) != 4):
            raise ValueError("invalid state dimensions")
        if not all(math.isfinite(v) for v in (*self.position_m, *self.velocity_m_s, *self.quaternion,
                                               *self.omega_rad_s, *self.motor_speed)):
            raise ValueError("state values must be finite")
        if abs(dot(self.quaternion, self.quaternion)-1.0) > 1e-6:
            raise ValueError("quaternion must be normalized")
        if any(not 0 <= v <= 1 for v in self.motor_speed):
            raise ValueError("motor speeds must be in [0, 1]")


@dataclass(frozen=True)
class StepResult:
    state: State3D
    acceleration_world: tuple
    specific_force_body: tuple
    torque_body: tuple


def hover_state(p: QuadParams) -> State3D:
    speed = math.sqrt(p.mass_kg*p.gravity_m_s2/(4*p.max_thrust_n))
    return State3D(motor_speed=(speed,)*4)


def step(p: QuadParams, state: State3D, command, efficiency, wind_force_world, dt: float) -> StepResult:
    """Integrate motors, body dynamics and world position for one fixed step.

    Forces and angular acceleration use the start-of-step attitude/rates and
    end-of-step motor speed; translation and rate are semi-implicit Euler.
    """
    if not math.isfinite(dt) or not 0 < dt <= 0.05:
        raise ValueError("dt must be in (0, 0.05]")
    if len(command) != 4 or len(efficiency) != 4 or len(wind_force_world) != 3:
        raise ValueError("invalid actuator or wind dimensions")
    if any(not math.isfinite(x) or not 0 <= x <= 1 for x in (*command, *efficiency)):
        raise ValueError("commands and efficiencies must be finite and in [0, 1]")
    if any(not math.isfinite(x) for x in wind_force_world):
        raise ValueError("wind must be finite")
    lag = -math.expm1(-dt/p.motor_tau_s)
    motors = tuple(m + lag*(u-m) for m,u in zip(state.motor_speed, command))
    squared = tuple(m*m for m in motors)
    force_z, tx, ty, tz = matvec(p.allocation_matrix(efficiency), squared)
    force_world = rotate(state.quaternion, (0., 0., force_z))
    acceleration = tuple((force_world[i]+wind_force_world[i]-p.drag_n_per_m_s*state.velocity_m_s[i])/p.mass_kg
                         - (p.gravity_m_s2 if i == 2 else 0.0) for i in range(3))
    specific_force = unrotate(state.quaternion, (acceleration[0], acceleration[1], acceleration[2]+p.gravity_m_s2))
    inertia_omega = matvec(p.inertia_kg_m2, state.omega_rad_s)
    gyroscopic = cross(state.omega_rad_s, inertia_omega)
    alpha = solve(p.inertia_kg_m2, tuple(t-c for t,c in zip((tx,ty,tz), gyroscopic)))
    omega = tuple(w+a*dt for w,a in zip(state.omega_rad_s, alpha))
    velocity = tuple(v+a*dt for v,a in zip(state.velocity_m_s, acceleration))
    position = tuple(x+v*dt for x,v in zip(state.position_m, velocity))
    return StepResult(State3D(position, velocity, integrate_quaternion(state.quaternion, omega, dt), omega, motors),
                      acceleration, specific_force, (tx,ty,tz))
