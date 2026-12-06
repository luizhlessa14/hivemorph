"""Attitude/altitude baseline and experimental residual estimator; not for flight."""
from __future__ import annotations
import math
from dataclasses import dataclass
from models.residual import ResidualMLP
from sim.math3d import cross, dot, euler, matvec, rotate, solve
from sim.quad3d import QuadParams, State3D


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def mix(p: QuadParams, desired_wrench, estimated_efficiency=(1.,1.,1.,1.)):
    """Invert allocation then clip squared normalized speeds, no optimal redistribution."""
    if len(estimated_efficiency) != 4 or any(not math.isfinite(e) or not 0.1 <= e <= 1 for e in estimated_efficiency):
        raise ValueError("estimated efficiencies must be finite in [0.1, 1]")
    raw = solve(p.allocation_matrix(estimated_efficiency), desired_wrench)
    clipped = tuple(clamp(v, 0., 1.) for v in raw)
    return tuple(math.sqrt(v) for v in clipped), any(v <= 0. or v >= 1. for v in raw)


def baseline_control(p: QuadParams, state: State3D, measured_gyro,
                     efficiency=(1.,1.,1.,1.), wind_accel=(0.,0.,0.)):
    """Level-attitude and altitude PD; attitude and height are ideal measurements."""
    roll, pitch, yaw = euler(state.quaternion)
    z_acc = clamp(2.0*(1.0-state.position_m[2]) - 2.2*state.velocity_m_s[2], -4., 4.)
    vertical_fraction = max(0.3, rotate(state.quaternion, (0.,0.,1.))[2])
    collective = p.mass_kg*(p.gravity_m_s2 + z_acc - clamp(wind_accel[2], -3., 3.))/vertical_fraction
    torques = (-0.8*roll - 0.16*measured_gyro[0],
               -0.8*pitch - 0.16*measured_gyro[1],
               -0.3*yaw - 0.10*measured_gyro[2])
    return mix(p, (collective, *torques), efficiency)


@dataclass(frozen=True)
class EnvironmentalLatent3D:
    """Shareable hypothesis: world-frame environmental acceleration, m/s²."""
    wind_accel_m_s2: tuple[float, float, float]


@dataclass(frozen=True)
class LocalLatent3D:
    """Vehicle-specific hypotheses, never serialized in a hive wind frame."""
    rotor_efficiency: tuple[float, float, float, float]
    torque_residual_nm: tuple[float, float, float]


@dataclass(frozen=True)
class ResidualLatent3D:
    environment: EnvironmentalLatent3D
    local: LocalLatent3D


class ResidualEstimator3D:
    """Single-rotor torque hypothesis + three MLPs for remaining world force.

    Requires ideal attitude, velocity and motor speeds plus assumed physical
    parameters. A small-residual hypothesis gate and smoothing are heuristics;
    the model is not an identifiable general-purpose fault classifier.
    """
    def __init__(self, p: QuadParams, seed: int):
        self.p = p
        self.loss = [0.,0.,0.,0.]
        self.torque_residual = [0.,0.,0.]
        self.nets = [ResidualMLP(seed=seed+i) for i in range(3)]
        self.prev_gyro = None

    def efficiency(self):
        return tuple(1.0 - v for v in self.loss)

    @staticmethod
    def features(motors, velocity):
        return [2*sum(motors)/4 - 1, clamp(velocity[2]/5, -1., 1.)]

    def wind_accel(self, motors, velocity):
        x = self.features(motors, velocity)
        return tuple(net.predict(x) for net in self.nets)

    def latent(self, motors, velocity):
        """Snapshot with explicit scopes; network code must select environment only.

        Neural parameters, internal sensor biases and native state are local and
        are not part of this snapshot or any shared payload.
        """
        return ResidualLatent3D(EnvironmentalLatent3D(self.wind_accel(motors, velocity)),
                                LocalLatent3D(self.efficiency(), tuple(self.torque_residual)))

    def update(self, before: State3D, motors, gyro, specific_force, dt):
        """Update *after* the measurement; never receives the true fault or wind."""
        if self.prev_gyro is None:
            self.prev_gyro = gyro
            return
        p = self.p
        alpha = tuple((a-b)/dt for a,b in zip(gyro, self.prev_gyro))
        inertial = matvec(p.inertia_kg_m2, alpha)
        gyro_term = cross(self.prev_gyro, matvec(p.inertia_kg_m2, self.prev_gyro))
        expected = matvec(p.allocation_matrix(), tuple(m*m for m in motors))[1:]
        measured_residual = tuple(inertial[i]+gyro_term[i]-expected[i] for i in range(3))
        a = -math.expm1(-dt/0.35)
        self.torque_residual = [x+a*(m-x) for x,m in zip(self.torque_residual, measured_residual)]
        columns = p.allocation_matrix()
        candidates = []
        for i, motor in enumerate(motors):
            c = tuple(columns[j][i]*motor*motor for j in (1,2,3))
            norm = dot(c,c)
            loss = clamp(-dot(self.torque_residual,c)/norm, 0., 0.8) if norm > 1e-8 else 0.
            error = sum((self.torque_residual[j]+loss*c[j])**2 for j in range(3))
            candidates.append((error, i, loss))
        error, rotor, loss = min(candidates)
        resid_norm = dot(self.torque_residual, self.torque_residual)
        target = [0.]*4
        if loss >= 0.08 and resid_norm > 1e-6 and error < 0.35*resid_norm:
            target[rotor] = loss
        b = -math.expm1(-dt/0.5)
        self.loss = [v+b*(t-v) for v,t in zip(self.loss,target)]
        self.prev_gyro = gyro

        # Convert accelerometer specific force to world kinematic acceleration.
        world_specific = rotate(before.quaternion, specific_force)
        measured_accel = (world_specific[0], world_specific[1], world_specific[2]-p.gravity_m_s2)
        thrust = p.max_thrust_n*sum(m*m*e for m,e in zip(motors,self.efficiency()))
        world_thrust = rotate(before.quaternion, (0.,0.,thrust/p.mass_kg))
        expected_accel = tuple(world_thrust[i] - p.drag_n_per_m_s*before.velocity_m_s[i]/p.mass_kg
                               - (p.gravity_m_s2 if i == 2 else 0.) for i in range(3))
        features = self.features(motors, before.velocity_m_s)
        for i,net in enumerate(self.nets):
            target = clamp(measured_accel[i]-expected_accel[i], -5., 5.)
            net.train(features, target, learning_rate=min(0.25,-math.expm1(-2*dt)))
