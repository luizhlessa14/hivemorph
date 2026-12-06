"""Analytical and numerical checks for the experimental 3D model."""
import json
import math
import subprocess
import sys
from dataclasses import replace

import pytest

from sim.math3d import dot, euler, matvec, rotate
from sim.quad3d import G, QuadParams, State3D, hover_state, step
from sim.quad3d_control import baseline_control, mix
from sim.run_quad3d import evaluate, simulate


def test_healthy_hover_force_moment_and_imu():
    p = QuadParams()
    state = hover_state(p)
    r = step(p, state, state.motor_speed, (1.,)*4, (0.,)*3, 0.01)
    assert r.acceleration_world == pytest.approx((0.,0.,0.), abs=1e-12)
    assert r.torque_body == pytest.approx((0.,0.,0.), abs=1e-12)
    assert r.specific_force_body == pytest.approx((0.,0.,G), abs=1e-12)
    assert r.state.position_m == pytest.approx(state.position_m)


def test_fault_rotor_produces_correct_asymmetric_moment_and_reduced_thrust():
    p = QuadParams()
    state = hover_state(p)
    healthy = step(p,state,state.motor_speed,(1.,)*4,(0.,)*3,0.01)
    for rotor in range(4):
        efficiency = tuple(0.5 if i == rotor else 1. for i in range(4))
        failed = step(p,state,state.motor_speed,efficiency,(0.,)*3,0.01)
        lost = 0.5*p.max_thrust_n*state.motor_speed[rotor]**2
        x,y,_ = p.rotor_positions_m[rotor]
        assert failed.torque_body[0] == pytest.approx(-y*lost)
        assert failed.torque_body[1] == pytest.approx(x*lost)
        assert failed.torque_body[2] == pytest.approx(-0.5*p.spin_directions[rotor]*p.max_reaction_torque_nm*state.motor_speed[rotor]**2)
        assert failed.acceleration_world[2] < healthy.acceleration_world[2]


def test_motor_lag_and_saturation_mixer():
    p = QuadParams()
    state = State3D()
    r = step(p,state,(1.,)*4,(1.,)*4,(0.,)*3,0.01)
    assert r.state.motor_speed == pytest.approx((-math.expm1(-0.01/p.motor_tau_s),)*4)
    command, saturated = mix(p,(p.mass_kg*G,0.,0.,0.))
    assert not saturated
    assert matvec(p.allocation_matrix(),tuple(x*x for x in command)) == pytest.approx((p.mass_kg*G,0.,0.,0.))
    command, saturated = mix(p,(100.,10.,10.,10.))
    assert saturated and all(0 <= u <= 1 for u in command)


def test_free_fall_analytic_and_convergence():
    p = replace(QuadParams(),drag_n_per_m_s=0)
    def run(dt):
        state = State3D(position_m=(0.,0.,10.))
        for _ in range(round(1/dt)):
            state = step(p,state,(0.,)*4,(1.,)*4,(0.,)*3,dt).state
        return state
    coarse, fine = run(0.02), run(0.01)
    assert fine.velocity_m_s[2] == pytest.approx(-G, abs=1e-10)
    assert abs(fine.position_m[2]-(10-G/2)) < abs(coarse.position_m[2]-(10-G/2))
    assert fine.position_m[2] == pytest.approx(10-G/2, abs=0.05)


def test_free_rotation_energy_and_momentum_error_converges():
    p = replace(QuadParams(), gravity_m_s2=0., drag_n_per_m_s=0.,
                inertia_kg_m2=((0.02,0.,0.),(0.,0.03,0.),(0.,0.,0.04)))
    initial = State3D(omega_rad_s=(0.7,1.1,0.4))
    momentum = rotate(initial.quaternion,matvec(p.inertia_kg_m2,initial.omega_rad_s))
    energy = 0.5*dot(initial.omega_rad_s,matvec(p.inertia_kg_m2,initial.omega_rad_s))
    def run(dt):
        state = initial
        for _ in range(round(1/dt)):
            state = step(p,state,(0.,)*4,(1.,)*4,(0.,)*3,dt).state
        return state
    coarse, fine = run(0.02),run(0.005)
    def error(s):
        angular_momentum = rotate(s.quaternion,matvec(p.inertia_kg_m2,s.omega_rad_s))
        e = 0.5*dot(s.omega_rad_s,matvec(p.inertia_kg_m2,s.omega_rad_s))
        return abs(e-energy), math.sqrt(sum((a-b)**2 for a,b in zip(angular_momentum,momentum)))
    assert error(fine)[0] < error(coarse)[0]
    assert error(fine)[1] < error(coarse)[1]
    assert dot(fine.quaternion,fine.quaternion) == pytest.approx(1,abs=1e-12)


def test_attitude_feedback_commands_restoring_roll():
    p = QuadParams()
    angle = 0.1
    state = replace(hover_state(p), quaternion=(math.cos(angle/2),math.sin(angle/2),0.,0.))
    command, _ = baseline_control(p,state,(0.,0.,0.))
    wrench = matvec(p.allocation_matrix(),tuple(v*v for v in command))
    assert euler(state.quaternion)[0] == pytest.approx(angle)
    assert wrench[1] < 0


def test_simulation_reproducible_and_all_rotors_supported():
    for rotor in range(4):
        result = simulate(scenario="rotor", seed=4, adaptive=True, duration=4, fault_rotor=rotor)
        assert result == simulate(scenario="rotor", seed=4, adaptive=True, duration=4, fault_rotor=rotor)
        assert all(math.isfinite(x) and 0 <= x <= 1 for x in result.final_health)
        assert result.detected_rotor == rotor


def test_healthy_bias_does_not_trigger_adaptation_after_calibration():
    base = simulate(scenario="healthy",seed=0,adaptive=False,duration=4)
    adaptive = simulate(scenario="healthy",seed=0,adaptive=True,duration=4)
    assert adaptive.altitude_rmse_m == pytest.approx(base.altitude_rmse_m, abs=1e-9)
    assert adaptive.detected_rotor is None


def test_paired_report_and_cli():
    report = evaluate([0,1], scenarios=("healthy","wind"), duration=3)
    assert report == evaluate([0,1], scenarios=("healthy","wind"), duration=3)
    assert len(report["groups"]) == 2
    assert report["groups"][0]["summary"]["adaptive"]["false_detections"] <= 2
    run = subprocess.run([sys.executable,"-m","sim.run_quad3d","--seeds","1","--duration","3",
                          "--scenarios","rotor_wind","--rotor","2","--wind","0.1","0.2","-0.3"],
                         check=True,capture_output=True,text=True)
    data = json.loads(run.stdout)
    assert data["settings"]["fault_rotor"] == 2
    assert data["groups"][0]["event_wind_force_n"] == [0.1,0.2,-0.3]


@pytest.mark.parametrize("kwargs", [{"mass_kg":0}, {"inertia_kg_m2":((1.,0.,0.),(0.,-1.,0.),(0.,0.,1.))},
                                    {"motor_tau_s":0}, {"spin_directions":(1,1,1,1)}])
def test_bad_vehicle_parameters_rejected(kwargs):
    with pytest.raises(ValueError):
        QuadParams(**kwargs)


def test_bad_state_and_experiment_rejected():
    with pytest.raises(ValueError):
        State3D(quaternion=(0.,0.,0.,0.))
    with pytest.raises(ValueError):
        step(QuadParams(),hover_state(QuadParams()),(1.1,0.,0.,0.),(1.,)*4,(0.,)*3,0.01)
    for kwargs in ({"scenario":"invalid"}, {"dt":0}, {"fault_rotor":4}, {"wind_override":(float("nan"),0.,0.)}):
        with pytest.raises(ValueError):
            simulate(**({"scenario":"healthy","seed":0,"adaptive":True} | kwargs))
    with pytest.raises(ValueError):
        evaluate([0,0])


def test_free_linear_momentum_is_conserved_without_forces():
    p = replace(QuadParams(), gravity_m_s2=0., drag_n_per_m_s=0.)
    initial = State3D(velocity_m_s=(1.0,-0.4,0.3), omega_rad_s=(0.2,0.1,-0.3))
    state = initial
    for _ in range(100):
        state = step(p,state,(0.,)*4,(1.,)*4,(0.,)*3,0.01).state
    assert state.velocity_m_s == pytest.approx(initial.velocity_m_s, abs=1e-12)
    assert state.position_m == pytest.approx(tuple(a+b for a,b in zip(initial.position_m,initial.velocity_m_s)))


def test_3d_wind_and_specific_force_follow_newtons_law():
    p = QuadParams()
    state = hover_state(p)
    wind = (1.,-0.5,0.3)
    result = step(p,state,state.motor_speed,(1.,)*4,wind,0.01)
    assert result.acceleration_world == pytest.approx(tuple(x/p.mass_kg for x in wind))
    assert result.specific_force_body == pytest.approx((1.,-0.5,G+0.3))


def test_imu_bias_has_effect_in_healthy_scenario():
    unbiased = simulate(scenario="healthy",seed=0,adaptive=True,duration=4,
                        accel_bias=(0.,0.,0.),gyro_bias=(0.,0.,0.),gyro_noise=0.,accel_noise=0.)
    biased = simulate(scenario="healthy",seed=0,adaptive=True,duration=4,
                      accel_bias=(0.,0.,-1.),gyro_bias=(0.,0.,0.),gyro_noise=0.,accel_noise=0.)
    assert unbiased.altitude_rmse_m < 1e-10
    # A constant bias present during nominal calibration is absorbed by the
    # estimated offset; this does not validate bias changes after calibration.
    assert biased.altitude_rmse_m < 1e-9
    assert biased.detected_rotor is None


def test_severe_fault_reports_saturation_and_unsafe_envelope():
    options = {"scenario": "rotor_wind", "seed": 0, "fault_efficiency_override": 0.3, "gyro_noise": 0.02}
    for adaptive in (False, True):
        result = simulate(**options, adaptive=adaptive)
        assert result.unsafe_envelope
        assert result.saturation_fraction > 0.5
        assert math.isfinite(result.altitude_rmse_m)
