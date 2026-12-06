import math

import pytest

from sim.wind_field import WindField


def test_uniform_is_constant():
    w = WindField(kind="uniform", base_force_n=(1., 2., 3.))
    assert w.force((9., -1., .5), 3.) == (1., 2., 3.)
    assert w.force((-4., 6., 8.), 12.) == (1., 2., 3.)


def test_fields_are_continuous_and_deterministic():
    for name in ("shear", "gust", "vortex"):
        field = WindField(kind=name, seed=42)
        p = (0.3, -0.2, 1.1)
        assert field.force(p, 2.) == WindField(kind=name, seed=42).force(p, 2.)
        assert all(abs(a-b) < 1e-5 for a,b in zip(field.force(p, 2.), field.force((p[0]+1e-6,p[1],p[2]), 2.)))
    assert WindField(kind='gust', seed=42).center(0) != WindField(kind='gust', seed=43).center(0)


def test_gust_advection_and_vortex_opposite_signs():
    gust = WindField(kind='gust', seed=4, base_force_n=(0,0,0), advection_m_s=(.5, 0, 0))
    assert gust.force(gust.center(0), 0) == pytest.approx(gust.force(gust.center(4), 4))
    assert gust.force(gust.center(4), 4)[0] > gust.force(gust.center(0), 4)[0]
    vortex = WindField(kind='vortex', seed=4, base_force_n=(0,0,0), advection_m_s=(0,0,0))
    c = vortex.center(0)
    a = vortex.force((c[0]+1,c[1],c[2]), 0)
    b = vortex.force((c[0]-1,c[1],c[2]), 0)
    assert a[1] > 0 and b[1] < 0
    assert a[1] == pytest.approx(-b[1])


@pytest.mark.parametrize('kwargs', [{'kind':'missing'}, {'seed':0.2}, {'length_m':0},
                                    {'base_force_n':(math.nan,0,0)}])
def test_bad_field_configuration(kwargs):
    with pytest.raises(ValueError):
        WindField(**kwargs)


def test_pipeline_samples_field_at_each_plant_position(monkeypatch, core_library):
    import sim.run_integrated as pipeline

    calls = []
    plant_calls = []
    original_force = WindField.force
    original_step = pipeline.step

    def force(self, position_m, elapsed_s):
        value = original_force(self, position_m, elapsed_s)
        calls.append((tuple(position_m), elapsed_s, value))
        return value

    def step(params, state, command, health, wind, dt):
        plant_calls.append((tuple(state.position_m), wind))
        return original_step(params, state, command, health, wind, dt)

    monkeypatch.setattr(WindField, 'force', force)
    monkeypatch.setattr(pipeline, 'step', step)
    pipeline.simulate(seed=1, use_hive=False, library=core_library, agents=2, steps=110,
                      scenario='wind', environment='shear')
    assert len(calls) == 20
    for (position, elapsed, value), (plant_position, plant_wind) in zip(calls, plant_calls[200:]):
        assert position == plant_position
        assert 0 <= elapsed <= .18
        assert value == plant_wind


def test_uniform_explicit_is_default(core_library):
    from dataclasses import asdict

    from sim.run_integrated import simulate

    kwargs = {"seed": 3, "use_hive": True, "library": core_library, "agents": 2, "steps": 110, "scenario": 'wind'}
    assert asdict(simulate(**kwargs)) == asdict(simulate(**kwargs, environment='uniform'))
