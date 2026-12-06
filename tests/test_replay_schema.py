import copy
import json
import math

import pytest

from viz.schema import validate_trace


def test_replay_schema_has_observed_rbf_and_isolated_truth(core_library, tmp_path):
    from scripts.run_mvp_demo import run
    report = run(tmp_path, library=core_library, seeds=2, agents=4, steps=300, include_hybrid=True)
    trace = report['replay_trace']
    assert report['replay_schema_version'] == '1.0'
    assert validate_trace(trace) is trace
    assert len(trace['frames']) == 150
    assert all(abs(b['time_s']-a['time_s']-.04) < 1e-10 for a,b in zip(trace['frames'], trace['frames'][1:]))
    assert all(len(frame['visualization_ground_truth']['wind_grid']) == 9 for frame in trace['frames'])
    assert any(frame['rbf_grid'] and frame['anchors'] for frame in trace['frames'])
    assert any(frame['authenticated_edges'] for frame in trace['frames'])
    assert all('wind_grid' not in frame for frame in trace['frames'])
    saved = json.loads((tmp_path / 'report.json').read_text())
    assert saved['simulation']['summary'] == report['simulation']['summary']
    assert validate_trace(saved['replay_trace'])
    bad = copy.deepcopy(trace); bad['frames'][0]['drones'][0]['position_m'][0] = math.nan
    with pytest.raises(ValueError):
        validate_trace(bad)
    for mutate in (
        lambda f: f['authenticated_edges'].append({'sender': 'forged', 'recipient': 'uav-0'}),
        lambda f: f['drones'][0].__setitem__('position_m', ['x', 0, 0]),
        lambda f: f['visualization_ground_truth']['wind_grid'][0].__setitem__('acceleration_m_s2', [0, 0]),
        lambda f: f['hybrid_diagnostics'].__setitem__(0, {'largest': [0, 0, 0]}),
        lambda f: f.__setitem__('rbf_grid', [{'position_m': [0, 0, 0]}]),
    ):
        bad = copy.deepcopy(trace)
        mutate(bad['frames'][0])
        with pytest.raises(ValueError):
            validate_trace(bad)


def test_demo_without_replay(core_library, tmp_path):
    from scripts.run_mvp_demo import run
    report = run(tmp_path, library=core_library, seeds=2, agents=2, steps=110, replay_enabled=False)
    assert 'replay_trace' not in report
    assert 'replay_schema_version' not in report
    assert not (tmp_path / 'replay.html').exists()


def test_anchor_view_redacts_fault_z_and_rejects_bad_index(core_library):
    from core.binding import SpatialRbfFilter
    with SpatialRbfFilter(2, 2, (.1,)*3, masked=True, library=core_library) as filt:
        p = [(0,0,0),(.1,0,0)]
        for t in range(2):
            out = filt.update(p, [(1,2,4), (1,2,999)], [False, True], t)
        anchor = next(filt.anchor(i) for i in range(out.anchors) if filt.anchor(i)['owner'] == 1)
        assert anchor['valid_axis'] == [True, True, False]
        assert anchor['residual_m_s2'] == [1., 2., None]
        with pytest.raises(ValueError):
            filt.anchor(out.anchors)
