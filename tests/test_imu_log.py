import csv
import json
import math
import subprocess
import sys

import pytest

from scripts.run_mvp_demo import run
from sim.math3d import unrotate
from telemetry.imu_log import (
    GRAVITY,
    RAW_FIELDS,
    UNITS,
    QualityError,
    convert,
    replay_core,
)
from telemetry.synthetic_imu import generate


def raw_row(session="flight-a", timestamp=0.0, q=(1., 0., 0., 0.), accel=(0., 0., GRAVITY)):
    values = (timestamp, *accel, 0.1, 0.2, 0.3, *q, 1., 2., 3., 0.2, 0.3, 0.4, 0.5)
    return {"session_id": session, **UNITS, **dict(zip(RAW_FIELDS[len(UNITS)+1:], values))}


def write_log(path, rows, fields=RAW_FIELDS):
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def test_transform_gravity_rotation_and_interleaved_sessions(tmp_path):
    q = (math.sqrt(.5), math.sqrt(.5), 0., 0.)
    body = unrotate(q, (1., 2., GRAVITY + 3.))
    log = tmp_path / "raw.csv"
    write_log(log, [raw_row('a', 0., q, body), raw_row('b', 5.),
                    raw_row('a', .02, q, body), raw_row('b', 5.02)])
    sessions, quality = convert(log)
    assert quality['accepted'] and quality['sessions'] == {'a': 2, 'b': 2}
    assert sessions['a'][0].accel_world == pytest.approx((1, 2, 3))
    assert sessions['a'][0].velocity_world == (1., 2., 3.)
    assert sessions['a'][0].gyro_body == (.1, .2, .3)
    assert sessions['b'][0].accel_world == pytest.approx((0, 0, 0))
    assert quality['session_details']['a']['max_interval_s'] == pytest.approx(.02)


@pytest.mark.parametrize('bad,kind', [
    ({'timestamp_s': 0}, 'timestamp_order'), ({'timestamp_s': -1}, 'timestamp_order'),
    ({'timestamp_s': 1.1}, 'gap'), ({'timestamp_s': .00001}, 'gap'),
    ({'accel_unit': 'g'}, 'units_or_frames'), ({'body_frame': 'FRD'}, 'units_or_frames'),
    ({'quaternion_frame': 'world_to_body_wxyz'}, 'units_or_frames'),
    ({'quat_w': 2}, 'value'), ({'gyro_body_x': 'nan'}, 'value'), ({'motor_1': 2}, 'value'),
    ({'session_id': 'invalid id'}, 'session'),
])
def test_bad_data_rejected_with_report(tmp_path, bad, kind):
    path = tmp_path / 'raw.csv'
    row = raw_row(timestamp=.02)
    row.update(bad)
    write_log(path, [raw_row(), row])
    with pytest.raises(QualityError) as error:
        convert(path)
    assert not error.value.report['accepted']
    assert error.value.report['errors_by_kind'][kind] >= 1


def test_missing_and_duplicate_header_rejected(tmp_path):
    path = tmp_path / 'raw.csv'
    path.write_text('session_id,session_id\na,a\n')
    with pytest.raises(QualityError) as error:
        convert(path)
    assert error.value.report['errors_by_kind']['header'] == 1


def test_cli_quality_on_invalid_and_input_is_untouched(tmp_path):
    path, out, quality = (tmp_path / n for n in ('raw.csv', 'out.csv', 'quality.json'))
    write_log(path, [raw_row(), raw_row(timestamp=3)])
    original = path.read_bytes()
    result = subprocess.run([sys.executable, '-m', 'telemetry.imu_log', str(path), str(out),
                             '--quality', str(quality)], capture_output=True, check=False, text=True)
    assert result.returncode != 0 and not out.exists()
    assert json.loads(quality.read_text())['errors_by_kind']['gap'] == 1
    assert path.read_bytes() == original
    result = subprocess.run([sys.executable, '-m', 'telemetry.imu_log', str(path), str(path),
                             '--quality', str(quality)], capture_output=True, check=False)
    assert result.returncode != 0 and path.read_bytes() == original


def test_synthetic_core_replay_and_session_isolation(tmp_path, core_library):
    raw = tmp_path / 'synthetic.csv'
    metrics = generate(raw, seeds=[0, 1], library=core_library, agents=2, steps=120)
    sessions, quality = convert(raw)
    assert quality['rows_read'] == 240 and quality['accepted']
    report = replay_core(sessions, library=core_library, train_ids=['flight-0'], holdout_ids=['flight-1'])
    for name, session in report.items():
        assert session['initialized'] == 1 and session['updated'] == 119 and session['invalid'] == 0
        assert session['final_local_latent'] == pytest.approx(metrics[name].final_core_latents[0], abs=1e-6)
    with pytest.raises(ValueError):
        replay_core(sessions, library=core_library, train_ids=['flight-0'], holdout_ids=['flight-0', 'flight-1'])
    with pytest.raises(ValueError):
        replay_core(sessions, library=core_library, train_ids=['flight-0'], holdout_ids=['other'])
    other = tmp_path / 'again.csv'
    assert generate(other, seeds=[0, 1], library=core_library, agents=2, steps=120) == metrics
    assert other.read_bytes() == raw.read_bytes()


def test_demo_end_to_end(tmp_path, core_library):
    report = run(tmp_path, library=core_library, seeds=2, agents=2, steps=120)
    assert report['telemetry']['quality']['rows_read'] == 240
    assert set(report['telemetry']['train_sessions']).isdisjoint(report['telemetry']['holdout_sessions'])
    assert report['simulation']['runs'][0]['hive']['messages_accepted'] > 0
    for name in ('synthetic_imu.csv', 'world_telemetry.csv', 'report.json', 'report.md'):
        assert (tmp_path / name).exists()
    assert json.loads((tmp_path / 'report.json').read_text())['telemetry']['quality']['accepted']
    assert 'baseline' in (tmp_path / 'report.md').read_text()


def test_output_vertical_names_do_not_mislabel_commands(tmp_path):
    from telemetry.imu_log import write_converted
    raw, output = tmp_path / 'raw.csv', tmp_path / 'world.csv'
    write_log(raw, [raw_row(), raw_row(timestamp=.02)])
    sessions, _ = convert(raw)
    write_converted(output, sessions)
    with output.open(newline='') as f:
        row = next(csv.DictReader(f))
    assert float(row['accel_z_m_s2']) == pytest.approx(0.)
    assert float(row['velocity_z_m_s']) == 3.
    assert 'motor_cmd_0' in row and 'motor_0' not in row


def test_session_holdout_core_is_independent_of_train_session(tmp_path, core_library):
    path = tmp_path / 'two.csv'
    rows = [raw_row('a', 0), raw_row('a', .02), raw_row('b', 0), raw_row('b', .02)]
    write_log(path, rows)
    sessions, _ = convert(path)
    first = replay_core(sessions, library=core_library, train_ids=['a'], holdout_ids=['b'])
    # Changing the other session's measured signal must not affect holdout state.
    rows[1]['gyro_body_x'] = 0.8
    write_log(path, rows)
    changed, _ = convert(path)
    second = replay_core(changed, library=core_library, train_ids=['a'], holdout_ids=['b'])
    assert first['b'] == second['b']
    assert first['a']['final_local_latent'] != second['a']['final_local_latent']


def test_custom_gap_and_successful_conversion_cli(tmp_path):
    path, out, quality = (tmp_path / n for n in ('raw.csv', 'world.csv', 'quality.json'))
    write_log(path, [raw_row(timestamp=0), raw_row(timestamp=.2)])
    result = subprocess.run([sys.executable, '-m', 'telemetry.imu_log', str(path), str(out),
                             '--quality', str(quality), '--max-gap', '.1'], capture_output=True, check=False)
    assert result.returncode != 0 and json.loads(quality.read_text())['errors_by_kind']['gap'] == 1
    result = subprocess.run([sys.executable, '-m', 'telemetry.imu_log', str(path), str(out),
                             '--quality', str(quality), '--max-gap', '.2'], capture_output=True, check=False)
    assert result.returncode == 0 and out.exists() and json.loads(quality.read_text())['accepted']
