from copy import deepcopy
from dataclasses import fields
import importlib
import json
from pathlib import Path
import socket
import time

import pytest

from tracer_mini_node.client import can_bus
from tracer_mini_node.execution.replay import main, replay
from tracer_mini_node.execution.source_time import ClockSegment
from tests.test_execution_feedback import config
from tests.test_execution_observations import IDENTITY

FIXTURE = Path(__file__).parent / 'fixtures/execution_feedback_v2.jsonl'


def events():
    return [json.loads(s) for s in FIXTURE.read_text().splitlines()]


def run(rows, **changes):
    args = dict(config=config(), clock_segments=[], imu_frame='imu', base_rotation=IDENTITY)
    args.update(changes)
    return list(replay(rows, **args))


def config_dict():
    cfg = config()
    values = {f.name: getattr(cfg, f.name) for f in fields(cfg) if f.name != 'sources'}
    values['sources'] = {r: {f.name: getattr(p, f.name) for f in fields(p)} for r, p in cfg.sources.items()}
    return dict(feedback=values, clock_segments=[], imu_frame='imu', base_rotation=IDENTITY)


def test_replay_keeps_relative_times_and_motion():
    out = run(events())
    motion = [s for s in out if 'linear_speed_m_s' in s]
    assert [s['linear_speed_m_s'] for s in motion] == [0., 0., .4, 0.]
    assert [s['execution']['sources']['linear_motion']['source_timestamp']['value_ns'] for s in motion] == [100, 100, 110, 120]
    assert all(s['simulated'] and not s['armed'] and not s['local_reset_ready'] for s in out)
    assert out[-1]['execution']['valid']


def test_capture_loss_survives_decoder():
    rows = events()
    rows[3]['capture_seq'] = 4
    rows[4]['capture_seq'] = 5
    out = run(rows)
    assert any(s['execution']['reason'] == 'capture_loss' for s in out)
    assert not out[-1]['execution']['valid']


def test_clock_jump_invalidates_old_queue():
    rows = events()[:3]
    rows.append(dict(kind='invalidate_mapping', now_ns=101, mapping_id='m1'))
    rows.append(dict(kind='can', now_ns=102, capture_seq=3, can_id=0x221, flags=0, data_hex='0000000000000000',
                     receipt_realtime_ns=1000, mapping_id='m1', latency_bound_ns=0))
    out = run(rows, clock_segments=[ClockSegment('m1', 'boot-test', 900, 1100, -900, -900)])
    assert any(s['execution']['reason'] == 'clock_mapping_invalid' for s in out)
    assert not out[-1]['execution']['valid']


@pytest.mark.parametrize('field', ['action', 'authorization', 'simulated'])
def test_control_fields_and_hardware_mode_rejected(field):
    rows = events()
    rows[0][field] = False
    with pytest.raises(ValueError, match='line 1'):
        run(rows)


def test_import_and_replay_open_no_devices(monkeypatch):
    def forbidden(*args, **kwargs):
        raise AssertionError('device or real clock access')
    with monkeypatch.context() as m:
        m.setattr(socket, 'socket', forbidden)
        m.setattr(can_bus, 'open_can', forbidden)
        m.setattr(can_bus, 'Sender', forbidden)
        for name in ('time', 'time_ns', 'monotonic', 'monotonic_ns', 'sleep'):
            m.setattr(time, name, forbidden)
        importlib.reload(importlib.import_module('tracer_mini_node.execution.replay'))
        out = run(events())
    assert out[-1]['execution']['valid']


def test_cli_jsonl_is_deterministic(tmp_path, capsys):
    cfg = tmp_path / 'config.json'
    cfg.write_text(json.dumps(config_dict()))
    a, b = tmp_path / 'a.jsonl', tmp_path / 'b.jsonl'
    for out in (a, b):
        assert main(['--input', str(FIXTURE), '--output', str(out), '--config', str(cfg)]) == 0
    assert a.read_bytes() == b.read_bytes()
    for line in a.read_text().splitlines():
        json.loads(line, parse_constant=lambda value: pytest.fail(value))
    bad = tmp_path / 'bad.jsonl'
    bad.write_text(FIXTURE.read_text() + '{')
    previous = a.read_bytes()
    assert main(['--input', str(bad), '--output', str(a), '--config', str(cfg)]) != 0
    assert a.read_bytes() == previous
    assert 'line 6' in capsys.readouterr().err


@pytest.mark.parametrize('bad', ['{"kind":"tick","kind":"can","now_ns":100}',
                                '{"kind":"tick","now_ns":NaN}', '{"kind":"tick","now_ns":true}'])
def test_strict_json_rejects_bad_records(tmp_path, bad):
    cfg, data, out = (tmp_path / name for name in ('cfg', 'input', 'output'))
    cfg.write_text(json.dumps(config_dict()))
    data.write_text(bad)
    assert main(['--input', str(data), '--output', str(out), '--config', str(cfg)]) == 2
    assert not out.exists()


def test_cli_rejects_hardware_config(tmp_path):
    cfg = config_dict()
    cfg['feedback']['simulated'] = False
    path = tmp_path / 'config'
    path.write_text(json.dumps(cfg))
    assert main(['--input', str(FIXTURE), '--output', str(tmp_path/'out'), '--config', str(path)]) == 2


def test_capture_duplicate_and_conflict():
    rows = events()[:2]
    duplicate = deepcopy(rows[-1])
    duplicate['now_ns'] = 101
    out = run(rows + [duplicate])
    assert len(out) == 2
    duplicate['data_hex'] = '0190000000000000'
    out = run(rows + [duplicate])
    assert not out[-1]['execution']['valid'] and out[-1]['execution']['reason'] == 'capture_conflict'


def test_malformed_frame_and_imu_invalidate_instead_of_refresh():
    for row in [dict(kind='can', now_ns=121, capture_seq=5, can_id=0x221, flags=0, data_hex='00', source_time=None),
                dict(kind='imu', now_ns=121, payload=dict(events()[2]['payload'], valid=False))]:
        out = run(events() + [row])
        assert not out[-1]['execution']['valid']


def test_old_capture_cannot_overwrite_motion():
    rows = events()
    old = deepcopy(rows[1])
    old['now_ns'] = 121
    old['data_hex'] = '0190000000000000'
    out = run(rows+[old])
    assert out[-1]['linear_speed_m_s'] == 0.
    assert not out[-1]['execution']['valid']


@pytest.mark.parametrize('change', ['flags', 'uncertainty'])
def test_duplicate_capture_cannot_hide_boolean_integer_conflict(change):
    rows = events()[:3]
    duplicate = deepcopy(rows[1])
    duplicate['now_ns'] = 101
    if change == 'flags':
        duplicate['flags'] = False
    else:
        duplicate['source_time']['uncertainty_ns'] = False
    with pytest.raises(ValueError, match='line 4'):
        run(rows + [duplicate])


@pytest.mark.parametrize('nested', ['source_time', 'angular_velocity', 'imu_timestamp'])
def test_nested_unknown_fields_abort_file_with_line_number(tmp_path, capsys, nested):
    rows = events()
    if nested == 'source_time':
        rows[0]['source_time']['action'] = 'arm'
        line = 1
    elif nested == 'angular_velocity':
        rows[2]['payload']['angular_velocity']['authorization'] = 'armed'
        line = 3
    else:
        rows[2]['payload']['source_timestamp']['action'] = 'arm'
        line = 3
    cfg, data, out = (tmp_path / name for name in ('cfg', 'input', 'output'))
    cfg.write_text(json.dumps(config_dict()))
    data.write_text('\n'.join(json.dumps(row) for row in rows))
    out.write_text('previous result')
    assert main(['--input', str(data), '--output', str(out), '--config', str(cfg)]) == 2
    assert out.read_text() == 'previous result'
    assert f'line {line}' in capsys.readouterr().err
