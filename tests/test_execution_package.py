"""The package's nav-exec/2 declaration and its Tracer Mini /2 values (robots/agilex_tracer_mini/execution_v2.yaml),
checked offline against this driver. test_execution_render_v2.py renders them with Dora Nav's /2 renderer;
test_legacy_profile_still_renders runs Dora Nav's render.py (/1) when DORA_NAV_ROOT names a checkout."""
import json
import math
import os
import subprocess
import sys

import pytest

from tracer_mini_node.execution.runtime import ExecutionRuntime

from tracer_mini_node.execution.authority import DifferentialLimits

from .test_execution_runtime import Clock, Transport, activate, config as runtime_config

yaml = pytest.importorskip("yaml")
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MS = 1_000_000
ROLES = {'system', 'linear_motion', 'yaw_motion'}


def load(*rel):
    with open(os.path.join(ROOT, *rel)) as f:
        return yaml.safe_load(f)


def overlay():
    return load('robots', 'agilex_tracer_mini', 'execution_v2.yaml')


def test_driver_declares_nav_exec_2():
    d = load('robots', '_drivers', 'agilex_tracer_v2.yaml')
    assert d['execution'] == dict(
        protocol='nav-exec/2',
        capabilities=['execution.feedback/2', 'execution.arm_ack/2', 'execution.command_fence/2', 'execution.mode/1'],
        feedback_roles=['system', 'linear_motion', 'yaw_motion'],
        inputs=dict(cmd_vel='chassis.execution_command/v2', arm='chassis.execution_arm/v2',
                    feedback_imu='sensor.execution_imu/v1', source_control='source.binding/v1'),
        outputs=dict(state='chassis.execution_state/v2', source_reply='source.binding/v1'))


def test_manifest_requires_the_execution_overlay_versions():
    m = load('dora_nav_package.yaml')['requires']
    assert m['driver_description'] == '>=1.2,<2'   # the optional `execution` declaration
    assert m['chassis_contract'] == '>=1.3,<2'     # the /2 chassis port types


def test_overlay_thresholds_are_the_replay_s():
    """Offline replay of four Tracer Mini candumps (2026-12-08): 0x211 at 5 Hz, 0x221 at 50 Hz, yaw from the IMU."""
    o = overlay()
    assert o['protocol'] == 'nav-exec/2' and o['simulation'] is True
    f = o['feedback']
    assert set(f) == ROLES
    assert (f['system']['producer'], f['system']['max_gap_ns'], f['system']['max_age_ns']) == ('chassis', 250 * MS, 300 * MS)
    assert (f['linear_motion']['producer'], f['linear_motion']['max_gap_ns'], f['linear_motion']['max_age_ns']) == (
        'chassis', 55 * MS, 100 * MS)
    assert f['yaw_motion']['producer'] == 'imu'
    assert all(f[r]['error_bound'] == 0.0 for r in ROLES)
    assert o['authority']['feedback_max_age_ns'] == 300 * MS
    assert o['clock']['latency_bound_ns'] <= 5 * MS
    b = o['rearm_budgets_ns']
    assert b['driver'] >= 300 * MS and b['driver'] < b['gate'] < b['relay'] < b['provider']


def test_overlay_limits_are_the_profile_s():
    k = load('robots', 'agilex_tracer_mini', 'robot.yaml')['kinematics']
    with open(os.path.join(ROOT, 'tracer_mini_node', 'config', 'agilex_tracer_v2_default.json')) as f:
        default = json.load(f)
    a = overlay()['authority']
    assert (a['max_v'], a['max_angular'], a['max_reverse']) == (k['max_linear'], k['max_angular'], k.get('max_reverse', 0.0))
    assert a['min_battery_v'] == default['min_battery_v']
    assert not {'wheelbase', 'max_steering_angle', 'track_width', 'max_inner_steer'} & set(a)


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def test_overlay_imu_rotation_is_the_mount_s():
    """yaw_motion is the Mid-360 IMU's rate about base_link z: base <- lidar mount <- imu_in_lidar."""
    lidar = load('robots', 'agilex_tracer_mini', 'robot.yaml')['sensors']['lidar']
    expected = matmul(rpy_matrix(*lidar['mount']['rpy']), rpy_matrix(*lidar['imu_in_lidar']['rpy']))
    got = overlay()['imu']['rotation']
    assert all(abs(got[i][j] - expected[i][j]) < 1e-12 for i in range(3) for j in range(3))


def driver_config():
    """The runtime test's config with the overlay's driver values in place."""
    o, c = overlay(), runtime_config()
    c['authority'].update({k: v for k, v in o['authority'].items()})
    c['feedback']['sources'] = {r: dict(max_age_ns=v['max_age_ns'], max_gap_ns=v['max_gap_ns'], error_bound=v['error_bound'])
                                for r, v in o['feedback'].items()}
    c['clock'] = dict(o['clock'])
    c['imu'] = dict(frame=o['imu']['frame'], rotation=o['imu']['rotation'])
    return c


def test_overlay_builds_a_simulated_driver(monkeypatch):
    import socket
    from tracer_mini_node.client import can_bus

    def forbidden(*a, **kw):
        raise AssertionError('hardware opened')
    monkeypatch.setattr(socket, 'socket', forbidden)
    monkeypatch.setattr(can_bus, 'open_can', forbidden)
    r = ExecutionRuntime(driver_config(), Clock(), Transport(), lambda port, value: None)
    activate(r)     # the authority and the feedback collector are built here, from the overlay's values
    assert r.authority.limits == DifferentialLimits(max_v=.2, max_reverse=0., max_angular=.6, min_battery_v=22.)
    assert r.authority.config['feedback_max_age_ns'] == 300 * MS


@pytest.mark.skipif(not os.environ.get('DORA_NAV_ROOT'), reason='needs a Dora Nav checkout (DORA_NAV_ROOT)')
def test_legacy_profile_still_renders(tmp_path):
    """The /1 render is unchanged by the declaration (Dora Nav validates `execution`) and never selects /2."""
    render = os.path.join(os.environ['DORA_NAV_ROOT'], 'tools', 'profile', 'render.py')
    run = subprocess.run([sys.executable, render, '--robot', 'agilex_tracer_mini', '--site', 'tracer_garage_20261121',
                          '--package', ROOT, '--workspace', str(tmp_path)], capture_output=True, text=True, timeout=120)
    assert run.returncode == 0, run.stderr[-2000:]
    with open(tmp_path / 'apps' / 'tracer' / 'gen' / 'chassis.json') as f:
        chassis = json.load(f)
    assert 'execution' not in chassis and chassis['port'] == 'can_usb'
