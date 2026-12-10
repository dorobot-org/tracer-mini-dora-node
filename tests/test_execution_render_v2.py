"""Cross-repo: Dora Nav's nav-exec/2 renderer on the Tracer Mini's values, and this driver run from what it renders.

Needs DORA_NAV_ROOT naming a Dora Nav checkout whose /2 renderer takes a differential base and one Mid-360 node as
both the lidar and the IMU (the Tracer Mini plan's T1/T2: feat/nav-tracer-diff-drive-v2 1da2993a or later); skipped
otherwise. The first tests call render_execution_configs, like Dora Nav's own harnesses, on a profile built over Dora
Nav's offline schema (tests/execution_v2/profile_fixture.py: synthetic gate, navcmd, gateway and source-template
values) with the Tracer's own values put in: robot.yaml (identity, kinematics, chassis node, lidar driver) and
robots/agilex_tracer_mini/execution_v2.yaml (everything else the driver and the gate window read).

The last ones need DORA_NAV-private#11 (5b4d81db or later; skipped otherwise): render.py --execution with Dora Nav's
tests/execution_v2/profiles/agilex_tracer_mini.yaml, prepare_graph(..., robot=TRACER_MINI) running this package's
tests/runtime_v2/node.py, and the /1 render of this branch against master's. Dora Nav's Tracer profile carries its own
simulation values (feedback limits, clock, rearm budgets 500/750/1000/1250 ms), not execution_v2.yaml's.
Only files and in-process runs; no dora, no sockets, no CAN."""
import copy
import hashlib
import io
import json
import os
import shutil
import subprocess
import sys
import tarfile
from pathlib import Path

import pytest

from tracer_mini_node.execution.authority import DifferentialLimits
from tracer_mini_node.execution.runtime import ExecutionRuntime

from .test_execution_observations import imu_payload
from .test_execution_runtime import Clock, Transport

yaml = pytest.importorskip("yaml")
ROOT = Path(__file__).resolve().parents[1]
NAV = os.environ.get('DORA_NAV_ROOT')
MS = 1_000_000
ROLES = ('system', 'linear_motion', 'yaw_motion')
ACKERMANN_KEYS = ('wheelbase', 'max_steering_angle', 'track_width', 'max_inner_steer')


def _renders_v2():
    fixture = Path(NAV, 'tests', 'execution_v2', 'profile_fixture.py') if NAV else None
    return fixture is not None and fixture.is_file() and 'def shared_lidar_imu_fixture' in fixture.read_text()


pytestmark = pytest.mark.skipif(not _renders_v2(), reason=(
    'needs DORA_NAV_ROOT: a Dora Nav checkout with the /2 differential and shared Mid-360 render '
    '(feat/nav-tracer-diff-drive-v2 1da2993a or later)'))


@pytest.fixture(scope='module')
def nav():
    """Dora Nav's profile tools, imported from DORA_NAV_ROOT."""
    for path in (Path(NAV, 'tools', 'profile'), Path(NAV, 'tests', 'execution_v2')):
        if str(path) not in sys.path:
            sys.path.insert(0, str(path))
    from profile_lib import layout, render_configs, schema
    import profile_fixture
    return dict(Layout=layout.Layout, render=render_configs.render_execution_configs, load_robot=schema.load_robot,
                ProfileError=schema.ProfileError, fixture=profile_fixture.shared_lidar_imu_fixture)


def sha(x):
    return hashlib.sha256(json.dumps(x, sort_keys=True, separators=(',', ':')).encode()).hexdigest()


def values():
    with open(ROOT / 'robots' / 'agilex_tracer_mini' / 'execution_v2.yaml') as f:
        return yaml.safe_load(f)


def tracer_profile(nav, work, v=None):
    """(profile, robot, drivers, modules) for render_execution_configs: Dora Nav's offline schema with the Tracer's
    values. Every value below that is not the fixture's comes from robot.yaml or execution_v2.yaml, except the two
    transport deadlines, derived from the Tracer's arm budgets (test_transport_deadlines_must_cover_the_arm_budgets)."""
    v = values() if v is None else v
    # The fixture reads its chassis driver from a Hunter checkout; the Tracer's stands in (and is replaced below).
    stand_in = Path(work, 'chassis-stand-in', 'robots', '_drivers')
    stand_in.mkdir(parents=True, exist_ok=True)
    shutil.copy(ROOT / 'robots' / '_drivers' / 'agilex_tracer_v2.yaml', stand_in / 'agilex_hunter_v2.yaml')
    p, _, _, modules = nav['fixture'](str(stand_in.parents[1]))
    layout = nav['Layout'](Path(NAV), ROOT, Path(work, 'workspace'))   # the package's drivers before Dora Nav's
    robot = nav['load_robot'](str(ROOT / 'robots' / 'agilex_tracer_mini' / 'robot.yaml'))
    with open(layout.driver(robot['chassis']['driver'])[0]) as f:
        chassis = yaml.safe_load(f)
    with open(layout.driver(robot['sensors']['lidar']['driver'])[0]) as f:
        lidar = yaml.safe_load(f)             # the Mid-360: one node, both bindings.lidar and bindings.imu
    node, rid, k = robot['chassis']['node_id'], robot['robot_id'], robot['kinematics']
    p['source_templates'][node] = p['source_templates'].pop('chassis')
    p['bindings']['driver'] = node
    p['robot_id'] = p['gate']['binding']['robot_id'] = p['gateway']['robot_id'] = rid
    driver, gate = p['driver'], p['gate']
    authority = driver['authority']
    for key in ACKERMANN_KEYS:
        authority.pop(key)
    authority.update(v['authority'], robot_id=rid)
    driver['feedback']['sources'] = {r: dict(max_age_ns=f['max_age_ns'], max_gap_ns=f['max_gap_ns'],
                                             error_bound=f['error_bound']) for r, f in v['feedback'].items()}
    driver['clock'] = dict(v['clock'])
    driver['imu'] = dict(v['imu'])
    gate.update(max_linear=k['max_linear'], max_reverse=k['max_reverse'], max_angular=k['max_angular'])
    for role, f in v['feedback'].items():       # O8: the gate's stop window reads the same per-role limits
        gate['window']['sources'][role].update(max_age_ns=str(f['max_age_ns']), max_gap_ns=str(f['max_gap_ns']),
                                               error_bound=f['error_bound'])
    p['gateway']['limits'] = dict(linear_speed_m_s=k['max_linear'], angular_speed_rad_s=k['max_angular'])
    budgets = p['rearm_budgets_ns'] = dict(v['rearm_budgets_ns'])
    p['navcmd']['relay_timeout_ns'] = budgets['relay']
    p['gateway']['endpoint']['timeout_s'] = (budgets['provider'] + 100 * MS) / 1e9
    return p, robot, dict(chassis=chassis, lidar=lidar), modules


@pytest.fixture(scope='module')
def rendered(nav, tmp_path_factory):
    p, robot, drivers, modules = tracer_profile(nav, tmp_path_factory.mktemp('render'))
    return nav['render'](p, robot=robot, drivers=drivers, modules=modules)


def test_package_renders_exec_v2(rendered):
    """Dora Nav accepts the Tracer's values and renders them into the driver's config. What Dora Nav checks: the
    driver's limits only tighten robot.yaml's kinematics (max_reverse 0 allowed on a differential base), and every
    role's source belongs to its producer (yaw_motion to the Mid-360 node's IMU source, the second, not its lidar). It
    does not read driver.feedback, driver.clock or imu.rotation (1da2993a): those only pass through unchanged, and
    test_execution_package checks their values."""
    v = values()
    assert rendered['protocol'] == 'nav-exec/2'
    chassis = rendered['files']['chassis.json']['execution']
    authority = chassis['authority']
    assert {k: authority[k] for k in v['authority']} == v['authority'] and authority['robot_id'] == 'tracer'
    assert chassis['feedback']['sources'] == {r: {k: f[k] for k in ('max_age_ns', 'max_gap_ns', 'error_bound')}
                                              for r, f in v['feedback'].items()}
    assert chassis['clock'] == v['clock']
    assert rendered['gateway']['execution']['rearm_budgets_ns'] == v['rearm_budgets_ns']
    assert chassis['source_binding']['node_id'] == 'tracer'
    nodes = rendered['manifest']['nodes']
    for role in ROLES:
        producer = nodes['livox'] if v['feedback'][role]['producer'] == 'imu' else nodes['tracer']
        assert authority['sources'][role]['source_id'] in producer['source_ids']
    assert authority['sources']['yaw_motion']['source_id'] == nodes['livox']['source_ids'][1]   # the IMU, not the lidar


def test_both_stop_windows_take_the_tracer_feedback_limits(rendered):
    """O8. tracer_profile puts execution_v2.yaml's per-role `feedback` limits in both driver.feedback.sources and
    gate.window.sources: Dora Nav accepts them and gives the gateway the gate's window (durations as integers), but it
    does not check that the window and the driver agree (1da2993a), so a /2 profile must copy `feedback` into both.
    The 5 Hz floor of the system role (gap >= 250 ms, age >= 300 ms) is pinned by test_execution_package."""
    v = values()
    for window in (rendered['files']['cmd_gate.json']['execution']['window'],
                   rendered['gateway']['execution']['window']):
        for role in ROLES:
            source, f = window['sources'][role], v['feedback'][role]
            assert (int(source['max_gap_ns']), int(source['max_age_ns']), source['error_bound']) == (
                f['max_gap_ns'], f['max_age_ns'], f['error_bound'])
    assert all(type(s[k]) is int for s in rendered['gateway']['execution']['window']['sources'].values()
               for k in ('max_gap_ns', 'max_age_ns'))


def test_rendered_imu_frames_are_the_mid360_s(rendered):
    """The Mid-360 driver stamps both streams livox_frame and refuses any other. The driver's IMU input reads the
    Tracer's imu.frame, which Dora Nav requires to be the Mid-360 node's frame
    (test_dora_nav_refuses_another_imu_frame).
    The estimators' imu and pointcloud_execution input frames come from Dora Nav's offline fixture, which Dora Nav
    checks the same way (its test_consumer_input_frames_match_their_producers)."""
    v = values()
    frame = rendered['manifest']['nodes']['livox']['frame']
    assert frame == 'livox_frame' == v['imu']['frame']
    assert rendered['files']['chassis.json']['execution']['imu'] == dict(frame=frame, rotation=v['imu']['rotation'])
    for consumer in ('super_lio', 'hdl'):
        frames = rendered['files']['source.' + consumer + '.json']['input_frames']
        assert (frames['imu'], frames['pointcloud_execution']) == (frame, frame)


def test_dora_nav_refuses_another_imu_frame(nav, tmp_path):
    v = values()
    v['imu']['frame'] = 'imu'
    p, robot, drivers, modules = tracer_profile(nav, tmp_path, v)
    with pytest.raises(nav['ProfileError'], match='driver IMU frame'):
        nav['render'](p, robot=robot, drivers=drivers, modules=modules)


@pytest.mark.parametrize('deadline', ['relay', 'provider'])
def test_transport_deadlines_must_cover_the_arm_budgets(nav, tmp_path, deadline):
    """The Tracer confirms CAN mode on its next 0x211 (5 Hz), so its arm budgets run to 360 ms: Dora Nav then needs
    navcmd.relay_timeout_ns >= the relay budget and a gateway endpoint timeout above the provider budget."""
    p, robot, drivers, modules = tracer_profile(nav, tmp_path)
    budgets = p['rearm_budgets_ns']
    if deadline == 'relay':
        p['navcmd']['relay_timeout_ns'] = budgets['relay'] - 1
    else:
        p['gateway']['endpoint']['timeout_s'] = budgets['provider'] / 1e9
    with pytest.raises(nav['ProfileError'], match='transport deadline hierarchy'):
        nav['render'](p, robot=robot, drivers=drivers, modules=modules)


def forbid_hardware(monkeypatch):
    import socket
    from tracer_mini_node.client import can_bus

    def forbidden(*a, **kw):
        raise AssertionError('hardware opened')
    monkeypatch.setattr(socket, 'socket', forbidden)
    monkeypatch.setattr(can_bus, 'open_can', forbidden)


def activated(rendered, monkeypatch):
    """This driver's runtime from the rendered chassis.json's `execution` (what chassis_node.main hands run_node),
    through the rendered manifest's source binding (the backend's instance is the graph identity, one instance per
    node) and bound disarmed. Returns the runtime, its clock and what it emitted."""
    forbid_hardware(monkeypatch)
    config = json.loads(json.dumps(rendered['files']['chassis.json']))['execution']   # as read from the file
    clock, out = Clock(), []
    r = ExecutionRuntime(config, clock, Transport(), lambda port, value: out.append((port, copy.deepcopy(value))))
    manifest = config['source_binding']['manifest']
    graph = 'nav-graph'
    instance = {node: r.driver_instance if node == 'tracer' else graph if node == 'navcmd' else node + '-1'
                for node in manifest['nodes']}
    roster = {source: instance[node] for node, n in manifest['nodes'].items() for source in n['source_ids']}
    base = dict(protocol='source.binding/v1', graph_id=graph, boot_id=Clock.boot_id,
                manifest_sha256=rendered['manifest_sha256'], challenge_id='challenge')
    r.on_event('source_control', dict(base, kind='challenge', deadline_ns='1000'))
    r.on_event('source_control', dict(base, kind='install', roster=roster, roster_sha256=sha(roster)))
    r.on_event('source_control', dict(base, kind='activate', roster_sha256=sha(roster)))
    assert r.ready
    nonce = r.authority.discovery(0)['bind_nonce']
    r.on_event('arm', dict(v=2, kind='bind_disarmed', binding=r.expected_binding, simulated=True, operation_id='bind',
                           bind_nonce=nonce, valid_until_ns='100'))
    assert out[-1] == ('state', dict(out[-1][1], kind='bound'))
    out.clear()
    return r, clock, out


def test_rendered_chassis_config_runs_this_driver(rendered, monkeypatch):
    """The rendered config activates this driver (its digests of the manifest and of its own source config agree with
    Dora Nav's, or the binding aborts) with the Tracer's limits and the Mid-360's IMU source on yaw_motion."""
    r, _, _ = activated(rendered, monkeypatch)
    assert r.authority.limits == DifferentialLimits(max_v=.2, max_reverse=0., max_angular=.6, min_battery_v=22.)
    assert r.authority.config['feedback_max_age_ns'] == 300 * MS
    assert r.authority.config['sources']['yaw_motion'] == dict(source_id='livox_imu', source_instance='livox-1')


@pytest.mark.parametrize('sample,reason', [
    (dict(), None),                                # the Mid-360's IMU source, in its frame: yaw_motion is measured
    (dict(frame='imu'), 'invalid_imu'),            # any other frame is refused
    (dict(source_id='livox'), 'source_binding_mismatch'),   # the lidar's source ID is not the IMU's
])
def test_rendered_chassis_config_takes_the_mid360_imu(rendered, monkeypatch, sample, reason):
    """Through the runtime's feedback_imu port: the rendered imu.frame (livox_frame) and yaw_motion's source decide
    which IMU samples count."""
    r, clock, out = activated(rendered, monkeypatch)
    clock.now = 200
    payload = imu_payload(**dict(dict(source_id='livox_imu', source_instance='livox-1', frame='livox_frame', seq='1',
                                      source_timestamp=dict(clock_domain='boot', value_ns='150', uncertainty_ns='0')),
                                 **sample))
    r.on_event('feedback_imu', json.dumps(payload))
    [(port, feedback)] = out
    yaw = feedback['sources']['yaw_motion']
    assert port == 'state' and feedback['kind'] == 'feedback' and yaw['source_id'] == 'livox_imu'
    if reason is None:
        assert (yaw['valid'], yaw['seq'], yaw['values']['yaw_rad_s']) == (True, '1', 3.0)
    else:
        assert (feedback['reason'], yaw['valid']) == (reason, False)


# Against DORA_NAV-private#11 (5b4d81db): render.py --execution, the graph of prepare_graph(..., robot=TRACER_MINI)
# running this package's tests/runtime_v2/node.py, and the /1 render of this branch against master's.

PROFILE = Path('tests', 'execution_v2', 'profiles', 'agilex_tracer_mini.yaml')
TRACER_FIXTURE = Path('tests', 'runtime_v2', 'fixtures', 'tracer-mini-v1.json')
SITE = 'tracer_garage_20261121'
MASTER = 'a118bd3'       # master as merged into this branch (the PR's base): the /1 render must not change


def _has_n2b():
    if not NAV:
        return False
    n = Path(NAV)
    graph, render = n / 'tests' / 'runtime_v2' / 'graph.py', n / 'tools' / 'profile' / 'render.py'
    return (graph.is_file() and 'TRACER_MINI' in graph.read_text() and render.is_file()
            and '--execution' in render.read_text() and (n / PROFILE).is_file() and (n / TRACER_FIXTURE).is_file())


n2b = pytest.mark.skipif(not _has_n2b(), reason=(
    'needs DORA_NAV_ROOT at DORA_NAV-private#11 (5b4d81db or later): prepare_graph(..., robot=TRACER_MINI), '
    'render.py --execution and tests/execution_v2/profiles/agilex_tracer_mini.yaml'))


def clean_env():
    """The renderer's and the graph's process environment: no PYTHONPATH, and none of render.py's declared variables
    (NAV_VIZ_CMD_GOAL_ENABLED), so both renders read the same inputs."""
    return {k: v for k, v in os.environ.items() if k != 'PYTHONPATH' and not k.startswith('NAV_')}


def render_cli(package, workspace, *extra):
    return subprocess.run([sys.executable, str(Path(NAV, 'tools', 'profile', 'render.py')), '--robot', 'agilex_tracer_mini',
                           '--site', SITE, '--package', str(package), '--workspace', str(workspace), *extra],
                          capture_output=True, text=True, timeout=300, env=clean_env())


def files_under(directory):
    return {p.relative_to(directory): p.read_bytes() for p in sorted(Path(directory).rglob('*')) if p.is_file()}


@n2b
def test_render_cli_execution_writes_its_own_app_beside_the_v1_render(tmp_path, monkeypatch):
    """render.py --execution with Dora Nav's Tracer profile: exit 0 and only apps/tracer-execution/ (its dataflow and
    gen/), no bringup.env, the /1 render of the same workspace untouched; its chassis.json is a simulated /2 config with
    the Tracer's identity, limits and Mid-360 IMU, and it activates this driver."""
    ws = tmp_path / 'ws'
    v1 = render_cli(ROOT, ws)
    assert v1.returncode == 0, v1.stderr
    before = files_under(ws)
    run = render_cli(ROOT, ws, '--execution', str(Path(NAV, PROFILE)))
    assert run.returncode == 0, run.stderr
    after = files_under(ws)
    assert {f: after[f] for f in before} == before, 'the /2 render changed the /1 app'
    app = Path('apps', 'tracer-execution')
    new = sorted(set(after) - set(before))
    assert new and all(f.parts[:2] == app.parts for f in new)
    assert not [f for f in new if f.name == 'bringup.env']
    assert app / 'tracer-nav-execution.gen.yml' in new
    gen = {f.name: json.loads(after[f]) for f in new if f.parent == app / 'gen' and f.suffix == '.json'}
    assert gen['nav_execution.json']['protocol'] == 'nav-exec/2'
    chassis = gen['chassis.json']['execution']
    authority = chassis['authority']
    assert (authority['simulated'], authority['confirmation'], authority['robot_id']) == (True, 'simulated_test', 'tracer')
    assert {k: authority[k] for k in ('max_v', 'max_reverse', 'max_angular', 'min_battery_v')} == dict(
        max_v=.2, max_reverse=0., max_angular=.6, min_battery_v=22.)
    assert authority['sources']['yaw_motion']['source_id'] == 'livox_imu' and chassis['imu']['frame'] == 'livox_frame'
    assert gen['source_manifest.json'] == chassis['source_binding']['manifest']
    flow = yaml.safe_load(after[app / 'tracer-nav-execution.gen.yml'])
    (node,) = [n for n in flow['nodes'] if n['id'] == 'tracer']
    assert (node['path'], node['args']) == (str(ROOT / 'nodes' / 'chassis.py'), 'gen/chassis.json')
    r, _, _ = activated(dict(files={'chassis.json': gen['chassis.json']},
                             manifest_sha256=sha(chassis['source_binding']['manifest'])), monkeypatch)
    assert r.authority.limits == DifferentialLimits(max_v=.2, max_reverse=0., max_angular=.6, min_battery_v=22.)


def prepare(tmp_path, case):
    """Dora Nav's graph of the Tracer for route `case`, prepared by Dora Nav in a process of its own."""
    hunter = os.environ.get('DORA_HUNTER_ROOT')
    run = subprocess.run([sys.executable, '-I', str(ROOT / 'tests' / 'runtime_v2' / 'prepare_dora_nav.py'), NAV, str(ROOT),
                          str(tmp_path), case, *([hunter] if hunter else [])],
                         cwd=tmp_path, capture_output=True, text=True, timeout=300, env=clean_env())
    assert run.returncode == 0, run.stderr[-4000:]
    return Path(json.loads(run.stdout.splitlines()[-1])['graph'])


@n2b
@pytest.mark.parametrize('case,trigger', [('straight', None), ('curve', None), ('final_heading', None),
                                          ('straight', 'drop_fence'), ('straight', 'drop_ack')])
def test_dora_nav_graph_runs_this_chassis_node(tmp_path, monkeypatch, case, trigger):
    """prepare_graph(..., robot=TRACER_MINI) with this package as tracer_root prepares cleanly, and the
    gen/chassis-wrapper.json and gen/chassis-faults.json it writes run tests/runtime_v2/node.py end to end (in process,
    NavDouble as the rest of the graph, the package's real numpy/pyarrow output path): from the fixture's start to the
    route's goal and heading, then retire, stop evidence and revoke, with a trace Dora Nav's evidence accepts. The
    driver faults go through the wrapper's fault_trigger as Dora Nav's runner writes it: mid-task, after the startup
    revoke, just before the retire."""
    from .runtime_v2.nav_double import NavDouble, check_trace, check_truth, wrap
    from .runtime_v2.node import run_fixture
    graph = prepare(tmp_path, case)
    forbid_hardware(monkeypatch)
    gen = graph / 'gen'
    prepared = json.loads((graph / 'prepared.json').read_text())
    assert prepared['robot'] == 'agilex_tracer_mini'
    flow = yaml.safe_load((graph / 'dataflow.yaml').read_text())
    (node,) = [n for n in flow['nodes'] if n['id'] == 'chassis']
    assert node['args'] == '-m tests.runtime_v2.node --config %s --faults %s' % (gen / 'chassis-wrapper.json',
                                                                              gen / 'chassis-faults.json')
    assert node['env']['PYTHONPATH'] == str(ROOT)
    cfg = json.loads((gen / 'chassis-wrapper.json').read_text())
    assert json.loads((gen / 'chassis-faults.json').read_text()) == {}
    fixture = json.loads(Path(NAV, TRACER_FIXTURE).read_text())
    plant, goal = cfg['plant'], fixture['routes'][case]
    assert plant['kinematics'] == 'differential' and [plant['pose'][k] for k in ('x', 'y', 'yaw')] == fixture['start']
    assert ('heading_disturbance' in plant) == (case == 'final_heading')
    clock = Clock()
    nav = NavDouble(cfg['execution'], clock, goal=goal, trigger=trigger and (cfg['fault_trigger'], trigger))
    assert run_fixture(gen / 'chassis-wrapper.json', gen / 'chassis-faults.json', node_factory=lambda: nav,
                       clock=clock) == 0
    trace = [json.loads(line) for line in Path(cfg['trace_path']).read_text().splitlines()]
    check_trace(trace)
    check_truth(nav.truth, plant['run_id'])
    assert nav.phase == 'done' and nav.evidence_at is not None and nav.distance_to_goal() < .05
    assert abs(wrap(nav.truth[-1]['pose']['yaw'] - goal[2])) <= fixture['controller']['final_heading_yaw_tolerance']
    assert len([e for e in trace if e['kind'] == 'plant_disturbance']) == (case == 'final_heading')
    (transition,) = [e for e in trace if e['kind'] == 'authority_transition']
    assert (transition['previous'], transition['current'], transition['reason']) == ('armed', 'disarmed', 'revoke')
    dropped = [json.loads(bytes.fromhex(e['wire_hex'])) for e in trace if e['kind'] == 'intentional_drop']
    assert [m['kind'] for m in dropped] == dict([(None, []), ('drop_fence', ['retire']), ('drop_ack', ['feedback'])])[trigger]
    if trigger == 'drop_fence':
        assert dropped[0]['request']['operation_id'] == nav.retire_operation
    if trigger == 'drop_ack':
        assert dropped[0]['authorization']['last_fence']['request']['operation_id'] == nav.retire_operation


def package_tree(commit, directory):
    """This package as of commit (None: the working tree, tracked and untracked files git does not ignore)."""
    directory.mkdir()
    if commit:
        archive = subprocess.run(['git', '-C', str(ROOT), 'archive', '--format=tar', commit], capture_output=True,
                                 timeout=120, check=True)
        with tarfile.open(fileobj=io.BytesIO(archive.stdout)) as tar:
            tar.extractall(directory, filter='data')
        return directory
    listed = subprocess.run(['git', '-C', str(ROOT), 'ls-files', '-z', '--cached', '--others', '--exclude-standard'],
                            capture_output=True, timeout=120, check=True).stdout.decode().split('\0')
    for name in filter(None, listed):
        source = ROOT / name
        if source.is_file():
            (directory / name).parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source, directory / name)
    return directory


@n2b
def test_the_v1_render_is_byte_identical_to_master(tmp_path):
    """The /1 render of this branch (working tree) equals master's (a118bd3) file by file, all 16 files. Both trees
    are rendered from the same path (each renamed to it in turn), since the render writes the package's path into
    bridge.json and the dataflow and hashes it into the render id."""
    if subprocess.run(['git', '-C', str(ROOT), 'cat-file', '-e', MASTER + '^{commit}'], capture_output=True).returncode:
        pytest.skip('master %s is not in this clone' % MASTER)
    renders = {}
    for label, commit in (('master', MASTER), ('branch', None)):
        tree = package_tree(commit, tmp_path / ('tree-' + label))
        package = tmp_path / 'package'
        tree.rename(package)
        try:
            run = render_cli(package, tmp_path / ('ws-' + label))
        finally:
            package.rename(tree)
        assert run.returncode == 0, run.stderr
        renders[label] = files_under(tmp_path / ('ws-' + label))
    master, branch = renders['master'], renders['branch']
    assert len(master) == 16 and all(f.parts[:2] == ('apps', 'tracer') for f in master)
    assert sorted(branch) == sorted(master)
    assert [f for f in master if branch[f] != master[f]] == []
