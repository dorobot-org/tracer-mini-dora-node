import copy
import json
import hashlib
import struct
import pytest
from tracer_mini_node.execution.runtime import ExecutionRuntime
from tracer_mini_node.execution.socketcan_time import ReceivedFrame
from tracer_mini_node.client import agilex_v2 as ag
from .test_execution_authority import config as authority_config

class Clock:
    boot_id='boot'
    now=0
    def monotonic_ns(self):return self.now

class Transport:
    def __init__(self):self.frames=[];self.sent=[];self.closed=False
    def recv(self):frames,self.frames=self.frames,[];return frames
    def send(self,frame):self.sent.append(frame)
    def close(self):self.closed=True

def digest(x):return hashlib.sha256(json.dumps(x,sort_keys=True,separators=(',',':')).encode()).hexdigest()

def config(confirmation='simulated_test'):
    local=dict(source_id='chassis',frame='base_link',config_revision='test',simulated=True)
    nodes={name:dict(reply_port='reply_'+name,source_ids=aliases,frame='base_link',config_revision='test',config_sha256=digest(local)) for name,aliases in [('driver',['chassis','system','linear_motion']),('nav',['nav']),('gate',['gate']),('imu',['yaw_motion'])]}
    manifest=dict(v=1,simulated=True,timeout_ns='1000',nodes=nodes,edges=[])
    a=authority_config(confirmation=confirmation)
    # Runtime replaces only declared source instances after activation.
    for role in a['sources']:a['sources'][role]['source_instance']=None
    a.pop('boot_id')
    return dict(authority=a,source_binding=dict(manifest=manifest,node_id='driver',config=local,backend_source='nav',gate_source='gate'),
        feedback=dict(queue_capacity=16,source_id='chassis',sources={r:dict(max_age_ns=100,max_gap_ns=30,error_bound=0.) for r in a['sources']}),
        clock=dict(latency_bound_ns=0,max_bracket_ns=10,max_segments=8),imu=dict(frame='imu',rotation=[[1,0,0],[0,1,0],[0,0,1]]),max_frames_per_tick=32)

def runtime(monkeypatch,confirmation='simulated_test'):
    import socket
    from tracer_mini_node.client import can_bus
    def forbidden(*a,**kw):raise AssertionError('hardware opened')
    monkeypatch.setattr(socket,'socket',forbidden);monkeypatch.setattr(can_bus,'open_can',forbidden)
    clock=Clock();transport=Transport();out=[]
    r=ExecutionRuntime(config(confirmation),clock,transport,lambda port,value:out.append((port,copy.deepcopy(value))))
    return r,clock,transport,out

def activate(r):
    cfg=r.config['source_binding'];roster=dict(chassis=r.driver_instance,system=r.driver_instance,linear_motion=r.driver_instance,nav='nav',gate='gate',yaw_motion='imu')
    base=dict(protocol='source.binding/v1',graph_id='nav',boot_id='boot',manifest_sha256=digest(cfg['manifest']),challenge_id='challenge')
    r.on_event('source_control',dict(base,kind='challenge',deadline_ns='1000'))
    r.on_event('source_control',dict(base,kind='install',roster=roster,roster_sha256=digest(roster)))
    r.on_event('source_control',dict(base,kind='activate',roster_sha256=digest(roster)))
    assert r.ready
    b=dict(robot_id='r',resource='base',boot_id='boot',backend_instance='nav',gate_instance='gate',driver_instance=r.driver_instance,graph_id='nav')
    d=r.authority.discovery(0)
    r.on_event('arm',dict(v=2,kind='bind_disarmed',binding=b,simulated=True,operation_id='bind',bind_nonce=d['bind_nonce'],valid_until_ns='100'))
    return b

def message(b,kind,**kw):return dict(v=2,kind=kind,binding=b,simulated=True,**kw)

def feed(r,clock,transport,t,seq,mode=0):
    clock.now=t
    # Virtual kernel timestamp mapping, not receive/poll time.
    r.mapper.observe_bracket(t-1,1000+t-1,t-1)
    segment=r.mapper.observe_bracket(t,1000+t,t)
    transport.frames=[ReceivedFrame(0x211,ag.encode_system_state(0,mode,24.,0,0),1000+t,segment),ReceivedFrame(0x221,bytes(8),1000+t,segment)]
    r.tick()
    r.on_event('feedback_imu',dict(source_id='yaw_motion',source_instance='imu',seq=str(seq),source_timestamp=dict(clock_domain='boot',value_ns=str(t),uncertainty_ns='0'),simulated=True,valid=True,frame='imu',angular_velocity_unit='rad/s',angular_velocity=dict(x=0.,y=0.,z=0.)))

def setup(r,clock,transport):
    b=activate(r);clock.now=1
    request=dict(binding=b,simulated=True,kind='revoke',operation_id='stop',control_epoch='1',stop_revision='0')
    r.on_event('cmd_vel',message(b,'revoke',request=request,fence_seq='1'))
    r.on_event('cmd_vel',message(b,'health',sequence='1',issued_at_ns='1',valid_until_ns='190'))
    feed(r,clock,transport,5,1)
    return b

def prepare(r,clock,b):
    clock.now=10
    a=dict(binding=b,simulated=True,attempt_id='arm',expected_epoch='1',new_epoch='2',stop_revision='0',reason='test',D_driver='80',D_gate='90',D_relay='100',D_provider='110')
    r.on_event('arm',message(b,'prepare_arm',attempt=a,fence_seq='1'))


def test_no_hardware_open_on_import_or_fake_runtime(monkeypatch):
    r,c,t,out=runtime(monkeypatch);assert not t.sent
    activate(r);assert any(p=='source_reply' for p,_ in out)
    r.close();assert t.closed


def test_arming_waits_for_fresh_system_frame(monkeypatch):
    r,c,t,out=runtime(monkeypatch);b=setup(r,c,t)
    prepare(r,c,b)
    assert r.authority.authorization()['state']=='arming'
    assert any(f.can_id==ag.CTRL_MODE_ID and f.data[0]==1 for f in t.sent)
    feed(r,c,t,11,2,mode=1)
    assert r.authority.authorization()['state']=='armed'
    c.now=12;r.tick()  # the IMU sample after the tick goes out with the next one (batched publication)
    last=[v for p,v in out if p=='state' and v.get('kind')=='feedback'][-1]
    assert last['sources']['system']['seq']=='2'
    assert last['sources']['yaw_motion']['seq']=='2'


def test_unapproved_confirmation_stays_false(monkeypatch):
    r,c,t,out=runtime(monkeypatch,'unavailable');b=setup(r,c,t)
    prepare(r,c,b)
    assert r.authority.authorization()['state']=='disarmed'
    assert not any(f.can_id==ag.CTRL_MODE_ID and f.data[0]==1 for f in t.sent)


def test_revoke_between_queue_and_send(monkeypatch):
    r,c,t,out=runtime(monkeypatch);b=setup(r,c,t);prepare(r,c,b);feed(r,c,t,11,2,1)
    c.now=12
    r.authority.on_command(message(b,'motion',control_epoch='2',task_id='task',backend_goal_id='goal',fence_seq='1',cmd_seq='1',issued_at_ns='12',valid_until_ns='50',hard_deadline_ns='150',gate_lease_ns='60',vx=.1,wz=.01),12)
    frame=r.authority.next_send(12)
    assert frame is not None and r.authority.can_send(frame,12)
    assert frame.can_id==ag.MOTION_CMD_ID and frame.data[:2]!=b'\0\0'
    c.now=13
    req=dict(binding=b,simulated=True,kind='retire',operation_id='retire',control_epoch='2',task_id='task',backend_goal_id='goal')
    r.on_event('cmd_vel',message(b,'retire',request=req,fence_seq='2'))
    assert not r.send_candidate(frame)
    assert not any(f.can_id==ag.MOTION_CMD_ID and f.data[:2]!=b'\0\0' for f in t.sent)


def test_rt_clock_step_invalidates_runtime_feedback(monkeypatch):
    r,c,t,out=runtime(monkeypatch);setup(r,c,t)
    c.now=20;r.mapper.observe_bracket(20,5000,20);r.tick()
    assert [v for p,v in out if p=='state'][-1]['valid'] is False


def test_health_republication_never_advances_source_sequences(monkeypatch):
    r,c,t,out=runtime(monkeypatch);b=setup(r,c,t)
    before=copy.deepcopy([v for p,v in out if p=='state'][-1]['sources'])
    c.now=6;r.on_event('cmd_vel',message(b,'health',sequence='2',issued_at_ns='6',valid_until_ns='190'))
    assert [v for p,v in out if p=='state'][-1]['sources']==before


def test_runtime_rejects_cross_thread_owner(monkeypatch):
    import threading
    r,c,t,out=runtime(monkeypatch);errors=[]
    def other():
        try:r.tick()
        except RuntimeError:errors.append(True)
    thread=threading.Thread(target=other);thread.start();thread.join()
    assert errors==[True]


def test_execution_entrypoint_selects_before_legacy_can_open(monkeypatch,tmp_path):
    from tracer_mini_node import chassis_node
    from tracer_mini_node.execution import runtime as module
    called=[]
    def forbidden(*a,**k):raise AssertionError('legacy CAN opened')
    monkeypatch.setattr(chassis_node,'open_can',forbidden)
    monkeypatch.setattr(module,'run_node',lambda cfg:called.append(cfg) or 0)
    path=tmp_path/'config.json';path.write_text(json.dumps(dict(execution=config())))
    assert chassis_node.main(['chassis',str(path)])==0
    assert called==[config()]


def test_unapproved_hardware_entrypoint_refuses_before_device_or_dora_import(monkeypatch):
    from tracer_mini_node.execution.runtime import run_node
    cfg=config();cfg['authority']['simulated']=False
    import socket
    monkeypatch.setattr(socket,'socket',lambda *a,**k:(_ for _ in ()).throw(AssertionError('socket opened')))
    with pytest.raises(ValueError):run_node(cfg)


def test_source_retransmit_is_idempotent_and_restart_does_not_hot_bind(monkeypatch):
    r,c,t,out=runtime(monkeypatch);activate(r)
    challenge=r.participant.challenge
    r.on_event('source_control',challenge)
    assert r.ready and out[-1][1]['kind']=='hello'
    changed=dict(challenge,challenge_id='different')
    r.on_event('source_control',changed)
    assert not r.ready


def test_invalid_imu_before_valid_sequence_does_not_create_evidence(monkeypatch):
    r,c,t,out=runtime(monkeypatch);b=setup(r,c,t);prepare(r,c,b);feed(r,c,t,11,2,1)
    r.on_event('feedback_imu',dict(source_id='yaw_motion',source_instance='imu',seq='3',source_timestamp=dict(clock_domain='boot',value_ns='11',uncertainty_ns='0'),simulated=True,valid=False,frame='imu',angular_velocity_unit='rad/s',angular_velocity=dict(x=0.,y=0.,z=0.)))
    assert r.authority.authorization()['state']=='disarmed'
    assert [v for p,v in out if p=='state'][-1]['valid'] is False


def test_actual_main_uses_fake_dora_and_injected_transport_only(monkeypatch):
    from tracer_mini_node.execution.runtime import run_node
    import sys,types
    # Tiny ABI doubles exercise the actual loop without importing a device SDK.
    class NP:
        uint8='uint8'
        @staticmethod
        def frombuffer(raw,dtype):return raw
    monkeypatch.setitem(sys.modules,'numpy',NP)
    monkeypatch.setitem(sys.modules,'pyarrow',types.SimpleNamespace(array=lambda x:x))
    clock=Clock();transport=Transport();output=[]
    class Node:
        def __iter__(self):return iter([dict(type='INPUT',id='tick'),dict(type='STOP')])
        def send_output(self,port,value):output.append((port,value))
    assert run_node(config(),node_factory=Node,transport_factory=lambda c,m:transport,clock=clock)==0
    assert transport.closed and not transport.sent


def test_duplicate_fence_republishes_ack_without_freshening_measurements(monkeypatch):
    r,c,t,out=runtime(monkeypatch);b=setup(r,c,t);before=copy.deepcopy([v for p,v in out if p=='state'][-1]);out.clear()
    c.now=6
    request=dict(binding=b,simulated=True,kind='revoke',operation_id='stop',control_epoch='1',stop_revision='0')
    r.on_event('cmd_vel',message(b,'revoke',request=request,fence_seq='1'))
    after=[v for p,v in out if p=='state']
    assert after and after[-1]['authorization']['last_fence']==before['authorization']['last_fence']
    assert after[-1]['sources']==before['sources']
