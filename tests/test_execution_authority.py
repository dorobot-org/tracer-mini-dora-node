import json
import copy
import pytest
from tracer_mini_node.execution.authority import DriverAuthority
from tracer_mini_node.client import agilex_v2 as ag

BINDING=dict(robot_id='r',resource='base',boot_id='boot',backend_instance='nav',gate_instance='gate',driver_instance='driver',graph_id='graph')

def config(**changes):
    c=dict(robot_id='r',resource='base',boot_id='boot',simulated=True,nonce_ttl_ns=1000,command_max_age_ns=50,send_guard_ns=1,health_max_ttl_ns=200,feedback_max_age_ns=100,max_records=32,confirmation='simulated_test',min_battery_v=22.,max_v=.4,max_reverse=.2,max_angular=.5,
           sources={r:dict(source_id=r,source_instance=r+'-instance') for r in ['system','linear_motion','yaw_motion']})
    c.update(changes);return c

def cmd(kind,**kw):return dict(v=2,kind=kind,binding=copy.deepcopy(BINDING),simulated=True,**kw)
def pulse(seq=1,issued=1,until=190):return cmd('health',sequence=str(seq),issued_at_ns=str(issued),valid_until_ns=str(until))
def fence(kind='revoke',seq=1,epoch=1,op='stop',goal='goal'):
    req=dict(binding=copy.deepcopy(BINDING),simulated=True,kind=kind,operation_id=op,control_epoch=str(epoch))
    req.update(dict(stop_revision='0') if kind=='revoke' else dict(task_id='task',backend_goal_id=goal))
    return cmd(kind,request=req,fence_seq=str(seq))
def prepare():
    a=dict(binding=copy.deepcopy(BINDING),simulated=True,attempt_id='arm',expected_epoch='1',new_epoch='2',stop_revision='0',reason='offline test',D_driver='80',D_gate='90',D_relay='100',D_provider='110')
    return cmd('prepare_arm',attempt=a,fence_seq='1')
def feedback(seq,t,mode=0,**changes):
    stamp=dict(clock_domain='boot',value_ns=str(t),uncertainty_ns='0')
    values=dict(system=dict(vehicle_state=0,control_mode=mode,error_code=0,battery_v=24.),linear_motion=dict(linear_m_s=0.),yaw_motion=dict(yaw_rad_s=0.))
    sources={r:dict(source_id=r,source_instance=r+'-instance',seq=str(seq),valid=True,source_timestamp=stamp,values=v) for r,v in values.items()}
    d=cmd('feedback',source_id='chassis',sample_seq=str(seq),valid=True,reason='observed',armed=False,fault_clear=True,local_reset_ready=True,source_timestamp=stamp,linear_speed_m_s=0.,angular_speed_rad_s=0.,sources=sources,authorization=dict(state='disarmed',control_epoch=None,attempt_id=None,gate_instance='gate',applied_fence_seq='0',last_fence=None),measurement_error=dict(linear_m_s=0.,angular_rad_s=0.))
    d.update(changes);return d

def actor(**overrides):
    d=DriverAuthority(config(**overrides),'driver',lambda:0)
    discovery=d.discovery(0)
    d.on_arm(cmd('bind_disarmed',operation_id='bind',bind_nonce=discovery['bind_nonce'],valid_until_ns='100'),0)
    d.on_command(fence(),1)
    d.on_command(pulse(),1)
    d.on_feedback(feedback(1,5),5)
    return d

def arm(d):
    d.on_arm(prepare(),10)
    frame=d.next_send(10)
    assert frame is not None and frame.can_id==ag.CTRL_MODE_ID
    assert d.can_send(frame,10)
    d.confirm_sent(frame,10)
    d.on_feedback(feedback(2,11,1),11)
    assert d.authorization()['state']=='armed'

def motion(seq=1):return cmd('motion',control_epoch='2',task_id='task',backend_goal_id='goal',fence_seq='1',cmd_seq=str(seq),issued_at_ns='12',valid_until_ns='50',hard_deadline_ns='150',gate_lease_ns='60',vx=.1,wz=.01)

def test_mode_ack_after_request_required():
    d=actor();d.on_arm(prepare(),10)
    assert d.authorization()['state']=='arming'
    d.on_feedback(feedback(2,11,1),11)
    assert d.authorization()['state']=='arming' # no CAN mode request sent yet
    frame=d.next_send(12);d.confirm_sent(frame,12)
    d.on_feedback(feedback(3,11,1),13)
    assert d.authorization()['state']=='arming' # buffered pre-send sample
    d.on_feedback(feedback(4,14,1),14)
    assert d.authorization()['state']=='armed'

def test_queued_motion_rejected_after_retire():
    d=actor();arm(d);d.on_command(motion(),12)
    candidate=d.next_send(12)
    assert candidate and candidate.can_id==ag.MOTION_CMD_ID and d.can_send(candidate,12)
    d.on_command(fence('retire',2,2,'retire'),13)
    assert not d.can_send(candidate,13)
    assert d.authorization()['state']=='armed'
    assert d.authorization()['applied_fence_seq']=='2'
    d.on_command(motion(2),14)
    frame=d.next_send(14)
    assert frame is None or ag.decode_motion_state(frame.data)['v']==0

def test_revoke_during_arming():
    d=actor();d.on_arm(prepare(),10);f=d.next_send(10);d.confirm_sent(f,10)
    d.on_command(fence(seq=2,epoch=2,op='stop-again'),11)
    d.on_feedback(feedback(2,12,1),12)
    assert d.authorization()['state']=='disarmed'
    d.on_arm(prepare(),13)
    assert d.authorization()['state']=='disarmed'

def test_expired_health_idle_armed():
    d=actor();arm(d)
    d.on_command(cmd('idle_zero'),100)
    d.tick(190)
    assert d.authorization()['state']=='disarmed'
    d.on_command(pulse(2,190,200),190)
    assert d.authorization()['state']=='disarmed'

def test_fence_retry_and_capacity():
    d=actor();first=d.authorization()['last_fence'];d.on_command(fence(),6)
    assert d.authorization()['last_fence']==first
    bad=fence();bad['request']['control_epoch']='2';d.on_command(bad,7)
    assert d.authorization()['state']=='disarmed'
    d=actor(max_records=2);d.on_arm(prepare(),10)
    assert d.authorization()['state']=='disarmed'
    d.on_command(fence(seq=2,epoch=2,op='capacity-stop'),11)
    assert d.authorization()['state']=='disarmed'

def test_old_or_wrong_source_cannot_hide_new_fault():
    d=actor();arm(d)
    bad=feedback(1,5,1,fault_clear=False)
    d.on_feedback(bad,12)
    assert d.authorization()['state']=='disarmed'
    d.on_feedback(feedback(3,13,1),13)
    assert d.authorization()['state']=='disarmed'

def test_system_staleness_not_hidden_by_motion_frames():
    d=actor();arm(d)
    last=feedback(2,11,1)
    for i,t in enumerate([60,100,112],3):
        new=feedback(i,t,1);new['sources']['system']=last['sources']['system']
        d.on_feedback(new,t)
    assert d.authorization()['state']=='disarmed'

def test_command_expiry_and_differential_limits():
    d=actor();arm(d);d.on_command(motion(),12)
    candidate=d.next_send(12)
    assert not d.can_send(candidate,50)
    d=actor();arm(d)
    bad=motion(2);bad['wz']=.6;d.on_command(bad,13)  # above max_angular .5
    f=d.next_send(13)
    assert f is None or ag.decode_motion_state(f.data)['v']==0

def test_send_confirmation_and_health_cannot_extend_attempt():
    d=actor();d.on_arm(prepare(),10)
    f=d.next_send(10)
    d.on_command(pulse(2,50,180),50)
    assert not d.can_send(f,80)
    d.tick(80);d.on_feedback(feedback(2,81,1),81)
    assert d.authorization()['state']=='disarmed'

def test_clock_rollback_latches_and_unverified_confirmation_rejects():
    d=actor();arm(d);d.tick(1)
    assert d.authorization()['state']=='disarmed'
    d=actor(confirmation='unavailable');d.on_arm(prepare(),10)
    assert d.authorization()['state']=='disarmed'
    with pytest.raises(ValueError):DriverAuthority(config(simulated=False),'driver',lambda:0)

def test_low_battery_blocks_rearm_without_corrupting_measurement():
    d=actor();f=feedback(2,6);f['sources']['system']['values']['battery_v']=21.
    d.on_feedback(f,6);d.on_arm(prepare(),10)
    assert d.authorization()['state']=='disarmed'
    assert f['valid'] is True


def test_rollback_zero_drain_terminates():
    d=actor();arm(d);d.tick(1)
    f=d.next_send(1)
    assert f is not None and ag.decode_motion_cmd(f.data)==(0.,0.)
    assert d.next_send(1) is None


def test_authorization_overlay_is_owned_and_never_relabels_measurements():
    from tracer_mini_node.execution.feedback import with_authorization
    d=actor();arm(d)
    sample=feedback(3,12,1)
    original=copy.deepcopy(sample)
    composed=with_authorization(sample,d.authorization())
    assert composed['armed'] is True and sample==original
    assert composed['sources']==sample['sources']
    composed['authorization']['last_fence']['request']['operation_id']='changed'
    assert d.authorization()['last_fence']['request']['operation_id']=='stop'


def test_switch_target_requires_retirement_and_frames_are_single_use():
    d=actor();arm(d);m=motion();d.on_command(m,12)
    f=d.next_send(12);assert d.confirm_sent(f,12)
    assert not d.can_send(f,12)
    other=motion(2);other['backend_goal_id']='other'
    d.on_command(other,13)
    assert d.authorization()['state']=='disarmed'


def test_mutated_frame_cannot_change_owned_can_payload():
    from dataclasses import replace
    d=actor();arm(d);d.on_command(motion(),12)
    frame=d.next_send(12)
    assert not d.can_send(replace(frame,data=ag.encode_motion_cmd(1.,0.)),12)


def test_unbound_stop_clears_binding_and_rotates_nonce_once():
    d=actor();arm(d)
    stop=dict(v=2,kind='stop_unbound',operation_id='unbound-stop',robot_id='r',resource='base',boot_id='boot',driver_instance='driver',simulated=True)
    before=d.discovery(12)['bind_nonce']
    d.on_command(stop,12)
    after=d.discovery(12)['bind_nonce']
    assert d.binding is None and after!=before
    d.on_command(stop,13)
    assert d.discovery(13)['bind_nonce']==after
    d.on_command(pulse(2,13,100),13)
    assert d.authorization()['state']=='disarmed'


def test_discovery_and_bound_replies_use_shared_schema_and_replay_ack():
    from tracer_mini_node.execution.wire import encode_message
    d=DriverAuthority(config(),'driver',lambda:0)
    discover=d.discovery(0)
    assert encode_message('DriverDiscovery',discover)
    request=cmd('bind_disarmed',operation_id='bind',bind_nonce=discover['bind_nonce'],valid_until_ns='100')
    reply=d.on_arm(request,1)
    assert len(reply)==1 and encode_message('DriverBound',reply[0])
    assert d.on_arm(request,2)==reply
    assert d.authorization()['state']=='disarmed'


def test_local_confirmation_readiness_is_rearm_eligibility_not_keepalive():
    d=actor();arm(d)
    d.on_feedback(feedback(3,12,1,local_reset_ready=False),12)
    assert d.authorization()['state']=='armed'


def test_distinct_retirement_cannot_invalidate_successor_ticket():
    d=actor();arm(d);d.on_command(motion(),12)
    d.on_command(fence('retire',2,2,'retire-A'),13)
    b=motion(2);b.update(backend_goal_id='B',fence_seq='2',issued_at_ns='14')
    d.on_command(b,14);candidate=d.next_send(14)
    assert candidate and d.can_send(candidate,14)
    d.on_command(fence('retire',3,2,'different-retire-A'),15)
    assert d.can_send(candidate,15)
    assert d.authorization()['applied_fence_seq']=='2'


def test_duplicate_applied_fence_returns_same_owned_identity():
    d=actor();expected=d.authorization()['last_fence']
    reply=d.on_command(fence(),6)
    assert reply==[dict(kind='fence_applied',value=expected)]


def test_motion_send_needs_the_guard_before_the_permit_deadline():
    # Orin P4A diagnostic 3: the check passed with one clock reading and the frame
    # was written 20 us later, after valid_until. The pre-send check now requires
    # send_guard_ns of permit left; confirmation still uses the real deadline.
    d=actor(send_guard_ns=5);arm(d);d.on_command(motion(),12)   # valid_until 50
    frame=d.next_send(44)
    assert frame is not None and d.can_send(frame,44)
    assert not d.can_send(frame,45)
    assert d.confirm_sent(frame,49)


def test_zero_frames_are_not_held_back_by_the_send_guard():
    d=actor(send_guard_ns=49);arm(d);d.on_command(motion(),12)
    d.on_command(fence('retire',2,2,'retire'),13)
    frame=d.next_send(14)
    assert frame is not None and ag.decode_motion_state(frame.data)['v']==0 and d.can_send(frame,14)


@pytest.mark.parametrize('guard',['missing',0,-1,50,51,1.5,True,'2'])
def test_send_guard_is_an_explicit_bound_shorter_than_command_age(guard):
    c=config()
    if guard=='missing':c.pop('send_guard_ns',None)
    else:c['send_guard_ns']=guard
    with pytest.raises((ValueError,KeyError)):DriverAuthority(c,'driver',lambda:0)


# Late motion: correctly bound and sequenced, but outside its time window on arrival.
# Orin P4A diagnostic 7: gate->chassis latency reached 72 ms and a motion arrived
# 16.5 ms after valid_until; the driver disarmed and the task was cancelled. User
# decision (2026-12-04): stop without disarming; every other defect still disarms.
def late(seq=2,**changes):
    m=motion(seq);m.update(changes)
    m['gate_lease_ns']=str(max(int(m['gate_lease_ns']),int(m['valid_until_ns'])))  # valid_until <= gate lease
    return m

def no_motion_frames(d,now):
    frames=[]
    while (f:=d.next_send(now)) is not None:frames.append(f);d.confirm_sent(f,now) if d.can_send(f,now) else None
    return all(json.loads(f.permission)['kind']=='zero' for f in frames) and any(json.loads(f.permission)['kind']=='zero' for f in frames)

@pytest.mark.parametrize('arrival,changes',[(50,dict(issued_at_ns='13')),(70,dict(issued_at_ns='13',valid_until_ns='150'))],ids=['after_valid_until','past_max_age'])
def test_late_motion_stops_without_disarming(arrival,changes):
    d=actor();arm(d);d.on_command(motion(1),12)
    f=d.next_send(12);assert f and json.loads(f.permission)['kind']=='motion';d.confirm_sent(f,12)
    d.on_command(late(2,**changes),arrival)
    assert d.authorization()['state']=='armed' and d.reason!='invalid_command'
    assert no_motion_frames(d,arrival)
    d.on_command(late(3,issued_at_ns=str(arrival),valid_until_ns=str(arrival+40)),arrival+1)
    f=d.next_send(arrival+1)
    assert f and json.loads(f.permission)['kind']=='motion' and d.can_send(f,arrival+1)

@pytest.mark.parametrize('defect',[dict(cmd_seq='1'),dict(fence_seq='2'),dict(control_epoch='3'),dict(vx=.9),dict(wz=.6)],
                         ids=['stale_sequence','wrong_fence','wrong_epoch','over_speed','over_angular'])
def test_lateness_does_not_mask_other_command_defects(defect):
    d=actor();arm(d);d.on_command(motion(1),12)
    d.on_command(late(2,issued_at_ns='13',**defect),50)
    assert d.authorization()['state']=='disarmed' and d.reason=='invalid_command'

def test_late_motion_consumes_its_sequence_number():
    d=actor();arm(d);d.on_command(motion(1),12)
    d.on_command(late(2,issued_at_ns='13'),50)
    assert d.authorization()['state']=='armed'
    d.on_command(late(2,issued_at_ns='51',valid_until_ns='90'),52)  # replayed cmd_seq
    assert d.authorization()['state']=='disarmed' and d.reason=='invalid_command'

def test_motion_issued_in_the_future_still_disarms():
    d=actor();arm(d)
    d.on_command(late(1,issued_at_ns='40',valid_until_ns='60'),30)
    assert d.authorization()['state']=='disarmed' and d.reason=='invalid_command'
