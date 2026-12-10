"""Feedback publication batched per chassis tick (P4B shakedown 6; user decision 2026-12-05).

The authority checks every IMU and CAN sample as it arrives; the DriverFeedback to the gate is published at the end of
a chassis tick with the latest state. Held progress goes out earlier only where holding would hide something from the
gate: a second sample of a role (the gate's stop window needs every source sequence, without a gap), a status change
(validity, fault, reason, measurement error, a role's validity), or a changed authorization.
"""
import random
from tracer_mini_node.execution.socketcan_time import ReceivedFrame
from tracer_mini_node.client import agilex_v2 as ag
from .test_execution_runtime import message, runtime, setup


def feedback(out):return [v for p,v in out if p=='state' and v.get('kind')=='feedback']


def seqs(m):return {r:int(s['seq']) for r,s in m['sources'].items()}


def imu(r,clock,t,seq,valid=True):
    clock.now=t
    r.on_event('feedback_imu',dict(source_id='yaw_motion',source_instance='imu',seq=str(seq),source_timestamp=dict(clock_domain='boot',value_ns=str(t),uncertainty_ns='0'),
        simulated=True,valid=valid,frame='imu',angular_velocity_unit='rad/s',angular_velocity=dict(x=0.,y=0.,z=0.)))


def tick(r,clock,transport,t,ids=(0x211,0x221)):
    clock.now=t
    r.mapper.observe_bracket(t-1,1000+t-1,t-1);segment=r.mapper.observe_bracket(t,1000+t,t)
    data={0x211:ag.encode_system_state(0,0,24.,0,0),0x221:bytes(8)}
    transport.frames=[ReceivedFrame(i,data[i],1000+t,segment) for i in ids]
    r.tick()


def started(monkeypatch):
    r,c,t,out=runtime(monkeypatch);b=setup(r,c,t);tick(r,c,t,6);out.clear()
    return r,c,t,out,b


def test_an_imu_sample_is_checked_at_once_and_published_with_the_next_tick(monkeypatch):
    r,c,t,out,b=started(monkeypatch);before=seqs(r._last_publication and feedback([('state',r._last_publication)])[0] or {})
    imu(r,c,7,2)
    assert r.authority._sources['yaw_motion']['seq']=='2'   # the authority has the sample
    assert feedback(out)==[]                                  # the gate gets it with the tick
    tick(r,c,t,8)
    (m,)=feedback(out)
    assert seqs(m)=={k:v+1 for k,v in before.items()}         # IMU and both CAN roles, one publication


def test_a_second_sample_of_a_role_publishes_the_held_one_first(monkeypatch):
    r,c,t,out,b=started(monkeypatch);imu(r,c,7,2);imu(r,c,8,3)
    (m,)=feedback(out);assert seqs(m)['yaw_motion']==2
    tick(r,c,t,9)
    assert [seqs(m)['yaw_motion'] for m in feedback(out)]==[2,3]


def test_a_status_change_is_published_at_once(monkeypatch):
    r,c,t,out,b=started(monkeypatch);imu(r,c,7,2,valid=False)
    (m,)=feedback(out);assert m['valid'] is False


def test_an_authorization_change_is_published_at_once(monkeypatch):
    r,c,t,out,b=started(monkeypatch);imu(r,c,7,2)
    a=dict(binding=b,simulated=True,attempt_id='arm',expected_epoch='1',new_epoch='2',stop_revision='0',reason='test',D_driver='80',D_gate='90',D_relay='100',D_provider='110')
    r.on_event('arm',message(b,'prepare_arm',attempt=a,fence_seq='1'))
    (m,)=feedback(out)
    assert m['authorization']['state']!='armed' and m['authorization']==r.authority.authorization()
    assert seqs(m)['yaw_motion']==2                           # with the held sample, which the authority has seen


def test_published_stream_keeps_every_source_sample_and_batches_the_rest_per_tick(monkeypatch):
    role={0x211:'system',0x221:'linear_motion'}
    for seed in range(40):
        r,c,t,out,b=started(monkeypatch);rng=random.Random(seed);now=6;yaw=1;held=set();expected=0
        last=seqs(feedback([('state',r._last_publication)])[0])
        def sample(name):
            nonlocal held,expected
            if name in held:expected+=1;held={name}      # a role's second sample: the held one goes first
            else:held.add(name)
        for _ in range(30):
            now+=rng.choice((1,2))
            if rng.random()<.5:yaw+=1;imu(r,c,now,yaw);sample('yaw_motion')
            else:
                ids=rng.choice(((0x211,0x221),(0x211,),(0x221,),(0x211,0x221,0x211)));tick(r,c,t,now,ids)
                for i in ids:sample(role[i])
                if held:expected+=1;held=set()           # the tick publishes what is held
        stream=feedback(out)
        assert all(m['valid'] for m in stream) and len(stream)==expected,(seed,len(stream),expected)
        assert [int(m['sample_seq']) for m in stream]==list(range(int(stream[0]['sample_seq']),int(stream[0]['sample_seq'])+len(stream)))
        for old,new in zip([last]+[seqs(m) for m in stream],[seqs(m) for m in stream]):
            assert all(0<=new[k]-old[k]<=1 for k in new),(seed,old,new)     # no source sequence hidden from the gate
        assert {int(m['sources']['yaw_motion']['seq']) for m in stream}>=set(range(2,yaw)),seed
