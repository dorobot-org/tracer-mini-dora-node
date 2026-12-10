"""Opt-in Tracer Mini /2 event loop. All I/O is injected and owned by one thread.

Simulation data stays labelled simulation. Hardware evidence/confirmation remains
unapproved, so the production entry point refuses hardware execution profiles.

From agilex-hunter-dora-node 61dfbc7 (agilex_hunter_node/execution/runtime.py), named for the Tracer Mini.
"""
from copy import deepcopy
from .tree import tree_copy
import json
import threading
import uuid
from .authority import DriverAuthority,validated
from .feedback import FeedbackConfig,FeedbackCollector,SourcePolicy
from .observations import decode_can,decode_imu,validate_rotation
from .socketcan_time import TimestampMapper,ReceivedFrame
from .source_binding import SourceParticipant
from .source_time import uint
from .wire import uint64


def _json(payload):
    if isinstance(payload,(bytes,str)):
        def unique(pairs):
            d={}
            for k,v in pairs:
                if k in d:raise ValueError('duplicate key')
                d[k]=v
            return d
        payload=json.loads(payload,object_pairs_hook=unique,parse_constant=lambda _:(_ for _ in ()).throw(ValueError('nonfinite')))
    if not isinstance(payload,dict):raise ValueError('object required')
    return tree_copy(payload)


def _stamp(t):
    return None if t is None else dict(clock_domain=t['clock_domain'],value_ns=str(t['value_ns']),uncertainty_ns=str(t['uncertainty_ns']))


class ExecutionRuntime:
    def __init__(self,config,clock,transport,emitter):
        self.config=deepcopy(config);self.clock=clock;self.transport=transport;self.emitter=emitter
        self._owner=threading.get_ident();self.closed=False;self.driver_instance='tracer-'+uuid.uuid4().hex
        self.participant=SourceParticipant(config['source_binding'],self.driver_instance,clock.boot_id)
        self.mapper=TimestampMapper(clock.boot_id,**config['clock']);self._mapping_generation=0
        self.authority=None;self.collector=None;self._sequence=dict(system=0,linear_motion=0)
        self._last_measurement=None;self._last_publication=None;self._publication_seq=0
        self._published=None  # the snapshot the last feedback publication carried
        self._max_frames=config['max_frames_per_tick']
        if type(self._max_frames) is not int or not 1<=self._max_frames<=65536:raise ValueError('bounded drain')
        self.rotation=validate_rotation(config['imu']['rotation'])
        self._boot_id=clock.boot_id

    @property
    def ready(self):return self.participant.ready and self.authority is not None and not self.closed

    def _now(self):
        if threading.get_ident()!=self._owner:raise RuntimeError('execution runtime has one event-loop owner')
        now=uint(self.clock.monotonic_ns())
        if self.clock.boot_id!=self._boot_id:self.participant.abort()
        return now

    def _activate(self):
        roster=self.participant.roster;cfg=deepcopy(self.config['authority']);cfg['boot_id']=self._boot_id
        for role,source in cfg['sources'].items():
            if source['source_instance'] is not None:raise ValueError('runtime source UUID must not be pinned')
            source['source_instance']=roster[source['source_id']]
        self.authority=DriverAuthority(cfg,self.driver_instance,self.clock.monotonic_ns)
        b=self.config['source_binding'];backend=roster[b['backend_source']];gate=roster[b['gate_source']]
        if backend!=self.participant.base['graph_id']:raise ValueError('backend graph identity')
        sources={role:SourcePolicy(**dict(source,**self.config['feedback']['sources'][role])) for role,source in cfg['sources'].items()}
        self.collector=FeedbackCollector(FeedbackConfig(robot_id=cfg['robot_id'],resource=cfg['resource'],boot_id=self._boot_id,
            driver_instance=self.driver_instance,backend_instance=backend,gate_instance=gate,source_id=self.config['feedback']['source_id'],
            simulated=cfg['simulated'],sources=sources,queue_capacity=self.config['feedback']['queue_capacity']))
        self.expected_binding=dict(robot_id=cfg['robot_id'],resource=cfg['resource'],boot_id=self._boot_id,driver_instance=self.driver_instance,
            backend_instance=backend,gate_instance=gate,graph_id=self.participant.base['graph_id'])

    def _negative(self,now):
        if self.authority:
            self.authority.on_command(dict(v=2,kind='stop_unbound',robot_id=self.config['authority']['robot_id'],
                resource=self.config['authority']['resource'],boot_id=self._boot_id,driver_instance=self.driver_instance,
                simulated=self.config['authority']['simulated'],operation_id='runtime-stop'),now)
            self._flush()

    def on_event(self,port,payload):
        now=self._now()
        if self.closed:return
        republish_fence=False
        try:
            if port=='source_control':
                for reply in self.participant.on_control(_json(payload),now):self.emitter('source_reply',reply)
                if self.participant.failed:self._negative(now);return
                if self.participant.ready and self.authority is None:self._activate()
                return
            if not self.ready:return  # Pre-activation measurements are dropped.
            self.participant.tick(now)
            if self.participant.failed:self._negative(now);return
            if port in ('estop','upstream_lost','stop'):
                self.participant.abort();self._negative(now);return
            if port=='arm':
                message=validated('DriverArm',_json(payload))
                if 'binding' in message and message['binding']!=self.expected_binding:raise ValueError('arm roster binding')
                for reply in self.authority.on_arm(message,now):
                    if reply.get('kind') in ('discovery','bound'):self.emitter('state',reply)
            elif port=='cmd_vel':
                message=validated('DriverCommand',_json(payload))
                replies=self.authority.on_command(message,now)
                republish_fence=any(r.get('kind')=='fence_applied' for r in replies)
            elif port=='feedback_imu':
                try:
                    value=_json(payload)
                    value['seq']=uint64(value['seq'])
                    if value['source_timestamp'] is not None:
                        for k in ('value_ns','uncertainty_ns'):value['source_timestamp'][k]=uint64(value['source_timestamp'][k])
                    observation=decode_imu(value,base_rotation=self.rotation,expected_frame=self.config['imu']['frame'])
                    self.collector.observe(observation,now_ns=now)
                except (ValueError,KeyError,TypeError):self.collector.invalidate('yaw_motion','invalid_imu',now_ns=now)
            elif port=='tick':self.tick();return
            else:raise ValueError('unsupported execution input')
            self._publish_measurements(now);self._flush();self._publish_overlay(now,force=republish_fence)
        except (ValueError,KeyError,TypeError,OverflowError):
            if self.collector:self.collector.invalidate(None,'malformed_input',now_ns=now)
            self._negative(now)
            self.participant.abort()

    def _frame(self,frame,now):
        if not isinstance(frame,ReceivedFrame):raise ValueError('owned timestamped CAN frame required')
        role={0x211:'system',0x221:'linear_motion'}.get(frame.can_id)
        if role is None:return
        self._sequence[role]=uint(self._sequence[role]+1)
        p=self.collector.config.sources[role]
        try:
            stamp=self.mapper.sample_time(frame.realtime_ns,frame.mapping_id)
            obs=decode_can(can_id=frame.can_id,flags=frame.flags,data=frame.data,source_id=p.source_id,source_instance=p.source_instance,
                seq=self._sequence[role],stamp=stamp,simulated=self.collector.config.simulated)
            self.collector.observe(obs,now_ns=now)
        except (ValueError,TypeError):self.collector.invalidate(role,'invalid_can',now_ns=now)
        self._publish_measurements(now)  # Never coalesce a moving/fault sample away.

    def tick(self):
        now=self._now()
        if self.closed:return
        self.participant.tick(now)
        if self.participant.failed:self._negative(now);return
        if not self.ready:return
        try:
            frames=self.transport.recv()
            # Acquisition/clock mapping may occur inside recv. Validate against the
            # processing instant after acquisition, retaining original source stamps.
            now=self._now()
            if len(frames)>self._max_frames:raise ValueError('transport drain overflow')
            if self.mapper.generation!=self._mapping_generation:
                self._mapping_generation=self.mapper.generation
                self.collector.invalidate(None,'clock_mapping_changed',now_ns=now)
                self._publish_measurements(now)
            for frame in frames:self._frame(frame,now)
            self.collector.tick(now);self._publish_measurements(now)
            self.authority.tick(now);self._flush();self._publish_overlay(now,due=True)
        except (ValueError,TypeError,OSError):
            self.collector.invalidate(None,'transport_invalid',now_ns=now)
            self._publish_measurements(now);self._negative(now)

    def _flatten(self,snapshot):
        s=snapshot;e=s['execution'];sources={}
        for role,source in e['sources'].items():
            sources[role]=dict(source_id=source['source_id'],source_instance=source['source_instance'],seq=str(source['seq'] or 0),
                valid=source['valid'],source_timestamp=_stamp(source.get('source_timestamp')),values=tree_copy(source.get('values',{})))
        # No physical/local presence claim is available in this implementation.
        local_ready=(self.config['authority']['simulated'] and self.config['authority'].get('confirmation')=='simulated_test'
                     and s['valid'] and s['fault_clear'])
        authorization=self.authority.authorization()
        return dict(v=2,kind='feedback',binding=self.expected_binding,simulated=s['simulated'],source_id=s['source_id'],sample_seq='0',
            valid=s['valid'],reason=e['reason'],armed=authorization['state']=='armed',fault_clear=s['fault_clear'],local_reset_ready=local_ready,
            source_timestamp=_stamp(s.get('source_timestamp')),linear_speed_m_s=s.get('linear_speed_m_s',0.),angular_speed_rad_s=s.get('angular_speed_rad_s',0.),
            sources=sources,measurement_error=e['measurement_error'],authorization=authorization)

    # Feedback publication (P4B shakedown 6; user decision 2026-12-05): the authority checks every sample as it
    # arrives, and the gate gets the latest state at the end of a chassis tick. Held progress goes out earlier only
    # where holding would hide something from the gate: a role's second sample (its stop window needs every source
    # sequence), a status change, or a changed authorization.
    @staticmethod
    def _status(snapshot):
        e=snapshot['execution']
        return (snapshot['valid'],snapshot['fault_clear'],snapshot['simulated'],snapshot['source_id'],e['reason'],e['measurement_error'],
                {r:(s['source_id'],s['source_instance'],s['valid']) for r,s in e['sources'].items()})

    def _joins(self,snapshot):
        # True when publishing only this snapshot instead of the held one hides no source sample and no status.
        p=self._published
        if p is None or self._status(snapshot)!=self._status(p):return False
        old=p['execution']['sources']
        return all(r in old and (s['seq'] or 0)<=(old[r]['seq'] or 0)+1 for r,s in snapshot['execution']['sources'].items())

    def _publish_measurements(self,now):
        for snapshot in self.collector.drain():
            if self.authority.binding is None:self._last_measurement=snapshot;continue
            if self._last_measurement is not None and self._last_measurement is not self._published and not self._joins(snapshot):
                self._publish_overlay(now,force=True)
            self._last_measurement=snapshot
            value=self._flatten(snapshot)
            value['sample_seq']=str(uint(self._publication_seq+1))
            self.authority.on_feedback(value,now)
            if self._published is None or self._status(snapshot)!=self._status(self._published):self._publish_overlay(now,force=True)

    def _publish_overlay(self,now,force=False,due=False):
        if self._last_measurement is None or self.authority.binding is None:return
        # _flatten embeds the authority's current authorization; the DriverFeedback
        # check validates it through the Authorization schema reference.
        value=self._flatten(self._last_measurement)
        held=self._last_measurement is not self._published
        if not force and not (held and due) and self._last_publication is not None:
            if not held and value==self._last_publication:return
            if held and value['authorization']==self._last_publication['authorization']:return  # until the tick
        seq=uint(self._publication_seq+1)
        message=validated('DriverFeedback',dict(value,sample_seq=str(seq)))  # before publication state changes
        self._last_publication=value;self._publication_seq=seq  # fresh _flatten result, only compared
        self._published=self._last_measurement
        self.emitter('state',message)

    def send_candidate(self,frame):
        now=self._now()
        if not self.authority.can_send(frame,now):return False
        try:
            self.transport.send(frame)  # Nonblocking, single-owner write; no retries here.
            return self.authority.confirm_sent(frame,self._now())
        except (OSError,ValueError):self.authority.send_failed(self._now());return False

    def _flush(self):
        for _ in range(self._max_frames):
            frame=self.authority.next_send(self._now())
            if frame is None:return
            if not self.send_candidate(frame):return

    def close(self):
        if self.closed:return
        self._negative(self._now());self.closed=True;self.transport.close()


class SimulatedTransport:
    """Explicit synthetic feedback transport; never interpretable as hardware."""
    def __init__(self,clock,mapper,config):
        from .observations import number
        self.clock,self.mapper=clock,mapper
        self.period=uint(config['period_ns']);self.battery=number(config['battery_v'])
        if not self.period or self.battery<=0:raise ValueError('simulation feedback parameters')
        self.last=None;self.mode=0;self.motion=bytes(8);self.closed=False

    def recv(self):
        from ..client import agilex_v2 as ag
        now=self.clock.monotonic_ns()
        if self.closed or (self.last is not None and now-self.last<self.period):return []
        self.last=now;segment=self.mapper.observe_bracket(now,now,now)
        return [ReceivedFrame(ag.SYSTEM_STATE_ID,ag.encode_system_state(0,self.mode,self.battery,0,0),now,segment),
                ReceivedFrame(ag.MOTION_STATE_ID,self.motion,now,segment)]

    def send(self,frame):
        from ..client import agilex_v2 as ag
        if self.closed:raise OSError('closed transport')
        if frame.can_id==ag.CTRL_MODE_ID:self.mode=frame.data[0]
        elif frame.can_id==ag.MOTION_CMD_ID:self.motion=frame.data

    def close(self):self.closed=True


def run_node(config,*,node_factory=None,transport_factory=None,clock=None):
    """Existing chassis entry point, opt-in /2. Hardware remains unapproved."""
    if config['authority'].get('simulated') is not True:
        raise ValueError('Tracer Mini /2 hardware evidence and local confirmation are not admitted')
    if clock is None:
        import time
        from pathlib import Path
        class HostClock:
            boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip()
            monotonic_ns=staticmethod(time.monotonic_ns)
            realtime_ns=staticmethod(time.time_ns)
        clock=HostClock()
    if node_factory is None:
        from dora import Node
        node_factory=Node
    import numpy as np
    import pyarrow as pa
    node=node_factory()
    # A detached placeholder has no device side effects. Replace before events.
    class Detached:
        def close(self):pass
    runtime=ExecutionRuntime(config,clock,Detached(),lambda port,value:node.send_output(port,pa.array(np.frombuffer(json.dumps(value,allow_nan=False).encode(),np.uint8))))
    factory=transport_factory or (lambda c,m:SimulatedTransport(c,m,config['simulation_transport']))
    runtime.transport=factory(clock,runtime.mapper)
    try:
        for event in node:
            kind=event['type']
            if kind=='STOP':break
            if kind in ('INPUT_CLOSED','NODE_FAILED'):
                runtime.on_event('upstream_lost',{});continue
            if kind!='INPUT':continue
            if event['id']=='tick':runtime.tick();continue
            value=event['value'].to_numpy(zero_copy_only=False)
            runtime.on_event(event['id'],bytes(value) if str(value.dtype)=='uint8' else b'')
        return 0
    finally:runtime.close()
