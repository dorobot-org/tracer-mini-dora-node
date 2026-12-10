"""JSON pipe peer using real runtime; no production main or device imports."""
import json
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from tracer_mini_node.execution.runtime import ExecutionRuntime,SimulatedTransport
from tracer_mini_node.client import agilex_v2 as ag

class Clock:
    boot_id='offline-boot'
    now=0
    def monotonic_ns(self):return self.now

clock=Clock();runtime=None;outputs=[];sent=[];deferred=[];defer=False
class Transport(SimulatedTransport):
    def send(self,frame):
        # Independent assertion at the actual final send boundary.
        nonzero=frame.can_id==ag.MOTION_CMD_ID and frame.data[:2]!=b'\0\0'
        if nonzero:
            assert runtime.authority.can_send(frame,clock.now),'unauthorized nonzero send'
            assert runtime.authority.authorization()['state']=='armed'
        sent.append(dict(id=frame.can_id,data=frame.data.hex(),nonzero=nonzero,now=clock.now,epoch=runtime.authority.authorization()['control_epoch']))
        super().send(frame)

def emit(port,value):outputs.append((port,value))
for line in sys.stdin:
    try:
        q=json.loads(line);clock.now=q.get('now',clock.now);op=q['op']
        if op=='init':
            clock.boot_id=q['boot'];runtime=ExecutionRuntime(q['config'],clock,None,emit)
            runtime.transport=Transport(clock,runtime.mapper,q['config']['simulation_transport'])
            original=runtime.send_candidate
            def send(frame):
                if defer and frame.can_id==ag.MOTION_CMD_ID and frame.data[:2]!=b'\0\0':deferred.append(frame);return False
                return original(frame)
            runtime.send_candidate=send
        elif op=='event':runtime.on_event(q['port'],q['value'])
        elif op=='tick':runtime.tick()
        elif op=='defer':defer=q['value']
        elif op=='flush':
            defer=False
            for frame in deferred:original(frame)
            deferred.clear()
        elif op=='close':runtime.close()
        elif op=='restart':runtime.on_event('upstream_lost',{})
        else:raise ValueError('peer operation')
        result=dict(outputs=outputs,sent=sent,instance=runtime.driver_instance,ready=runtime.ready,authorization=runtime.authority.authorization() if runtime.authority else None)
        print(json.dumps(result),flush=True);outputs=[];sent=[]
    except Exception as e:
        print(json.dumps(dict(peer_error=repr(e))),flush=True)
