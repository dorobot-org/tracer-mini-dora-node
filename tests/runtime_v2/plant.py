"""Differential-drive plant fed only by successful driver writes; no command/authority inputs.

From agilex-hunter-dora-node 61dfbc7 (tests/runtime_v2/plant.py), the bicycle replaced by a differential base: a
0x111 carries v and the yaw rate w directly (no steering), the motion-state frame reports them back. The config names
the base `kinematics: differential`, as Dora Nav's graph writes it (tests/runtime_v2/README.md "Package robots").

P4B options (design §19.5), both off by default so P4A behaviour is unchanged:
- accel_limits {linear_m_s2, yaw_rate_rad_s2}: v and the yaw rate approach the commanded values at bounded
  rates instead of stepping; truth then carries accel = the mean change of v and yaw_rate since the previous truth,
  exactly what the IMU stand-in reports.
- heading_pulse {goal, within_m, yaw_delta, duration_ns}: once within_m of goal, a raised-cosine yaw-rate pulse adds
  yaw_delta over duration_ns. Its peak yaw acceleration 2*pi*yaw_delta/duration^2 must fit accel_limits. Wheel
  odometry (the motion-state frame) does not see it; truth and so the IMU do.
"""
from copy import deepcopy
import json
import math
from tracer_mini_node.execution.authority import AuthorizedFrame
from tracer_mini_node.execution.socketcan_time import ReceivedFrame
from tracer_mini_node.client import agilex_v2 as ag


class PlantTransport:
    def __init__(self,clock,mapper,config,emit_truth,record):
        self.clock,self.mapper,self.cfg=clock,mapper,deepcopy(config)
        if config['simulated'] is not True:raise ValueError('plant is simulation only')
        for key in ('system_period_ns','linear_period_ns','truth_period_ns','tick_timeout_ns','substep_ns'):
            if type(config[key]) is not int or config[key]<=0:raise ValueError('positive plant period')
        if config['substep_ns']>10_000_000:raise ValueError('plant substeps must be <=10ms')
        if type(config['battery_v']) not in (int,float) or not math.isfinite(config['battery_v']) or config['battery_v']<=0:raise ValueError('plant battery')
        if config.get('kinematics')!='differential':raise ValueError('kinematics: differential required (Dora Nav names the plant\'s base)')
        if {'wheelbase','track_width'}&set(config):raise ValueError('a differential plant has no steering geometry')
        if type(config['realtime_offset_ns']) is not int or config['realtime_offset_ns']<0:raise ValueError('synthetic realtime offset')
        self.pose=deepcopy(config['pose'])
        if set(self.pose)!={'x','y','yaw'} or any(type(v) not in (int,float) or not math.isfinite(v) for v in self.pose.values()):raise ValueError('initial plant pose')
        self.emit_truth,self.record=emit_truth,record
        self.v=0.;self.yaw_rate=0.;self.mode=0;self.pending_mode=None
        self.last_time=None;self.last_sample={};self.sequences=dict(system=0,linear_motion=0,truth=0)
        self.disturbed=False
        self.v_cmd=0.;self.w_cmd=0.;self.pulse_start=None;self.last_truth=None
        limits=config.get('accel_limits');pulse=config.get('heading_pulse')
        if limits is not None:
            if set(limits)!={'linear_m_s2','yaw_rate_rad_s2'} or any(type(v) not in (int,float) or not math.isfinite(v) or v<=0 for v in limits.values()):raise ValueError('plant accel limits')
        if pulse is not None:
            if limits is None or config.get('heading_disturbance'):raise ValueError('heading pulse needs accel limits and no jump disturbance')
            if set(pulse)!={'goal','within_m','yaw_delta','duration_ns'} or type(pulse['duration_ns']) is not int or pulse['duration_ns']<=0:raise ValueError('heading pulse')
            if 2*math.pi*abs(pulse['yaw_delta'])/(pulse['duration_ns']*1e-9)**2>limits['yaw_rate_rad_s2']:raise ValueError('heading pulse exceeds the yaw acceleration limit')
        self.valid=True;self.reason='simulated';self.closed=False

    def _advance(self,now):
        if self.last_time is None:self.last_time=now;return
        elapsed=now-self.last_time
        if elapsed<0 or elapsed>self.cfg['tick_timeout_ns']:
            self.valid=False;self.reason='plant_tick_gap';self.last_time=now
            self.record(dict(kind='plant_invalid',at_ns=now,reason=self.reason))
            return
        if self.valid:
            remaining=elapsed
            limits=self.cfg.get('accel_limits');t=self.last_time
            while remaining:
                step=min(remaining,self.cfg['substep_ns']);dt=step*1e-9
                if limits:
                    self.v+=max(-limits['linear_m_s2']*dt,min(limits['linear_m_s2']*dt,self.v_cmd-self.v))
                    self.yaw_rate+=max(-limits['yaw_rate_rad_s2']*dt,min(limits['yaw_rate_rad_s2']*dt,self.w_cmd-self.yaw_rate))
                # Without a pulse this is the P4A arithmetic, bit for bit (test_publication_cost pins it).
                rate=self.yaw_rate;yaw=self.pose['yaw'];end=yaw+rate*dt
                if self.pulse_start is not None:
                    added=self._pulse_yaw(t+step)-self._pulse_yaw(t);end+=added;rate+=added/dt
                if abs(rate)>1e-15:
                    self.pose['x']+=self.v/rate*(math.sin(end)-math.sin(yaw))
                    self.pose['y']+=self.v/rate*(math.cos(yaw)-math.cos(end))
                else:
                    self.pose['x']+=self.v*dt*math.cos(yaw);self.pose['y']+=self.v*dt*math.sin(yaw)
                self.pose['yaw']=math.atan2(math.sin(end),math.cos(end));remaining-=step;t+=step
        self.last_time=now

    def _pulse_yaw(self,t):
        """Yaw the heading pulse has added by time t (raised-cosine rate, integrated exactly)."""
        if self.pulse_start is None:return 0.
        pulse=self.cfg['heading_pulse'];T=pulse['duration_ns']*1e-9;tau=min(max((t-self.pulse_start)*1e-9,0.),T)
        return pulse['yaw_delta']/T*(tau-T/(2*math.pi)*math.sin(2*math.pi*tau/T))

    def _pulse_rate(self,t):
        if self.pulse_start is None:return 0.
        pulse=self.cfg['heading_pulse'];T=pulse['duration_ns']*1e-9;tau=(t-self.pulse_start)*1e-9
        return pulse['yaw_delta']/T*(1-math.cos(2*math.pi*tau/T)) if 0<=tau<=T else 0.

    def _due(self,role,now,period):
        last=self.last_sample.get(role)
        if last is not None and now-last<period:return False
        self.last_sample[role]=now;self.sequences[role]+=1
        self.record(dict(kind='sample',role=role,seq=self.sequences[role],at_ns=now,valid=self.valid))
        return True

    def recv(self):
        if self.closed:return []
        now=self.clock.monotonic_ns();self._advance(now)
        disturbance=self.cfg.get('heading_disturbance')
        if disturbance and not self.disturbed and self.valid:
            if math.hypot(self.pose['x']-disturbance['goal'][0],self.pose['y']-disturbance['goal'][1])<=disturbance['within_m']:
                self.pose['yaw']+=disturbance['yaw_delta'];self.disturbed=True
                self.record(dict(kind='plant_disturbance',at_ns=now,yaw_delta=disturbance['yaw_delta']))
        pulse=self.cfg.get('heading_pulse')
        if pulse and self.pulse_start is None and self.valid:
            if math.hypot(self.pose['x']-pulse['goal'][0],self.pose['y']-pulse['goal'][1])<=pulse['within_m']:
                self.pulse_start=now
                self.record(dict(kind='plant_disturbance',at_ns=now,yaw_delta=pulse['yaw_delta'],duration_ns=pulse['duration_ns']))
        if self.pending_mode and now>self.pending_mode[1]:self.mode=self.pending_mode[0];self.pending_mode=None
        if self._due('truth',now,self.cfg['truth_period_ns']):
            truth=dict(schema='test.plant_truth/v1',run_id=self.cfg['run_id'],boot_id=self.clock.boot_id,seq=str(self.sequences['truth']),
                source_timestamp=dict(clock_domain=self.clock.boot_id,value_ns=str(now),uncertainty_ns='0'),simulated=True,valid=self.valid,reason=self.reason,
                pose=deepcopy(self.pose),v=self.v,yaw_rate=self.yaw_rate)
            if self.cfg.get('accel_limits'):
                truth['yaw_rate']=self.yaw_rate+self._pulse_rate(now)
                previous=self.last_truth;dt=(now-previous[0])*1e-9 if previous else 0.
                truth['accel']=dict(linear_m_s2=(self.v-previous[1])/dt if dt else 0.,yaw_rad_s2=(truth['yaw_rate']-previous[2])/dt if dt else 0.)
                self.last_truth=(now,self.v,truth['yaw_rate'])
            self.emit_truth(truth)
        if not self.valid:return []
        # Synthetic acquisition has an exact configured realtime/monotonic offset;
        # the actual production mapper still validates and converts every frame.
        realtime=now+self.cfg['realtime_offset_ns'];segment=self.mapper.observe_bracket(now,realtime,now)
        frames=[]
        if self._due('system',now,self.cfg['system_period_ns']):
            frames.append(ReceivedFrame(ag.SYSTEM_STATE_ID,ag.encode_system_state(0,self.mode,self.cfg['battery_v'],0,self.sequences['system']),realtime,segment))
        if self._due('linear_motion',now,self.cfg['linear_period_ns']):
            frames.append(ReceivedFrame(ag.MOTION_STATE_ID,ag.encode_motion_state(self.v,self.yaw_rate),realtime,segment))
        return frames

    def send(self,frame):
        if self.closed:raise OSError('plant transport closed')
        if not isinstance(frame,AuthorizedFrame):raise ValueError('owned driver frame required')
        permit=json.loads(frame.permission);now=self.clock.monotonic_ns()
        if frame.can_id not in (ag.MOTION_CMD_ID,ag.CTRL_MODE_ID):raise ValueError('unsupported plant frame')
        self._advance(now)
        if not self.valid and permit['kind']!='zero':raise ValueError('invalid plant cannot move')
        if frame.can_id==ag.CTRL_MODE_ID:
            self.pending_mode=(frame.data[0],now)
        else:
            self.v_cmd,self.w_cmd=ag.decode_motion_cmd(frame.data)
            if not self.cfg.get('accel_limits'):self.v=self.v_cmd;self.yaw_rate=self.w_cmd
        self.record(dict(kind='send',at_ns=now,can_id=frame.can_id,data_hex=frame.data.hex(),permit=permit,generation=frame.generation,ticket=frame.ticket))

    def close(self):self.closed=True
