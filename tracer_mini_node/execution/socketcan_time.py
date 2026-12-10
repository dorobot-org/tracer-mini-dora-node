"""Pure Linux ancillary decoding and bracketed realtime -> boot-monotonic mapping.

From agilex-hunter-dora-node 61dfbc7 (agilex_hunter_node/execution/socketcan_time.py), unchanged.
"""
from dataclasses import dataclass
import struct
from .source_time import ClockMapper, ClockSegment, uint


@dataclass(frozen=True)
class ReceivedFrame:
    can_id: int
    data: bytes
    realtime_ns: int | None
    mapping_id: str | None
    flags: int = 0

    def __post_init__(self):
        object.__setattr__(self,'data',bytes(self.data))


def parse_ancillary(ancillary):
    """SO_TIMESTAMPNS / SO_TIMESTAMP on 64-bit Linux; duplicates fail closed."""
    found=[]
    try:
        for level,kind,raw in ancillary:
            if level!=1 or kind not in (29,35,63,64):continue
            if len(raw)!=16:return None
            sec,part=struct.unpack('=qq',raw)
            scale=1000 if kind in (29,63) else 1
            if sec<0 or not 0<=part<1_000_000_000//scale:return None
            found.append(uint(sec*1_000_000_000+part*scale))
        return found[0] if len(found)==1 else None
    except (ValueError,TypeError,struct.error,OverflowError):return None


class TimestampMapper:
    def __init__(self,boot_id,*,latency_bound_ns,max_bracket_ns,max_segments):
        self.boot_id=boot_id;self.latency=latency_bound_ns
        if latency_bound_ns is not None:uint(latency_bound_ns)
        if not uint(max_bracket_ns) or type(max_segments) is not int or not 1<=max_segments<=65536:raise ValueError('bounded clock policy')
        self.max_bracket=max_bracket_ns;self.max_segments=max_segments
        self.mapper=ClockMapper();self.previous=None;self.ids=[];self.sequence=0;self.generation=0

    def invalidate(self):
        for key in self.ids:self.mapper.invalidate(key)
        self.ids=[];self.previous=None;self.generation+=1

    def observe_bracket(self,mono_before,realtime,mono_after):
        for n in (mono_before,realtime,mono_after):uint(n)
        if mono_after<mono_before or mono_after-mono_before>self.max_bracket:
            self.invalidate();return None
        current=(mono_before,realtime,mono_after)
        old=self.previous
        low,high=mono_before-realtime,mono_after-realtime
        if old and (mono_before<old[2] or realtime<old[1] or high<old[0]-old[1] or low>old[2]-old[1]):
            self.invalidate();old=None
        self.previous=current;self.sequence+=1;key=f'can-clock-{self.generation}-{self.sequence}'
        segment=ClockSegment(key,self.boot_id,old[1] if old else realtime,realtime,
                             min(low,old[0]-old[1]) if old else low,max(high,old[2]-old[1]) if old else high)
        # Retain only a bounded window. Expired mappings cannot validate queued frames.
        if len(self.ids)>=self.max_segments:self.mapper.invalidate(self.ids.pop(0))
        self.mapper.add_segment(segment);self.ids.append(key)
        # ClockMapper's internal dictionary is bounded too; no stale mapping cache.
        live=set(self.ids)
        self.mapper._segments={k:v for k,v in self.mapper._segments.items() if k in live}
        self.mapper._invalid.intersection_update(live)
        return key

    def sample_time(self,realtime_ns,mapping_id):
        if realtime_ns is None or mapping_id is None:return None
        return self.mapper.sample_time(realtime_ns,mapping_id=mapping_id,latency_bound_ns=self.latency)
