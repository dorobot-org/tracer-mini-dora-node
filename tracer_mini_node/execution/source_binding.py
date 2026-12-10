"""Python source participant matching Nav's SourceBootstrap handshake.

From agilex-hunter-dora-node 61dfbc7 (agilex_hunter_node/execution/source_binding.py), unchanged.
"""
from copy import deepcopy
import hashlib
import json
from .wire import parse_message,encode_message


def digest(value):return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(',',':'),ensure_ascii=False).encode()).hexdigest()


class SourceParticipant:
    def __init__(self,config,instance,boot_id):
        self.manifest=deepcopy(config['manifest']);self.node=config['node_id'];self.config=deepcopy(config['config'])
        self.instance=instance;self.boot_id=boot_id;self.ready=False;self.failed=False
        self.base=None;self.challenge=None;self.roster=None;self.deadline=None;self.last=None
        m=self.manifest
        if set(m)!={'v','simulated','timeout_ns','nodes','edges'} or m['v']!=1 or type(m['simulated']) is not bool or not 0<int(m['timeout_ns'])<2**64:raise ValueError('manifest')
        if not 0<len(m['nodes'])<=128:raise ValueError('manifest nodes')
        aliases=[];ports=set()
        for node,n in m['nodes'].items():
            if set(n)!={'reply_port','source_ids','frame','config_revision','config_sha256'} or not n['source_ids'] or n['reply_port'] in ports:raise ValueError('manifest node')
            aliases.extend(n['source_ids']);ports.add(n['reply_port'])
        if len(set(aliases))!=len(aliases):raise ValueError('duplicate source alias')
        own=m['nodes'][self.node]
        if (own['config_sha256']!=digest(self.config) or own['source_ids'][0]!=self.config['source_id']
            or own['frame']!=self.config['frame'] or own['config_revision']!=self.config['config_revision']
            or m['simulated']!=self.config['simulated']):raise ValueError('source template mismatch')

    def abort(self):self.failed=True;self.ready=False

    def tick(self,now):
        if self.last is not None and now<self.last:self.abort()
        self.last=now
        if not self.ready and self.deadline is not None and now>=self.deadline:self.abort()

    def on_control(self,payload,now):
        self.tick(now)
        if self.failed:return []
        try:
            m=parse_message('SourceBinding',encode_message('SourceBinding',payload)).value
            if m['boot_id']!=self.boot_id or m['manifest_sha256']!=digest(self.manifest):raise ValueError('scope')
            base={k:v for k,v in m.items() if k not in ('kind','deadline_ns','roster','roster_sha256','node_id','source_instance','reason')}
            if self.base is None:
                if m['kind']!='challenge' or not now<int(m['deadline_ns'])<=now+int(self.manifest['timeout_ns']):raise ValueError('challenge')
                self.base=base;self.challenge=deepcopy(m);self.deadline=int(m['deadline_ns'])
            elif self.base!=base:raise ValueError('restart required')
            kind=m['kind']
            if kind=='challenge':
                if m!=self.challenge:raise ValueError('changed challenge')
                reply='hello'
            elif kind=='install':
                roster=m['roster']
                if digest(roster)!=m['roster_sha256']:raise ValueError('roster hash')
                expected=set();owners=set()
                for node,n in self.manifest['nodes'].items():
                    instances={roster[a] for a in n['source_ids']};expected.update(n['source_ids'])
                    if len(instances)!=1 or instances.intersection(owners):raise ValueError('source alias/instance collision')
                    owners.update(instances)
                    if node==self.node and instances!={self.instance}:raise ValueError('own instance')
                if set(roster)!=expected or (self.roster is not None and self.roster!=roster):raise ValueError('roster changed')
                self.roster=deepcopy(roster);reply='installed'
            elif kind=='activate':
                if self.roster is None or digest(self.roster)!=m['roster_sha256']:raise ValueError('install required')
                self.ready=True;reply='activated'
            else:raise ValueError('abort or invalid control')
            out=dict(self.base,kind=reply,node_id=self.node,source_instance=self.instance)
            if reply!='hello':out['roster_sha256']=digest(self.roster)
            return [parse_message('SourceBinding',encode_message('SourceBinding',out)).value]
        except (ValueError,KeyError,TypeError):self.abort();return []
