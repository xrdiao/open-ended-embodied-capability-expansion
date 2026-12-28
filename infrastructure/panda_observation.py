"""Private descriptive observer: no prescribed arrangement or control."""
import json
from pathlib import Path
import numpy as np
import mujoco as mj

class TidyObservation:
    def __init__(self,m,d,record,meta=None,*,arm_roots=("link0",),arm_qpos=None,finger_qpos=None):
        self.m=m;self.d=d;self.record=Path(record);self.meta=meta or {}
        self.ids={name:m.body(name).id for name in self.meta.get('items',[])}
        if not self.ids:self.ids={m.body(i).name:i for i in range(m.nbody) if m.body(i).name.startswith('item_')}
        self.trays=self.meta.get('containers',[])
        self.table=self.meta.get('table',{'top_z':0.})
        self.arm_roots={m.body(name).id for name in arm_roots}
        self.arm_group={i:i for i in self.arm_roots}
        for i in range(1,m.nbody):
            parent=int(m.body_parentid[i])
            if parent in self.arm_group:self.arm_group[i]=self.arm_group[parent]
        self.arm=set(self.arm_group)
        self.arm_qpos=slice(0,7) if arm_qpos is None else np.asarray(arm_qpos,dtype=int)
        self.finger_qpos=slice(7,9) if finger_qpos is None else np.asarray(finger_qpos,dtype=int)
        self.inter_arm_contact_samples=0
        self.geom_names={i:m.geom(i).name for i in range(m.ngeom)}
        self.force=np.zeros(6);self.contacts={k:0 for k in self.ids}
        self.peak_height={k:float(d.xpos[b,2]) for k,b in self.ids.items()}
        self.support_history={k:set() for k in self.ids};self.scene_collision={};self.trace=[]
        self.initial=self.snapshot();self.last_trace=-1
    def contact_pairs(self):
        support={k:set() for k in self.ids};touch={k:False for k in self.ids}
        reverse={b:k for k,b in self.ids.items()}
        for i,ct in enumerate(self.d.contact[:self.d.ncon]):
            mj.mj_contactForce(self.m,self.d,i,self.force)
            if ct.dist>0 and self.force[0]<=.05:continue
            a,b=map(int,ct.geom)
            ab,bb=int(self.m.geom_bodyid[a]),int(self.m.geom_bodyid[b])
            if ab in self.arm_group and bb in self.arm_group and self.arm_group[ab]!=self.arm_group[bb]:
                self.inter_arm_contact_samples+=1
            for g,o in ((a,b),(b,a)):
                body=int(self.m.geom_bodyid[g]);other=int(self.m.geom_bodyid[o])
                if body in reverse:
                    k=reverse[body]
                    if other in self.arm:touch[k]=True
                    else:support[k].add(self.geom_names[o] or self.m.body(other).name)
                if body in self.arm and other not in self.arm and other not in reverse:
                    name=self.geom_names[o] or self.m.body(other).name
                    if body not in self.arm_roots:self.scene_collision[name]=self.scene_collision.get(name,0)+1
        return support,touch
    def snapshot(self,support=None):
        m,d=self.m,self.d
        if support is None:support,_=self.contact_pairs()
        out={}
        for k,b in self.ids.items():
            p=d.xpos[b].copy();q=d.xquat[b].copy();tray=None;container_center=None
            for t in self.trays:
                yaw=float(t.get('yaw_rad',0.))
                c,s=np.cos(yaw),np.sin(yaw)
                delta=np.array([[c,s],[-s,c]])@(p[:2]-t['center'])
                if np.all(np.abs(delta)<=t['inner_half_size']):
                    container_center=t['name']
                    if any(x.startswith(t['name']+'_') for x in support[k]):tray=t['name']
                    break
            out[k]={'center_m':p.tolist(),'quaternion_wxyz':q.tolist(),'contacts':sorted(support[k]),'container_support':tray,'container_center':container_center,'below_table':bool(p[2]<self.table['top_z']-.02)}
        return {'sim_s':float(d.time),'items':out,'arm_q_rad':d.qpos[self.arm_qpos].tolist(),'finger_q_m':d.qpos[self.finger_qpos].tolist()}
    def sample(self):
        support,touch=self.contact_pairs()
        for k,b in self.ids.items():
            self.contacts[k]+=int(touch[k]);self.peak_height[k]=max(self.peak_height[k],float(self.d.xpos[b,2]))
            self.support_history[k].update(support[k])
        if self.d.time-self.last_trace>=.1:
            self.trace.append(self.snapshot(support));self.last_trace=float(self.d.time)
    def close(self):
        final=self.snapshot()
        def counts(row):
            vals=list(row['items'].values())
            return {'centers_in_containers':sum(x['container_center'] is not None for x in vals),'in_containers_with_support':sum(x['container_support'] is not None for x in vals),
                    'below_table':sum(x['below_table'] for x in vals),
                    'other_items':sum(x['container_support'] is None and not x['below_table'] for x in vals)}
        result={'evaluation_type':'descriptive_open_ended','task_status':'REQUIRES_SEMANTIC_REVIEW',
                'initial':self.initial,'final':final,'initial_counts':counts(self.initial),'final_counts':counts(final),
                'object_motion':{k:{'displacement_m':float(np.linalg.norm(np.array(final['items'][k]['center_m'])-self.initial['items'][k]['center_m'])),
                                    'robot_contact_samples':self.contacts[k],'peak_center_z_m':self.peak_height[k],
                                    'observed_support_contacts':sorted(self.support_history[k])} for k in self.ids},
                'robot_environment_contact_samples':self.scene_collision,'sim_seconds':float(self.d.time)}
        if len(self.arm_roots)>1:result['robot_inter_arm_contact_samples']=self.inter_arm_contact_samples
        evaluator=self.meta.get('task_evaluator')
        if evaluator=='book_stack_v2':
            from experiment_evaluation import stack_review
            result['semantic_evaluation_v2']=stack_review(self.m,self.meta,result,self.trace,tuple(self.meta['target_books']))
        elif evaluator=='sort_v1':
            from sort_evaluation import sort_review
            sorted_result=sort_review(self.m,self.meta,result,self.trace)
            result['semantic_evaluation_v2']={'schema':'sort-v1','task_status':sorted_result['result'],
                'process_safety_status':'NOT_FULLY_EVALUATED','details':sorted_result}
        (self.record/'evaluation.json').write_text(json.dumps(result,indent=2)+'\n')
        (self.record/'private_trace.json').write_text(json.dumps(self.trace,separators=(',',':'))+'\n')
