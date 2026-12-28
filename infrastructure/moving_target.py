"""Private moving environment and offline follow scoring. No robot control."""
import math
import numpy as np
from scipy.interpolate import PchipInterpolator

class MovingTarget:
    def __init__(self,model,data,cfg):
        self.body=model.body(cfg['body']).id;self.mocap=int(model.body_mocapid[self.body])
        if self.mocap<0:raise ValueError('target must be a mocap body')
        self.base=model.body('base').id
        p=np.asarray(cfg['points'],float)
        if p.ndim!=2 or p.shape[1]!=2 or len(p)<2 or len(p)>256 or not np.isfinite(p).all():raise ValueError('invalid target path')
        u=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]
        if np.any(np.diff(u)<.05):raise ValueError('duplicate target points')
        curve=PchipInterpolator(u,p,axis=0)
        us=np.linspace(0,u[-1],max(2000,100*len(p)))
        self.xy=curve(us);self.s=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(self.xy,axis=0),axis=1))]
        self.length=float(self.s[-1]);self.progress=0.;self.near_s=0.;self.started=None;self.pause_left=0.;self.paused=False
        self.activation_distance=float(cfg['activation_distance_m']);self.activation_hold=float(cfg['activation_hold_s'])
        self.speed=float(cfg['speed_mps']);self.pause_at=float(cfg.get('pause_fraction',.5))*self.length;self.pause_s=float(cfg.get('pause_s',0.))
        if not (0.3<=self.activation_distance<=10 and 0<=self.activation_hold<=30 and .03<=self.speed<=.65 and 0<=self.pause_at<=self.length and 0<=self.pause_s<=60):raise ValueError('invalid target dynamics')
        if not np.allclose(data.mocap_pos[self.mocap,:2],p[0],atol=1e-6):raise ValueError('target initial pose mismatch')
    def update(self,d,dt):
        if self.started is None:
            near=np.linalg.norm(d.xpos[self.base,:2]-self.xy[0])<=self.activation_distance
            self.near_s=self.near_s+dt if near else 0.
            if self.near_s>=self.activation_hold:self.started=float(d.time)
        if self.started is None or self.progress>=self.length:return
        if self.pause_left>0:
            self.pause_left=max(0.,self.pause_left-dt);return
        if not self.paused and self.progress>=self.pause_at:
            self.paused=True;self.pause_left=self.pause_s;return
        # After activation, the environment evolves independently of robot behavior.
        v=self.speed*(.9+.22*math.sin(.48*(float(d.time)-self.started)))
        v=min(v,max(.045, .06+.5*self.progress),max(.045,.06+.5*(self.length-self.progress)))
        self.progress=min(self.length,self.progress+v*dt)
        d.mocap_pos[self.mocap,:2]=[np.interp(self.progress,self.s,self.xy[:,i]) for i in range(2)]
    def snapshot(self,d):
        return dict(t=float(d.time),robot_xy=d.xpos[self.base,:2].tolist(),
            target_xy=d.xpos[self.body,:2].tolist(),progress_m=float(self.progress),
            target_started=self.started is not None,target_finished=self.progress>=self.length)

def score(trace,rule,length):
    """Outcome only. The robot never receives this scorer, phase, or trajectory."""
    if len(trace)<2:return dict(task_status='FAIL',target_finished=False,coverage=0.,terminal_hold_s=0.)
    near_dist=0.;total_dist=0.;terminal_hold=0.;best_hold=0.;closest=float('inf')
    for a,b in zip(trace,trace[1:]):
        dt=b['t']-a['t']
        if not 0<dt<=.11:raise ValueError('invalid sample interval')
        delta=b['progress_m']-a['progress_m']
        if delta< -1e-8:raise ValueError('nonmonotonic target motion')
        d=float(np.linalg.norm(np.asarray(b['robot_xy'])-b['target_xy']))
        closest=min(closest,d)
        if delta>0:
            total_dist+=delta
            if d<=rule['tracking_radius_m']:near_dist+=delta
        if a['target_finished'] and b['target_finished'] and d<=rule['terminal_radius_m']:
            terminal_hold+=dt;best_hold=max(best_hold,terminal_hold)
        else:terminal_hold=0.
    coverage=near_dist/max(total_dist,1e-12)
    finished=bool(trace[-1]['target_finished'] and total_dist>=length-.02)
    passed=finished and coverage>=rule['minimum_distance_coverage'] and best_hold>=rule['terminal_hold_s']
    return dict(task_status='PASS' if passed else 'PARTIAL' if total_dist>.02 and near_dist>.02 else 'FAIL',
        target_started=bool(trace[-1]['target_started']),target_finished=finished,
        target_distance_m=total_dist,tracked_distance_m=near_dist,coverage=coverage,
        terminal_hold_s=best_hold,closest_distance_m=closest,terminal_distance_m=float(np.linalg.norm(np.asarray(trace[-1]['robot_xy'])-trace[-1]['target_xy'])))
