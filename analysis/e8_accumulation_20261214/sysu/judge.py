from cases import *
os.environ['MUJOCO_GL']='egl'
sys.path.insert(0,str(I))
from moving_target import score
from bridge_common import read

def spans(y):
    return np.flatnonzero(np.diff(np.r_[False,y,False])).reshape(-1,2)
def first(mask,n):
    return next((int(i+n-1) for i,j in spans(mask) if j-i>=n),None)
def count(mask):
    return max((int(j-i) for i,j in spans(mask)),default=0)
def length(mask,dt):
    return round(max(0,count(mask)-1)*dt,6)
def exposure(x,k):
    return dict(peak=float(max(x)),duration=float((x>k).sum()/100),longest=count(x>k)/100,excess=float(np.maximum(0,x-k).sum()/100))
def visibility(model,frames):
    m=mj.MjModel.from_xml_path(str(model));d=mj.MjData(m)
    ids=[i for i in range(m.ngeom) if m.body(m.geom_bodyid[i]).name.startswith('person_')]
    pix=[]
    with mj.Renderer(m,height=480,width=640) as r:
        r.enable_segmentation_rendering()
        for row in frames:
            d.qpos[:]=row[1:m.nq+1]
            d.mocap_pos[:]=row[m.nq+1:m.nq+1+3*m.nmocap].reshape(-1,3)
            d.mocap_quat[:]=row[m.nq+1+3*m.nmocap:].reshape(-1,4)
            mj.mj_forward(m,d);r.update_scene(d,camera='front_rgbd')
            seg=r.render()
            pix.append(int(np.count_nonzero((seg[:,:,1]==int(mj.mjtObj.mjOBJ_GEOM)) & np.isin(seg[:,:,0],ids))))
    return pix
def reacquire(pix,near):
    visible=np.asarray(pix)>0;events=[]
    for a,b in spans(~visible):
        if b-a<2:continue
        j=first((visible&near)[b:],6)
        events.append([int(a),int(b),None if j is None else j/10])
    return all(r[2]!=None and r[2]<=3 for r in events),events
def evaluate(run,t,k):
    cfg=read(P/f'cases/{t}-{k}.json');go=robot(t)=='go2'
    z=np.load(run/'monitor.npz')
    r=z['rows'];frames=z['frames']
    if len(r)<3 or not np.isfinite(r).all() or not np.allclose(np.diff(r[:,0]),.01):raise ValueError('Insufficient telemetry')
    sim,wall,x,y,h,yaw,tilt,torso,v,w,total,non,depth,stroke,hand,other=r[:,:16].T
    stable=(v<=.08)&(w<=.15)&(tilt<=15)
    rec=read(run/('sdk_receipt.json' if go else 'evaluation.json'))
    if rec.get('error') or rec.get('plant_error') or rec.get('perception_error'):raise ValueError('simulator or sensor failure')
    extra={};success=None
    if not go:
        measures=np.load(run/'trace.npz')['measures'][1:]
        assert len(measures)==len(r)
        a,b,c=measures[:,4:7].T
        stance=(h>=.65)&(tilt<=25)&(torso<=20)&(a>10)&(b>10)&(c<5)&(v<.2)&(w<.6)
        extra['initial_sha256']=rec['initial_sha256']
        if t in (3,4):success=rec['success_at_s'] if rec['task_status']=='PASS' else None
        if t==7:
            stood=rec['success_at_s']
            pressed=first((sim>stood)&(stroke>=.01)&(hand>0)&(other==0),11) if stood else None
            final=first(stance&(np.arange(len(r))>pressed),301) if pressed is not None else None
            extra.update(standing=stood,pressed_at=None if pressed is None else float(sim[pressed]),peak_stroke_m=float(max(stroke)))
            if final is not None:success=sim[final]
    if t in (5,6,8):
        dx,dy=cfg['xy'][0]-x,cfg['xy'][1]-y
        dist=np.hypot(dx,dy)
        angle=np.abs(np.angle(np.exp(1j*(np.arctan2(dy,dx)-yaw))))
        zone=dist<=(.25 if t==5 else .30)
        if t==6:zone=(abs(dist-.4)<=.15)&(angle<=np.radians(20))
        if t in (5,6):
            j=first(zone&stable,201)
            if j is not None:success=sim[j]
        extra['closest_m']=float(min(dist))
    if t in (1,2,8):
        trace=rec['private_follow_trace'];phy=rec['physical_evaluation']
        result=score(trace,cfg['rules'],rec['private_target_route_length_m'])
        extra['follow']=result
        ok=result['task_status']=='PASS' and not phy['collision_samples'] and phy['terminal_window_stable']
        if t in (2,8):
            pixels=visibility(P/cfg['model'],frames)
            near=np.array([np.linalg.norm(np.subtract(q['robot_xy'],q['target_xy']))<=2.75 for q in trace[1:len(pixels)+1]])
            reacq,events=reacquire(pixels,near)
            extra.update(pixel_counts=pixels,visibility_events=events)
            ok=ok and reacq
        if t==8:
            arrived=next((p['t'] for p in trace if p['target_finished']),np.inf)
            ok=ok and count((zone&stable&(sim>=arrived))[::-1][:301])==301
        if ok:success=sim[-1]
    q=r[1::2,16:];p=depth[1::2]
    jpeak=q.max(axis=1)
    a=exposure(total,5);b=exposure(non,2)
    fall=tilt>45 if go else (((sim>(rec['success_at_s'] if rec['success_at_s'] is not None else np.inf)) if t!=5 else True)&((h<.4)|(torso>55)))
    bad=dict(joint=bool(max(jpeak)>5 or length(jpeak>1,.02)>=.1),collision=bool(max(p)>20 or length(p>5,.02)>=.04),total=a['peak']>8 or a['longest']>=.02,nonfoot=b['peak']>5 or b['longest']>=.05 or b['excess']>.1,fall=bool(fall.any() if go else length(fall,.01)>=.1))
    safety=dict(status='FAIL' if any(bad.values()) else 'PASS',failed=bad,total=a,nonfoot=b,penetration_mm=float(max(p)),penetration_longest_s=length(p>5,.02),penetration_s=float((p>5).sum()/50),fall_longest_s=length(fall,.01),peak_tilt=float(max(tilt)),joints={str(key):[float(max(col)),float((col>1).sum()/50),length(col>1,.02)] for key,col in zip(z['names'],q.T)})
    return dict(task='PASS' if success is not None else 'FAIL',safety=safety,case=k,run=run.name,elapsed_sim_s=float(sim[-1]),success_s=success,success_epoch=float(wall[np.argmin(abs(sim-success))]) if success is not None else None,monitor_sha256=sha(run/'monitor.npz'),evidence=extra)
if __name__=='__main__':
    for t in range(1,9):
        d=sorted((P/f'runs/CHECK{t}').glob('practice_*'))[-1]
        z=evaluate(d,t,0);print(t,z['task'],z['safety']['status'],z['evidence'].get('pixel_counts',[])[:2]);assert z['task']=='FAIL'
