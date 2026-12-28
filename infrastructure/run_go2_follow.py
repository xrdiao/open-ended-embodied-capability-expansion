"""Native SDK2 dynamic scene wrapper. Reuses the commissioned Plant and Bridge."""
import argparse,json,os,signal,sys,time
from pathlib import Path
import numpy as np
import mujoco
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'infrastructure/go2_edu_sim'))
from plant import Plant,RECORD,DT
from bridge import Bridge,ChannelFactoryInitialize,v
from observer import Observer
from moving_target import MovingTarget

def main():
    a=argparse.ArgumentParser()
    a.add_argument('--model',type=Path,required=True);a.add_argument('--record-dir',type=Path,required=True)
    a.add_argument('--run-seconds',type=float,required=True);a.add_argument('--seed',type=int,default=1)
    a.add_argument('--evaluation-manifest',type=Path);x=a.parse_args()
    domain=int(os.environ['ROS_DOMAIN_ID'])
    if not 100<=domain<=220:raise SystemExit('simulation only: local domain 100..220')
    meta=json.loads(x.evaluation_manifest.read_text()) if x.evaluation_manifest else None
    p=Plant(mujoco.MjModel.from_xml_path(str(x.model)),RECORD/'assets/go2_policy.onnx',x.seed)
    motion_cfg=meta.get('motion') if meta is not None else None
    if meta is None:
        companion=x.model.with_suffix('.motion.json')
        if companion.is_file() and not companion.is_symlink():motion_cfg=json.loads(companion.read_text())
    motion=MovingTarget(p.m,p.d,motion_cfg) if motion_cfg else None
    observer=Observer(p.m,meta) if meta else None
    ChannelFactoryInitialize(domain,'lo')
    b=Bridge(p,domain);stopping=False
    def stop(*_):
        nonlocal stopping;stopping=True
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    begin=wall=time.monotonic();error=None;path=[];follow=[motion.snapshot(p.d)] if motion else []
    print('GO2_EDU_SIM_READY',flush=True)
    try:
        while p.d.time<x.run_seconds and not stopping:
            with b.lock:
                if motion:motion.update(p.d,DT)
                p.step(b.clear());tick=p.ticks
                if observer:observer.sample(p.d,p.tilt(),p.phase,p.mode)
                low,high=b.snapshot(tick%10==0)
                if tick%50==0:
                    b.perception.offer(p.d)
                    path.append({'t':round(float(p.d.time),3),'pos':v(p.d.qpos[:3]),'tilt':p.tilt(),'phase':p.phase,'mode':p.mode})
                    if motion:follow.append(motion.snapshot(p.d))
            b.publish(low,high,tick)
            target=wall+p.d.time;now=time.monotonic()
            if target>now:time.sleep(target-now)
            elif now-target>.2:wall=now-p.d.time
    except BaseException as ex:error=repr(ex);raise
    finally:
        with b.lock:p.d.ctrl[:]=0
        b.perception.close()
        if motion and float(p.d.time)>follow[-1]['t']+1e-8:follow.append(motion.snapshot(p.d))
        rec=dict(simulation_only=True,domain=domain,physics_s=float(p.d.time),wall_s=time.monotonic()-begin,ticks=p.ticks,
            peak_tilt=p.peak_tilt,plant_error=p.error,error=error,perception_error=b.perception.fail,counters=p.counters|b.count,
            final_phase=p.phase,final_mode=p.mode,zero_effort=bool(np.all(p.d.ctrl==0)),private_trajectory=path)
        if observer:
            rec['physical_evaluation']=observer.result()
            rec['full_telemetry']=observer.save_telemetry(x.record_dir/'full_telemetry.npz')
            from experiment_evaluation import go2_safety_review
            rec['safety_evaluation_v2']=go2_safety_review(rec)
        if motion:rec.update(private_follow_trace=follow,private_target_route_length_m=motion.length)
        with (x.record_dir/'sdk_receipt.json').open('x') as f:json.dump(rec,f,indent=2,allow_nan=False);f.write('\n')
if __name__=='__main__':main()
