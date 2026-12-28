"""Independent ANYmal C dynamic environment; public ROS bridge has no task state."""
import argparse, json, os, signal, sys, time
from pathlib import Path
import numpy as np
import rclpy
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'infrastructure/anymal_c_basic_sim'))
from bridge import Bridge, DT, DECIMATION
from moving_target import MovingTarget
from go2_edu_sim.observer import Observer
def tilt(m,d):
    return float(np.degrees(np.arccos(np.clip(d.xmat[m.body('base').id,8],-1,1))))
def main():
    p=argparse.ArgumentParser();p.add_argument('--model',type=Path,required=True);p.add_argument('--record-dir',type=Path,required=True)
    p.add_argument('--run-seconds',type=float,required=True);p.add_argument('--seed',type=int,default=1);p.add_argument('--evaluation-manifest',type=Path);a=p.parse_args()
    if os.environ.get('ROS_LOCALHOST_ONLY')!='1':raise SystemExit('simulation only')
    meta=json.loads(a.evaluation_manifest.read_text()) if a.evaluation_manifest else None
    cfg=meta.get('motion') if meta else None
    if not meta:
        companion=a.model.with_suffix('.motion.json')
        if companion.is_file() and not companion.is_symlink():cfg=json.loads(companion.read_text())
    rclpy.init();b=Bridge(a.model,a.seed);stopping=False
    def stop(*_):
        nonlocal stopping;stopping=True
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    motion=MovingTarget(b.m,b.d,cfg) if cfg else None
    observer=Observer(b.m,meta) if meta else None
    trace=[motion.snapshot(b.d)] if motion else []
    peak=0.;error=None;ticks=0;begin=wall=time.monotonic()
    def after(d):
        nonlocal peak,ticks
        ticks+=1;angle=tilt(b.m,d);peak=max(peak,angle)
        if observer:observer.sample(d,angle)
        if motion and ticks%50==0:trace.append(motion.snapshot(d))
    print('ANYMAL_C_FOLLOW_READY',flush=True)
    try:
        while b.d.time<a.run_seconds and not stopping:
            for _ in range(3):rclpy.spin_once(b,timeout_sec=0)
            def poll():
                rclpy.spin_once(b,timeout_sec=0)
                delay=wall+b.d.time-time.monotonic()
                if delay>0:time.sleep(delay)
            b.update(motion.update if motion else None,after,poll)
            b.publish_state();b.sensors(ticks%50==0)
            target=wall+b.d.time;now=time.monotonic()
            if target>now:time.sleep(target-now)
            elif now-target>.2:wall=now-b.d.time
    except BaseException as e:error=repr(e);raise
    finally:
        b.d.ctrl[:]=0
        try:b.perception.close()
        except Exception as e:error=error or repr(e)
        if motion and float(b.d.time)>trace[-1]['t']+1e-8:trace.append(motion.snapshot(b.d))
        rec=dict(simulation_only=True,profile='anymal_c_basic_follow_v1',physics_s=float(b.d.time),
            wall_s=time.monotonic()-begin,ticks=ticks,peak_tilt=peak,error=error,perception_error=b.perception.error,
            zero_effort=bool(np.all(b.d.ctrl==0)),counters=dict(published=b.counts,accepted_cmd=b.accepted,watchdogs=b.watchdogs,**b.control.stats),final_mode=b.control.mode,final_phase=b.control.phase)
        if observer:rec['physical_evaluation']=observer.result()
        if motion:rec.update(private_follow_trace=trace,private_target_route_length_m=motion.length)
        with (a.record_dir/'follow_receipt.json').open('x') as f:json.dump(rec,f,indent=2,allow_nan=False);f.write('\n')
        b.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
