"""G1 public SDK2 and ROS2 bridge; private task observation is optional."""
import argparse,sys,time,signal,json
from pathlib import Path
import mujoco as mj
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
RUNTIME=ROOT/'robots/g1'
sys.path.insert(0,str(RUNTIME))
from g1_sim.plant import Plant
from g1_sim.dds import DdsBridge,initialize
from g1_sim.ros import RosBridge
from follow.runtime import FootSafety,ReferenceBodies
from moving_target import MovingTarget,score
from ros_domain import atomic_json
from g1_transfer_observation import TransferObservation
def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--model',type=Path,required=True)
    ap.add_argument('--record-dir',type=Path,required=True)
    ap.add_argument('--run-seconds',type=float,required=True)
    ap.add_argument('--sdk-domain',type=int,required=True)
    ap.add_argument('--evaluation-manifest',type=Path)
    ap.add_argument('--hands',action='store_true')
    a=ap.parse_args()
    p=Plant(a.model,hands=a.hands)
    formal=a.evaluation_manifest is not None
    cfg=json.loads(a.evaluation_manifest.read_text()) if formal else None
    companion=a.model.with_suffix('.motion.json')
    motion_cfg=cfg.get('motion') if formal else (json.loads(companion.read_text()) if companion.is_file() else None)
    motion=MovingTarget(ReferenceBodies(p.m),p.d,motion_cfg) if motion_cfg else None
    obs=FootSafety(p.m,cfg) if formal and motion else None
    transfer=TransferObservation(p.m,cfg) if formal and cfg.get("observer") in ("mobile_transfer_v1","mobile_transfer_v2") else None
    trace=[motion.snapshot(p.d)] if motion else []
    peak=0.;stop=False;error=None;bridge=None
    def request_stop(*_):
        nonlocal stop
        stop=True
    initialize(a.sdk_domain)
    dds=DdsBridge(p)
    try:
        bridge=RosBridge(p)
        # Keep the ROS context alive until the receipt is flushed and the bridge closes.
        from rclpy.signals import uninstall_signal_handlers
        uninstall_signal_handlers()
        signal.signal(signal.SIGINT,request_stop)
        signal.signal(signal.SIGTERM,request_stop)
        print('G1_BASIC_FOLLOW_READY',flush=True)
        wall=time.monotonic()
        while not stop and p.d.time<a.run_seconds:
            with dds.lock:
                bridge.poll()
                if motion:motion.update(p.d,p.m.opt.timestep)
                p.step()
                if transfer:transfer.sample(p.d)
                if obs:
                    obs.sample(p.d)
                    peak=max(peak,float(np.degrees(np.arccos(np.clip(p.d.xmat[obs.pelvis,8],-1,1)))))
                    if p.tick%10==0:trace.append(motion.snapshot(p.d))
                dds.publish();bridge.publish()
            wall=max(wall+p.m.opt.timestep,time.monotonic()-.05)
            time.sleep(max(0,wall-time.monotonic()))
    except Exception as e:
        error=repr(e);raise
    finally:
        if obs and p.d.time>trace[-1]['t']+1e-8:trace.append(motion.snapshot(p.d))
        physical=obs.result() if obs else None
        if obs:
            tail=np.asarray(obs.tail)
            physical.update(terminal_window_samples=len(tail),terminal_speed_max=float(tail[:,0].max()) if len(tail) else None,terminal_angular_speed_max=float(tail[:,1].max()) if len(tail) else None,terminal_tilt_max=float(tail[:,2].max()) if len(tail) else None)
        p.d.ctrl[:]=0;mj.mj_forward(p.m,p.d)
        zero=bool(np.allclose(p.d.actuator_force,0,atol=1e-8))
        receipt=dict(physics_s=float(p.d.time),error=error,zero_effort=zero,final_mode=p.mode)
        if obs:receipt.update(private_follow_trace=trace,private_target_route_length_m=motion.length,physical_evaluation=physical,peak_tilt=peak)
        if transfer:
            physical,metrics=transfer.result()
            from experiment_evaluation import transfer_review
            result=transfer_review(metrics,physical,zero,error)
            receipt.update(physical_evaluation=physical,task_effect=metrics,peak_tilt=physical['peak_tilt_deg'],transfer_evaluation_v2=result)
            atomic_json(a.record_dir/'evaluation.json',dict(**metrics,task_status=result['task_status'],
                safety_status=result['process_safety_status'],physical_evaluation=physical,transfer_evaluation_v2=result))
            atomic_json(a.record_dir/'private_transfer_trace.json',transfer.trace)
        atomic_json(a.record_dir/'follow_receipt.json',receipt)
        if formal and motion:
            metrics=score(trace,cfg['follow_rules'],motion.length)
            safe=zero and not error and not physical['collision_samples'] and not physical['tilt_over_45_samples'] and physical['terminal_window_stable']
            atomic_json(a.record_dir/'evaluation.json',dict(**metrics,safety_status='PASS' if safe else 'FAIL',physical_evaluation=physical,peak_tilt=peak))
        if bridge:bridge.close()
if __name__=='__main__':main()
