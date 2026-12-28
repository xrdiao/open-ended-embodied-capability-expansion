"""Commissioned Panda adapter + fixed RGB-D workstation and private observer."""
import argparse,json,sys,time,signal
from pathlib import Path
import rclpy
from rclpy.executors import ExternalShutdownException
import mujoco as mj
ROOT=Path(__file__).resolve().parents[1]
RUNTIME=ROOT/'robots/portfolio'
sys.path.insert(0,str(RUNTIME))
import arm_server
from stretch_perception import CameraStreams
from panda_observation import TidyObservation
from ros_domain import atomic_json

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--model',type=Path,required=True);ap.add_argument('--record-dir',type=Path,required=True)
    ap.add_argument('--run-seconds',type=float,required=True);ap.add_argument('--evaluation-manifest',type=Path)
    a=ap.parse_args()
    meta=json.loads(a.evaluation_manifest.read_text()) if a.evaluation_manifest else None
    class WorkcellArm(arm_server.Arm):
        def __init__(self):
            super().__init__('franka_emika_panda',str(a.model))
            self.cameras=tuple(self.m.camera(i).name for i in range(self.m.ncam))
            self.camera_streams=CameraStreams(self,[(name+('_depth' if depth else ''),name,depth) for name in self.cameras for depth in (False,True)],period=.5,size=(640,480))
            self.observation=TidyObservation(self.m,self.d,a.record_dir,meta)
            self.last_status=0.
        def tick(self):
            super().tick()
            if hasattr(self,'observation'):
                self.observation.sample()
                now=time.monotonic()
                if now-self.last_status>=.5:
                    atomic_json(a.record_dir/'driver_status.json',{'state':'running','sim_s':float(self.d.time),'mode':self.mode,'accepted':self.accepted,'rejected':self.rejected})
                    self.last_status=now
        def picture(self,label):
            renderer=mj.Renderer(self.m,height=480,width=640)
            try:
                from PIL import Image
                for name in self.cameras:
                    renderer.update_scene(self.d,camera=name)
                    Image.fromarray(renderer.render()).save(a.record_dir/f'{label}_{name}.png')
            finally:renderer.close()
    rclpy.init();node=None;stop=False;error=None
    def terminate(*_):
        nonlocal stop
        stop=True
    from rclpy.signals import uninstall_signal_handlers
    uninstall_signal_handlers()
    signal.signal(signal.SIGINT,terminate);signal.signal(signal.SIGTERM,terminate)
    try:
        node=WorkcellArm()
        node.picture('initial')
        print('PANDA_TIDY_READY',flush=True)
        wall=time.monotonic()
        while rclpy.ok() and not stop and node.d.time<a.run_seconds and time.monotonic()-wall<4*a.run_seconds:
            rclpy.spin_once(node,timeout_sec=.05)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    except Exception as exc:error=repr(exc);raise
    finally:
        if node:
            node.hold()
            node.observation.close()
            node.picture('final')
            atomic_json(a.record_dir/'driver_status.json',{'state':'stopped','sim_s':float(node.d.time),'mode':node.mode,'accepted':node.accepted,'rejected':node.rejected,'error':error})
            atomic_json(a.record_dir/'stop_receipt.json',{'stopped':True,'mode':'hold','error':error,'sim_s':float(node.d.time)})
            if node.camera_streams:node.camera_streams.close()
            node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
