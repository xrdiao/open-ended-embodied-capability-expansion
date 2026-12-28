"""Bounded simulation wrapper for installed, commissioned portfolio drivers."""
import argparse,json,signal,sys,time
from pathlib import Path
import mujoco as mj
import rclpy
from std_srvs.srv import Trigger
from rclpy.executors import ExternalShutdownException
from ros_domain import atomic_json
ROOT=Path(__file__).resolve().parents[1]/'robots/portfolio'
sys.path.insert(0,str(ROOT))
from arm_server import Arm
from wheel_server import Wheels
from go1_server import Go1
from panda_observation import TidyObservation

class ObservedAloha(Arm):
    """Private outcome observer only; public command and sensor behavior is unchanged."""
    def __init__(self,robot,model,record,meta):
        super().__init__(robot,model)
        fingers=[self.m.jnt_qposadr[self.m.joint(i).id] for i in range(self.m.njnt)
                 if self.m.joint(i).name in ('left/left_finger','left/right_finger','right/left_finger','right/right_finger')]
        self.observation=TidyObservation(self.m,self.d,record,meta,arm_roots=('left/base_link','right/base_link'),
                                         arm_qpos=self.qadr,finger_qpos=fingers)
    def tick(self):
        super().tick()
        if hasattr(self,'observation'):self.observation.sample()

def main():
    p=argparse.ArgumentParser();p.add_argument('--robot',required=True,choices=['aloha','franka_fr3_duo','hello_robot_stretch_3','turtlebot3_burger','unitree_go1']);p.add_argument('--model',required=True);p.add_argument('--record-dir',type=Path,required=True);p.add_argument('--run-seconds',type=float,required=True);p.add_argument('--evaluation-manifest',type=Path);a=p.parse_args()
    if a.evaluation_manifest and a.robot!='aloha':p.error('Private portfolio observer currently supported for ALOHA only')
    meta=json.loads(a.evaluation_manifest.read_text()) if a.evaluation_manifest else None
    arm=a.robot in ('aloha','franka_fr3_duo');go1=a.robot=='unitree_go1';node=None;stopping=False;error=None
    def terminate(*_):
        nonlocal stopping;stopping=True
    rclpy.init()
    from rclpy.signals import uninstall_signal_handlers
    uninstall_signal_handlers();signal.signal(signal.SIGINT,terminate);signal.signal(signal.SIGTERM,terminate)
    try:
        node=ObservedAloha(a.robot,a.model,a.record_dir,meta) if meta is not None else Arm(a.robot,a.model) if arm else Go1(None,a.model) if go1 else Wheels(a.robot,None,a.model)
        data=node.sim.data if go1 else node.d
        if not go1 and hasattr(node,'joints'):
            stock=mj.MjModel.from_xml_path(str(ROOT/'models'/a.robot/'scene.xml'))
            names={stock.joint(i).name for i in range(stock.njnt)}
            node.joints=[j for j in node.joints if node.m.joint(j).name in names]
        print('ROBOT_PORTFOLIO_READY',flush=True);start=time.monotonic()
        while rclpy.ok() and not stopping and data.time<a.run_seconds and time.monotonic()-start<4*a.run_seconds:
            rclpy.spin_once(node,timeout_sec=.05)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    except BaseException as e:error=repr(e);raise
    finally:
        if node is not None:
            if arm:node.hold()
            elif go1:node.service('stop')(None,Trigger.Response());data.ctrl[:]=0
            else:node.stop(None,Trigger.Response());data.ctrl[node.wheels]=0
            if hasattr(node,'observation'):
                try:
                    node.observation.close()
                except Exception as exc:
                    error=error or 'private observation: '+repr(exc)
            if arm and node.camera_streams:node.camera_streams.close()
            elif go1:node.cameras.streams.close()
            elif getattr(node,'perception',None):node.perception.cameras.close()
            atomic_json(a.record_dir/'stop_receipt.json',dict(stopped=True,error=error,sim_s=float(data.time),mode='hold' if arm else 'stop_requested'))
            node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
