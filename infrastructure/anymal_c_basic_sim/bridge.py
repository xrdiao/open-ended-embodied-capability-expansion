"""ROS 2 simulation adapter, not the ANYbotics Research software or API."""
import argparse, copy, json, math, os, queue, signal, sys, threading, time
from array import array
from pathlib import Path
import mujoco
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as SENSOR
from geometry_msgs.msg import Twist, PointStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, CameraInfo, Imu, JointState, PointCloud2, PointField
from tf2_msgs.msg import TFMessage
from rosgraph_msgs.msg import Clock
from std_srvs.srv import Trigger
from std_msgs.msg import Float64MultiArray, String
from control_msgs.msg import DynamicJointState, InterfaceValue
from builtin_interfaces.msg import Time

ROOT=Path(__file__).resolve().parents[2]
RECORD=ROOT/'robots/anymal_c'
sys.path.insert(0,str(RECORD/'vendor'))
sys.path.insert(0,str(ROOT/'infrastructure'))
from anymal_plant import AnyMalPlant
from anymal_core import ObsBuilder, OnnxPolicy, MJ_ORDER, DEFAULT_Q_MJ
from onboard import ContactEstimator, feet, foot_forces, DT, DECIMATION
from phase0_sensors import transform, OPTICAL
from prepare_model import CAMS
from basic_control import BasicControl

W,H=640,480
RANGE=30.
def stamp(t):
    ns=round(float(t)*1e9)
    return Time(sec=ns//10**9,nanosec=ns%10**9)
def put(obj, fields, values):
    for k,v in zip(fields,values):setattr(obj,k,float(v))
def mat(q):
    a=np.empty(9);mujoco.mju_quat2Mat(a,q)
    return a.reshape(3,3)
def image(t,frame,encoding,a,step):
    msg=Image();msg.header.stamp=t;msg.header.frame_id=frame
    msg.width=W;msg.height=H;msg.encoding=encoding;msg.step=step;msg.is_bigendian=False
    msg.data=array('B',a.tobytes());return msg

class Perception:
    """Asynchronous physical sensor rendering, no target labels or scene metadata."""
    def __init__(self,m):
        self.m=m;self.pending=queue.Queue(maxsize=1);self.ready=queue.Queue(maxsize=1)
        self.quit=threading.Event();self.error=None
        self.t=threading.Thread(target=self.run,daemon=True);self.t.start()
    def offer(self,d,cams,scan):
        if self.pending.empty():
            try:self.pending.put_nowait((copy.copy(d),cams,scan))
            except queue.Full:pass
    def run(self):
        r=None
        try:
            r=mujoco.Renderer(self.m,height=H,width=W)
            az,el=np.meshgrid(np.deg2rad(np.arange(-180,180,2)),np.deg2rad(np.linspace(-15,15,16)))
            rays=np.ascontiguousarray(np.stack([np.cos(el)*np.cos(az),np.cos(el)*np.sin(az),np.sin(el)],axis=-1).reshape(-1,3))
            dist=np.empty(len(rays));ids=np.empty(len(rays),np.int32)
            groups=np.array([1,1,0,0,1,1],np.uint8)
            site=self.m.site('lidar_mount').id;far=self.m.vis.map.zfar*self.m.stat.extent
            while not self.quit.is_set():
                try:d,cams,scan=self.pending.get(timeout=.1)
                except queue.Empty:continue
                t=stamp(d.time);frames={}
                for cam in cams:
                    r.update_scene(d,camera=cam)
                    r.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW]=0
                    frame=cam+'_optical'
                    f=H/(2*math.tan(math.radians(float(self.m.cam_fovy[self.m.camera(cam).id]))/2))
                    info=CameraInfo();info.header.stamp=t;info.header.frame_id=frame
                    info.width=W;info.height=H;info.distortion_model='plumb_bob';info.d=[0.]*5
                    cx=(W-1)/2;cy=(H-1)/2
                    info.k=[f,0.,cx,0.,f,cy,0.,0.,1.];info.r=[1.,0.,0.,0.,1.,0.,0.,0.,1.]
                    info.p=[f,0.,cx,0.,0.,f,cy,0.,0.,0.,1.,0.]
                    if cam.endswith('_depth'):
                        r.enable_depth_rendering()
                        a=r.render().astype('<f4',copy=True)
                        a[(a>=far*(1-1e-6))|~np.isfinite(a)]=np.nan
                        msg=image(t,frame,'32FC1',a,W*4)
                    else:
                        r.disable_depth_rendering();a=r.render().copy();msg=image(t,frame,'rgb8',a,W*3)
                    frames[cam]=(msg,info)
                cloud=None
                if scan:
                    R=d.site_xmat[site].reshape(3,3);vec=np.ascontiguousarray(rays@R.T).ravel()
                    mujoco.mj_multiRay(self.m,d,d.site_xpos[site],vec,groups,1,self.m.body('base').id,ids,dist,len(rays),RANGE)
                    ok=(dist>=.15)&(dist<=RANGE)&(ids>=0)
                    xyz=np.ascontiguousarray(rays[ok]*dist[ok,None],dtype='<f4')
                    cloud=PointCloud2();cloud.header.stamp=t;cloud.header.frame_id='lidar_link'
                    cloud.height=1;cloud.width=len(xyz);cloud.is_dense=True;cloud.is_bigendian=False
                    cloud.fields=[PointField(name=k,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,k in enumerate('xyz')]
                    cloud.point_step=12;cloud.row_step=12*len(xyz);cloud.data=array('B',xyz.tobytes())
                try:self.ready.put_nowait((frames,cloud))
                except queue.Full:pass
        except Exception as ex:self.error=repr(ex)
        finally:
            if r is not None:r.close()
    def close(self):
        self.quit.set();self.t.join(5)
        if self.t.is_alive():raise RuntimeError('perception worker did not stop')

class Bridge(Node):
    def __init__(self,model,seed=1):
        super().__init__('anymal_c_basic_sim')
        self.p=AnyMalPlant(str(model));self.m,self.d=self.p.m,self.p.d
        self.m.opt.timestep=DT
        assert [self.m.actuator(i).name for i in range(self.m.nu)]==MJ_ORDER
        # Optional home keyframe for the simulator, never a public task input.
        if self.m.nkey:
            mujoco.mj_resetDataKeyframe(self.m,self.d,0);mujoco.mj_forward(self.m,self.d)
        self.foot_ids=feet(self.m);self.est=ContactEstimator(self.m,self.foot_ids)
        self.obs=ObsBuilder();self.policy=OnnxPolicy(str(RECORD/'vendor/policy.onnx'))
        self.control=BasicControl(self.m,self.d)
        self.pos=np.zeros(3);self.cmd=np.zeros(3);self.at=-100.;self.watchdogs=0;self.accepted=0;self.holding=True;self.stop_pending=False;self.filtered=np.zeros(3)
        self.vel=np.zeros(3);self.g=np.array([0.,0.,-1.]);self.gyro=np.zeros(3)
        self.rng=np.random.default_rng(seed)
        self.gyro_bias=self.rng.normal(0.,.006,3);self.accel_bias=self.rng.normal(0.,.035,3)
        self.sample_imu()
        self.pub_dynamic=self.create_publisher(DynamicJointState,'/joint_states_full',SENSOR)
        self.pub_foot_kin=self.create_publisher(JointState,'/foot/kinematics',SENSOR)
        self.pub_height=self.create_publisher(PointStamped,'/body_height',SENSOR)
        self.pub_mode=self.create_publisher(String,'/control/mode',10)
        self.pub_clock=self.create_publisher(Clock,'/clock',10)
        self.pub_joint=self.create_publisher(JointState,'/joint_states',SENSOR)
        self.pub_imu=self.create_publisher(Imu,'/imu/data_raw',SENSOR)
        self.pub_odom=self.create_publisher(Odometry,'/odom',10)
        self.pub_feet=self.create_publisher(JointState,'/foot/contact_force',SENSOR)
        self.pub_tf=self.create_publisher(TFMessage,'/tf',10)
        self.pub_cloud=self.create_publisher(PointCloud2,'/lidar/points',SENSOR)
        self.cams={}
        for n in CAMS:
            self.cams[n]=(self.create_publisher(Image,f'/camera/{n}/image_raw',SENSOR),
                self.create_publisher(CameraInfo,f'/camera/{n}/camera_info',SENSOR))
        self.create_subscription(Twist,'/cmd_vel',self.move,10)
        self.create_service(Trigger,'/control/stop',self.stop)
        self.create_service(Trigger,'/control/stand',self.stand)
        self.create_service(Trigger,'/control/crouch',self.crouch)
        self.create_service(Trigger,'/control/damp',self.damp)
        self.create_service(Trigger,'/control/low_level',self.low_level)
        self.create_service(Trigger,'/control/high_level',self.high_level)
        self.create_service(Trigger,'/control/get_mode',self.get_mode)
        self.create_subscription(Float64MultiArray,'/joint_command',self.joint_command,1)
        self.perception=Perception(self.m)
        self.counts={n:0 for n in CAMS};self.counts.update(lidar=0,state=0,raw_state=0)
    def sample_imu(self):
        self.raw_gyro=self.d.sensor('imu_gyro').data.copy()+self.gyro_bias+self.rng.normal(0.,.015,3)
        self.raw_accel=self.d.sensor('imu_accel').data.copy()+self.accel_bias+self.rng.normal(0.,.08,3)
        # Simulated factory calibration removes a known instrument offset, not attitude truth.
        self.gyro=self.raw_gyro-self.gyro_bias
    def reply(self,res,ok,message):
        res.success=bool(ok);res.message=message;return res
    def reset_motion(self):
        self.cmd[:]=0.;self.filtered[:]=0.;self.stop_pending=False;self.holding=True;self.obs.reset()
    def move(self,msg):
        a=np.array([msg.linear.x,msg.linear.y,msg.angular.z])
        if self.control.mode!='high' or self.control.phase not in ('standing','walking'):return
        if np.isfinite(a).all():
            self.cmd=np.clip(a,[-.5,-.3,-.4],[.5,.3,.4])
            if np.any(self.cmd):
                if self.holding:self.holding=False;self.obs.reset()
                self.stop_pending=False;self.control.phase='walking'
            self.at=float(self.d.time);self.accepted+=1
    def stop(self,req,res):
        if self.control.mode=='low':
            self.control.enter_low()
            return self.reply(res,True,'low command cleared; damping active')
        self.cmd[:]=0.;self.stop_pending=True
        return self.reply(res,True,'zero velocity ramp and nominal stand hold requested')
    def pose(self,res,name):
        if self.control.mode!='high':return self.reply(res,False,'switch to high_level first')
        if np.linalg.norm(self.filtered)>.05:return self.reply(res,False,'stop moving before posture change')
        self.reset_motion();self.control.pose(name)
        return self.reply(res,True,name+' transition requested')
    def stand(self,req,res):return self.pose(res,'standing')
    def crouch(self,req,res):return self.pose(res,'crouched')
    def low_level(self,req,res):
        if self.control.mode=='low':return self.reply(res,True,'already low')
        if np.linalg.norm(self.filtered)>.05:return self.reply(res,False,'stop moving before releasing control')
        self.reset_motion();self.control.enter_low()
        return self.reply(res,True,'low mode; damping until valid joint command')
    def damp(self,req,res):
        if self.control.mode=='high' and np.linalg.norm(self.filtered)>.05:
            return self.reply(res,False,'stop moving before releasing control')
        self.reset_motion();self.control.enter_low()
        return self.reply(res,True,'active commands revoked; damping')

    def high_level(self,req,res):
        if self.control.mode=='high':return self.reply(res,True,'already high')
        self.reset_motion();self.control.enter_high()
        return self.reply(res,True,'low commands revoked; high mode stand transition')
    def get_mode(self,req,res):
        return self.reply(res,True,json.dumps(dict(mode=self.control.mode,phase=self.control.phase,
            holding=self.holding,**self.control.stats)))
    def joint_command(self,msg):self.control.low_command(msg.data)
    def update(self, before_step=None, after_step=None, poll=None):
        m,d=self.m,self.d
        q=d.qpos[7:].copy();qd=d.qvel[6:].copy()
        if d.time-self.at>.4 and np.any(self.cmd):
            self.cmd[:]=0;self.stop_pending=True;self.watchdogs+=1
        self.filtered+=np.clip(self.cmd-self.filtered,-.008,.008)
        if self.stop_pending and np.linalg.norm(self.filtered)<1e-6:
            self.holding=True;self.stop_pending=False
            if self.control.phase in ('standing','walking'):self.control.phase='standing'
        target=DEFAULT_Q_MJ
        if self.control.mode=='high' and self.control.phase in ('standing','walking') and not self.holding:
            a=self.policy(self.obs.build(q,qd,self.gyro,self.vel,self.g,self.filtered))
            if not np.isfinite(a).all():raise RuntimeError('nonfinite policy output')
            target=self.obs.to_joint_targets(a)
        for _ in range(DECIMATION):
            if poll is not None:poll()
            self.control.apply(target)
            if before_step is not None:before_step(d,DT)
            mujoco.mj_step(m,d);mujoco.mj_forward(m,d)
            self.sample_imu();self.est.integrate_gyro(self.gyro,DT)
            if poll is not None:self.publish_raw()
            if after_step is not None:after_step(d)
        if not np.isfinite(d.qpos).all():raise RuntimeError('nonfinite physics')
        force,_=foot_forces(m,d,self.foot_ids)
        last=self.vel.copy()
        self.vel,self.g=self.est.update(d.qpos[7:],d.qvel[6:],self.gyro,force,integrate=False)
        self.pos+=mat(self.est.quat)@((last+self.vel)/2)*(DT*DECIMATION)
    def publish_raw(self):
        m,d=self.m,self.d;t=stamp(d.time)
        j=JointState();j.header.stamp=t;j.name=MJ_ORDER
        j.position=d.qpos[7:].tolist();j.velocity=d.qvel[6:].tolist();j.effort=d.actuator_force.tolist()
        self.pub_joint.publish(j)
        if self.pub_dynamic.get_subscription_count():
            z=DynamicJointState();z.header.stamp=t;z.joint_names=MJ_ORDER
            z.interface_values=[InterfaceValue(interface_names=['position','velocity','acceleration','effort'],
              values=[float(d.qpos[7+i]),float(d.qvel[6+i]),float(d.qacc[6+i]),float(d.actuator_force[i])]) for i in range(12)]
            self.pub_dynamic.publish(z)
        f=JointState();f.header.stamp=t;f.header.frame_id='base_link';f.name=['LF','RF','LH','RH']
        f.effort=foot_forces(m,d,self.foot_ids)[0].tolist();self.pub_feet.publish(f)
        imu=Imu();imu.header.stamp=t;imu.header.frame_id='imu_link'
        imu.orientation_covariance[0]=-1.
        put(imu.angular_velocity,'xyz',self.raw_gyro);put(imu.linear_acceleration,'xyz',self.raw_accel)
        imu.angular_velocity_covariance=np.diag([.015**2+.006**2]*3).ravel().tolist()
        imu.linear_acceleration_covariance=np.diag([.08**2+.035**2]*3).ravel().tolist()
        self.pub_imu.publish(imu);self.counts['raw_state']+=1
    def publish_state(self):
        m,d=self.m,self.d;t=stamp(d.time)
        clock=Clock();clock.clock=t;self.pub_clock.publish(clock)
        od=Odometry();od.header.stamp=t;od.header.frame_id='odom_estimate';od.child_frame_id='base_link'
        put(od.pose.pose.position,'xyz',self.pos);put(od.pose.pose.orientation,'wxyz',self.est.quat)
        put(od.twist.twist.linear,'xyz',self.vel);put(od.twist.twist.angular,'xyz',self.gyro)
        for i in range(6):od.pose.covariance[7*i]=1.;od.twist.covariance[7*i]=1.
        self.pub_odom.publish(od)
        xyz,vel=self.est.foot_kinematics(d.qpos[7:],d.qvel[6:])
        f=JointState();f.header.stamp=t;f.header.frame_id='base_link'
        f.name=[leg+'_'+axis for leg in ('LF','RF','LH','RH') for axis in 'xyz']
        f.position=xyz.ravel().tolist();f.velocity=vel.ravel().tolist();self.pub_foot_kin.publish(f)
        h=PointStamped();h.header.stamp=t;h.header.frame_id='base_link'
        force,_=foot_forces(m,d,self.foot_ids);valid=force>15
        vals=xyz@self.g
        h.point.z=float(np.median(vals[valid] if valid.any() else vals)+np.median(m.geom_size[self.foot_ids,0]))
        self.pub_height.publish(h)
        self.pub_mode.publish(String(data=json.dumps(dict(mode=self.control.mode,phase=self.control.phase,holding=self.holding,**self.control.stats))))
        tf=[transform(t,'odom_estimate','base_link',self.pos,mat(self.est.quat))]
        for n in CAMS:
            c=m.camera(n);tf.append(transform(t,'base_link',n+'_optical',c.pos,mat(c.quat)@OPTICAL))
        for n,frame in [('lidar_mount','lidar_link'),('imu_mount','imu_link')]:
            s=m.site(n);tf.append(transform(t,'base_link',frame,s.pos,mat(s.quat)))
        self.pub_tf.publish(TFMessage(transforms=tf));self.counts['state']+=1
    def sensors(self,offer):
        if self.perception.error:raise RuntimeError(self.perception.error)
        if offer:
            cams=tuple(n for n,p in self.cams.items() if any(x.get_subscription_count() for x in p))
            scan=bool(self.pub_cloud.get_subscription_count())
            if cams or scan:self.perception.offer(self.d,cams,scan)
        try:frames,cloud=self.perception.ready.get_nowait()
        except queue.Empty:return
        for cam,(msg,info) in frames.items():
            self.cams[cam][0].publish(msg);self.cams[cam][1].publish(info);self.counts[cam]+=1
        if cloud is not None:self.pub_cloud.publish(cloud);self.counts['lidar']+=1

def main():
    a=argparse.ArgumentParser();a.add_argument('--model',type=Path,default=RECORD/'robot/scene.xml')
    a.add_argument('--seconds',type=float,default=30.);a.add_argument('--receipt',type=Path,required=True);x=a.parse_args()
    if os.environ.get('ROS_LOCALHOST_ONLY')!='1':raise SystemExit('local simulation only')
    rclpy.init();b=Bridge(x.model);stop=False
    def sig(*_):
        nonlocal stop;stop=True
    signal.signal(signal.SIGINT,sig);signal.signal(signal.SIGTERM,sig)
    peak=0.;other=0;err=None;begin=time.monotonic();steps=0
    print('ANYMAL_C_BASIC_SIM_READY',flush=True)
    try:
        while not stop and b.d.time<x.seconds:
            for _ in range(3):rclpy.spin_once(b,timeout_sec=0)
            def poll():
                rclpy.spin_once(b,timeout_sec=0)
                delay=begin+b.d.time-time.monotonic()
                if delay>0:time.sleep(delay)
            b.update(poll=poll);b.publish_state();b.sensors(steps%5==0)
            peak=max(peak,float(np.degrees(np.arccos(np.clip(b.d.xmat[b.m.body('base').id,8],-1,1)))))
            other+=int(foot_forces(b.m,b.d,b.foot_ids)[1]>0);steps+=1
            target=begin+b.d.time
            if target>time.monotonic():time.sleep(target-time.monotonic())
    except BaseException as ex:err=repr(ex);raise
    finally:
        b.d.ctrl[:]=0;b.perception.close()
        report=dict(profile='anymal_c_basic_sim_v1',sim_seconds=float(b.d.time),wall_seconds=time.monotonic()-begin,
            control_steps=steps,peak_tilt_deg=peak,nonfoot_contact_samples=other,accepted_cmd=b.accepted,
            watchdogs=b.watchdogs,published=b.counts,control_zeroed=bool(np.all(b.d.ctrl==0)),error=err,
            final_estimated_speed=float(np.linalg.norm(b.vel[:2])),render_error=b.perception.error)
        x.receipt.write_text(json.dumps(report,indent=2)+'\n')
        b.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
