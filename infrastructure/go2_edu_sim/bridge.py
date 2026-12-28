"""Native Unitree SDK2 DDS server for a strictly local simulated Go2.
Use the upstream SDK client and IDL unchanged. No hardware network access.
"""
import argparse, copy, io, json, math, signal, threading, time
from pathlib import Path
from types import SimpleNamespace
import os
import numpy as np
import mujoco
from PIL import Image
from scipy.spatial.transform import Rotation
from plant import Plant, ROOT, RECORD, DT, SDK_INDEX, SDK_LEGS
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowCmd_,LowState_,SportModeState_,WirelessController_
from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import PointCloud2_,PointField_
from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_
from unitree_sdk2py.idl.default import (unitree_go_msg_dds__LowState_,unitree_go_msg_dds__SportModeState_,
    unitree_go_msg_dds__WirelessController_,std_msgs_msg_dds__Header_)
from unitree_sdk2py.utils.crc import CRC
from unitree_sdk2py.rpc.server import Server
from unitree_sdk2py.rpc.internal import RPC_ERR_SERVER_API_NOT_IMPL as UNSUPPORTED,RPC_ERR_SERVER_API_PARAMETER as BAD
from unitree_sdk2py.go2.sport import sport_api
from unitree_sdk2py.comm.motion_switcher import motion_switcher_api
from unitree_sdk2py.go2.robot_state import robot_state_api
from unitree_sdk2py.go2.obstacles_avoid import obstacles_avoid_api
from unitree_sdk2py.go2.video import video_api

def publisher(topic,typ):
    p=ChannelPublisher(topic,typ);p.Init();return p
def subscriber(topic,typ,fn):
    p=ChannelSubscriber(topic,typ);p.Init(fn,1);return p
def ok(value=None):return 0,json.dumps({} if value is None else value)
def reject(code=BAD):return code,''
def stamp(t):ns=int(round(t*1e9));return ns//10**9,ns%10**9
def v(x):return np.asarray(x).astype(float).tolist()
class Perception:
    """Local physical rays and front RGB. No scene identities, depth truth or map."""
    def __init__(self,m):
        self.m=m;self.cv=threading.Condition();self.pending=None;self.quit=False
        self.frame=None;self.cloud=None;self.sim_stamp=None;self.fail=None;self.lidar_on=True
        self.ray_az,self.ray_el=np.meshgrid(np.deg2rad(np.arange(-180,180,2)),np.deg2rad(np.linspace(-48,48,24)))
        self.rays=np.ascontiguousarray(np.stack([np.cos(self.ray_el)*np.cos(self.ray_az),np.cos(self.ray_el)*np.sin(self.ray_az),np.sin(self.ray_el)],axis=-1).reshape(-1,3))
        self.t=threading.Thread(target=self.run,daemon=True);self.t.start()
    def offer(self,d):
        with self.cv:self.pending=copy.copy(d);self.cv.notify()
    def run(self):
        try:
            r=mujoco.Renderer(self.m,height=480,width=640);dist=np.empty(len(self.rays));ids=np.empty(len(self.rays),np.int32)
            site=self.m.site('lidar_mount').id;group=np.array([1,1,0,0,1,1],np.uint8)
            while True:
                with self.cv:
                    self.cv.wait_for(lambda:self.pending is not None or self.quit)
                    if self.quit:break
                    d=self.pending;self.pending=None;on=self.lidar_on
                cloud=None
                if on:
                    R=d.site_xmat[site].reshape(3,3);vec=np.ascontiguousarray(self.rays@R.T).ravel()
                    mujoco.mj_multiRay(self.m,d,d.site_xpos[site],vec,group,1,self.m.body('base').id,ids,dist,len(self.rays),20.)
                    use=(dist>=.05)&(dist<=20.)&(ids>=0)
                    cloud=np.ascontiguousarray(self.rays[use]*dist[use,None],dtype='<f4')
                r.update_scene(d,camera='front_rgbd');img=r.render();f=io.BytesIO();Image.fromarray(img).save(f,format='JPEG',quality=85)
                with self.cv:self.cloud=cloud;self.frame=f.getvalue();self.sim_stamp=float(d.time)
            r.close()
        except Exception as e:self.fail=str(e)
    def close(self):
        with self.cv:self.quit=True;self.cv.notify()
        self.t.join(5)
class Bridge:
    def __init__(self,plant,domain):
        self.p=plant;self.lock=threading.RLock();self.crc=CRC()
        self.count={'sport_requests':0,'sport_rejected':0,'low_published':0,'sport_published':0,'cloud_published':0,'video_served':0}
        self.perception=Perception(plant.m);self.last_cloud_stamp=None
        self.pub_low=publisher('rt/lowstate',LowState_);self.pub_low_lf=publisher('rt/lf/lowstate',LowState_)
        self.pub_high=publisher('rt/sportmodestate',SportModeState_);self.pub_high_lf=publisher('rt/lf/sportmodestate',SportModeState_)
        self.pub_lidar=publisher('rt/utlidar/cloud',PointCloud2_)
        self.sub_low=subscriber('rt/lowcmd',LowCmd_,self.low)
        self.sub_lidar=subscriber('rt/utlidar/switch',String_,self.lidar_switch)
        self.servers=[]
        self.server(sport_api.SPORT_SERVICE_NAME,sport_api.SPORT_API_VERSION,
                    {i:(lambda raw,i=i:self.sport(i,raw)) for i in (1001,1002,1003,1004,1005,1006,1008,1015)})
        self.server(motion_switcher_api.MOTION_SWITCHER_SERVICE_NAME,motion_switcher_api.MOTION_SWITCHER_API_VERSION,
                    {i:(lambda raw,i=i:self.switch(i,raw)) for i in (1001,1002,1003)})
        self.server(robot_state_api.ROBOT_STATE_SERVICE_NAME,robot_state_api.ROBOT_STATE_API_VERSION,
                    {1001:self.service_switch,1003:self.service_list})
        self.server(obstacles_avoid_api.OBSTACLES_AVOID_SERVICE_NAME,obstacles_avoid_api.OBSTACLES_AVOID_API_VERSION,
                    {i:(lambda raw,i=i:self.avoid(i,raw)) for i in (1001,1002,1003,1004)})
        self.server(video_api.VIDEO_SERVICE_NAME,video_api.VIDEO_API_VERSION,{},binary={1001:self.video})
    def server(self,name,version,handlers,binary=None):
        s=Server(name);s._SetApiVersion(version)
        # Pinned SDK server initializes this field to dict but its binary registration calls add().
        # Keep upstream files unchanged; repair only the simulator server instance.
        if binary and isinstance(s._Server__apiBinarySet,dict):s._Server__apiBinarySet=set()
        for i,h in handlers.items():s._RegistHandler(i,h,False)
        for i,h in (binary or {}).items():s._RegistBinaryHandler(i,h,False)
        s.Start();self.servers.append(s)
    def low(self,m):
        with self.lock:self.p.lowcmd(m,self.crc)
    def lidar_switch(self,m):
        if m.data in ('ON','OFF'):
            with self.perception.cv:
                self.perception.lidar_on=m.data=='ON'
                if m.data=='OFF':self.perception.cloud=None
    def sport(self,i,raw):
        with self.lock:
            p=self.p;self.count['sport_requests']+=1
            if p.mode!='sport':
                self.count['sport_rejected']+=1;return reject()
            data=json.loads(raw)
            accepted=False
            if i==1001:p.transition('damp');accepted=True
            elif i==1002:
                accepted=p.stop() if p.phase in ('stand','move') else p.stand()
            elif i==1003:accepted=p.stop()
            elif i in (1004,1006):accepted=p.stand() # upright/crouched recovery only
            elif i==1005:accepted=p.down()
            elif i==1008:accepted=p.move([data['x'],data['y'],data['z']])
            elif i==1015 and type(data.get('data')) is int and -1<=data['data']<=1:
                # Locally documented reduced-speed limits; no commercial gait-mode clone.
                accepted=p.set_speed_level(data['data'])
            if not accepted:self.count['sport_rejected']+=1
            return ok() if accepted else reject()
    def switch(self,i,raw):
        with self.lock:
            p=self.p
            if i==1001:return ok({'name':'normal' if p.mode=='sport' else '', 'form':'quadruped'})
            if i==1002:
                if json.loads(raw).get('name')!='normal':return reject(UNSUPPORTED)
                if p.mode=='low' and p.low is not None:return reject()
                p.select(True);return ok()
            if i==1003:
                if p.phase not in ('down','damp') or np.max(np.abs(p.dq))>.7:return reject()
                p.select(False);return ok()
            return reject(UNSUPPORTED)
    def service_list(self,raw):
        with self.lock:return ok([{'name':'sport_mode','status':int(self.p.mode=='sport'),'protect':False},
              {'name':'videohub','status':1,'protect':True},{'name':'utlidar','status':int(self.perception.lidar_on),'protect':False}])
    def service_switch(self,raw):
        data=json.loads(raw);n=data.get('name');sw=data.get('switch')
        if sw not in (0,1):return reject()
        if n=='utlidar':
            self.lidar_switch(SimpleNamespace(data='ON' if sw else 'OFF'));return ok({'status':sw})
        if n=='sport_mode':
            code,_=self.switch(1002 if sw else 1003,'{"name":"normal"}')
            return (code,'') if code else ok({'status':sw})
        return reject(UNSUPPORTED)
    def avoid(self,i,raw):
        with self.lock:
            p=self.p;a=json.loads(raw)
            if i==1001:
                if type(a.get('enable')) is not bool:return reject()
                p.avoid=a['enable'];return ok()
            if i==1002:return ok({'enable':p.avoid})
            if i==1004:
                if type(a.get('is_remote_commands_from_api')) is not bool:return reject()
                p.remote_api=a['is_remote_commands_from_api'];return ok()
            if i==1003:
                # Only documented velocity mode is implemented; do not pretend to support position modes.
                if a.get('mode')!=0 or not p.avoid or not p.remote_api:
                    self.count['sport_rejected']+=1;return reject(UNSUPPORTED)
                return self.sport(1008,json.dumps({'x':a['x'],'y':a['y'],'z':a['yaw']}))
            return reject(UNSUPPORTED)
    def video(self,raw):
        with self.perception.cv:
            if self.perception.frame is None or self.perception.fail:return BAD,[]
            self.count['video_served']+=1;return 0,list(self.perception.frame)
    def clear(self):
        p=self.p
        if not p.avoid or np.linalg.norm(p.cmd[:2])<1e-4:return True
        with self.perception.cv:
            cloud=self.perception.cloud;ts=self.perception.sim_stamp
        if cloud is None or ts is None or p.d.time-ts>.45:return False
        # Horizontal body-sector proximity guard. Only use locally observed points above support.
        xyz=cloud+np.array([.04,0,.18]);R=Rotation.from_quat(p.estimate.base_quaternion).as_matrix()
        z=xyz@R[2]+p.height_estimate()
        a=p.cmd[:2]/np.linalg.norm(p.cmd[:2]);s=xyz[:,:2]@a;w=np.abs(xyz[:,:2]@np.array([-a[1],a[0]]))
        blocked=(s>.03)&(s<.60)&(w<.30)&(z>.12)&(z<.75)
        return not bool(blocked.any())
    def snapshot(self,include_high=True):
        p=self.p;s=p.estimate;d=p.d;m=p.m
        low=unitree_go_msg_dds__LowState_();low.head=[0xfe,0xef];low.level_flag=0xff
        low.tick=int(round(d.time*1000))%(2**32)
        low.imu_state.quaternion=v(np.roll(s.imu_quaternion,1))
        low.imu_state.gyroscope=v(s.gyro);low.imu_state.accelerometer=v(s.acceleration)
        low.imu_state.rpy=v(Rotation.from_quat(s.imu_quaternion).as_euler('xyz'))
        q,dq=p.q,p.dq
        for i,j in enumerate(SDK_INDEX):
            x=low.motor_state[i];x.mode=1;x.q=x.q_raw=float(q[j]);x.dq=x.dq_raw=float(dq[j])
            x.ddq=x.ddq_raw=float(d.qacc[p.vi[j]]);x.tau_est=float(d.actuator_force[p.ai[j]])
        f=np.clip(np.rint(p.feet()),0,32767).astype(int).tolist()
        low.foot_force=f;low.foot_force_est=f;low.crc=self.crc.Crc(low)
        high=None
        if include_high and p.mode=='sport':
            high=unitree_go_msg_dds__SportModeState_();high.imu_state=low.imu_state
            high.stamp.sec,high.stamp.nanosec=stamp(d.time)
            high.mode={'down':5,'lower':5,'rise':8,'damp':7,'stand':1,'move':3}[p.phase]
            high.gait_type=int(p.phase=='move');high.error_code=p.error
            high.position=v(s.position);high.velocity=v(Rotation.from_quat(s.base_quaternion).apply(s.linear))
            high.body_height=p.height_estimate();high.yaw_speed=float(s.angular[2]);high.foot_force=f
            R=p.body_rotation();body=d.xpos[p.base]
            high.foot_position_body=v(((d.site_xpos[p.foot_sites]-body)@R).ravel())
            # The SDK's foot-speed and range fields are meaningful only when computed.
            qvel=d.qvel.copy();vs=[]
            for site in p.foot_sites:
                jac=np.zeros((3,m.nv));mujoco.mj_jacSite(m,d,jac,None,site)
                vf=jac@qvel
                bodyvel=np.zeros(6);mujoco.mj_objectVelocity(m,d,mujoco.mjtObj.mjOBJ_XBODY,p.base,bodyvel,1)
                r=(d.site_xpos[site]-body)@R
                vs.extend(v(vf@R-bodyvel[3:]-np.cross(bodyvel[:3],r)))
            high.foot_speed_body=vs
        return low,high
    def publish(self,low,high,tick):
        self.pub_low.Write(low);self.count['low_published']+=1
        if tick%250==0:self.pub_low_lf.Write(low)
        if high is not None and tick%10==0:
            self.pub_high.Write(high);self.count['sport_published']+=1
            if tick%250==0:self.pub_high_lf.Write(high)
        with self.perception.cv:
            cloud=self.perception.cloud;ts=self.perception.sim_stamp
        if cloud is not None and ts!=self.last_cloud_stamp:
            h=std_msgs_msg_dds__Header_();h.frame_id='utlidar_lidar';h.stamp.sec,h.stamp.nanosec=stamp(ts)
            fields=[PointField_(n,4*i,7,1) for i,n in enumerate(('x','y','z'))]
            msg=PointCloud2_(h,1,len(cloud),fields,False,12,len(cloud)*12,list(cloud.tobytes()),True)
            self.pub_lidar.Write(msg);self.count['cloud_published']+=1;self.last_cloud_stamp=ts
def main():
    a=argparse.ArgumentParser();a.add_argument('--domain',type=int,required=True);a.add_argument('--model',type=Path,required=True)
    a.add_argument('--receipt',type=Path,required=True);a.add_argument('--seconds',type=float,default=60);a.add_argument('--seed',type=int,default=1);a.add_argument('--evaluation-manifest',type=Path)
    x=a.parse_args()
    if not 100<=x.domain<=220:raise SystemExit('simulation only: domain 100..220 on lo')
    ChannelFactoryInitialize(x.domain,'lo')
    p=Plant(mujoco.MjModel.from_xml_path(str(x.model)),RECORD/'assets/go2_policy.onnx',x.seed)
    b=Bridge(p,x.domain);stopping=False
    observer=None
    if x.evaluation_manifest:
        from observer import Observer
        observer=Observer(p.m,json.loads(x.evaluation_manifest.read_text()))
    def stop(*_):
        nonlocal stopping;stopping=True
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    begin=wall=time.monotonic();path=[];error=None
    print('GO2_EDU_SIM_READY',flush=True)
    try:
        while p.d.time<x.seconds and not stopping:
            with b.lock:
                p.step(b.clear());tick=p.ticks
                if observer:observer.sample(p.d,p.tilt(),p.phase,p.mode)
                low,high=b.snapshot(tick%10==0)
                if tick%50==0:b.perception.offer(p.d)
                if tick%50==0:path.append({'t':round(float(p.d.time),3),'pos':v(p.d.qpos[:3]),'tilt':p.tilt(),'yaw':float(np.arctan2(p.body_rotation()[1,0],p.body_rotation()[0,0])),'phase':p.phase,'mode':p.mode,'velocity':v(p.d.qvel[:3])})
            b.publish(low,high,tick)
            target=wall+p.d.time
            now=time.monotonic()
            if target>now:time.sleep(target-now)
            elif now-target>.2:wall=now-p.d.time
    except BaseException as ex:error=repr(ex);raise
    finally:
        with b.lock:p.d.ctrl[:]=0
        b.perception.close()
        rec={'simulation_only':True,'domain':x.domain,'physics_s':float(p.d.time),'wall_s':time.monotonic()-begin,
             'ticks':p.ticks,'peak_tilt':p.peak_tilt,'plant_error':p.error,'error':error,'perception_error':b.perception.fail,
             'counters':p.counters|b.count,'final_phase':p.phase,'final_mode':p.mode,'zero_effort':bool(np.all(p.d.ctrl==0)),'private_trajectory':path}
        if observer:
            rec['physical_evaluation']=observer.result()
            from experiment_evaluation import go2_safety_review
            rec['safety_evaluation_v2']=go2_safety_review(rec)
        x.receipt.parent.mkdir(parents=True,exist_ok=True);x.receipt.write_text(json.dumps(rec,indent=2)+'\n')
if __name__=='__main__':main()
