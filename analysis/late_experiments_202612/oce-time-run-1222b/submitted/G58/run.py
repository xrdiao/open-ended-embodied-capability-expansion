"""Offline G1 controller for picking up, carrying, and placing the box."""

import json
import sys
from pathlib import Path
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation
from g1 import states, send

DT = .002
MAX_TORQUE = np.array([88,139,88,139,50,50]*2+[88,50,50]+[25,25,25,25,25,5,5]*2)
INITIAL_KP = np.array([160,160,110,180,85,70]*2+[160,140,125]+[50,50,40,50,15,12,12]*2)
INITIAL_KD = np.array([7,7,5,8,5,4]*2+[7,6,6]+[3,3,2,3,1,1,1]*2)
UPPER_KP = np.array([110,120,150]+[130,130,110,130,90,90,90]*2)
UPPER_KD = np.array([21,21,24]+[20,20,19,20,15,15,15]*2)

def smooth(x):
    x = np.clip(x,0,1)
    return x*x*x*(10+x*(-15+6*x))

def trajectory(t, duration):
    u = float(np.clip(t/duration,0,1))
    return (u**3*(10+u*(-15+6*u)),30*u*u*(1-u)**2/duration,
            60*u*(1-u)*(1-2*u)/duration**2)

def rot_error(goal, actual):
    r = goal @ actual.T
    return .5*np.array([r[2,1]-r[1,2],r[0,2]-r[2,0],r[1,0]-r[0,1]])

def cross(a,b):
    return np.array([a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]])

class Controller:
    def __init__(self, s):
        directory = Path(__file__).parent
        self.model = mj.MjModel.from_xml_path(str(directory / 'g1_model.xml'))
        target = json.loads((directory / 'target.json').read_text())
        self.target_xy = np.array(target['center_m'][:2])
        self.target_radius = target['radius_m']
        self.box_half_size = .5*np.array(target['box_dimensions_m'])
        self.box_floor_height = self.box_half_size[2]
        self.data = mj.MjData(self.model)
        self.model.opt.disableflags |= int(mj.mjtDisableBit.mjDSBL_CONTACT)
        self.initial = s.copy()
        self.com_jac_previous = None
        self.feet_ref = None
        self.upper = s[20:37].copy()
        self.mass_matrix = np.zeros((41,41))
        self.j_com = np.zeros((3,41))
        self.j_foot = np.zeros((2,6,41))
        self.j_foot_dot = np.zeros((2,6,41))
        self.foot_bodies = self.model.site_bodyid[:2]
        self.base_ref = np.eye(3)
        self.desired_height = .75
        self.swing = -1
        self.floor_z = 0
        self.t = 0
        self.ready = False
        self.walk = [
            (0,.090,.142), (1,.110,-.142),
        ]
        self.carry_walk = [
            (0,.30,.132), (1,.50,-.132), (0,.70,.132),
            (1,.90,-.132), (0,1.10,.132), (1,1.30,-.132),
            (0,1.48,.132), (1,1.51,-.132),
        ]
        self.walk_start = 1.30
        self.gait_duration = 2.35
        self.carrying = False
        self.gait_index = -1
        self.pick_start = None
        self.palm_target = None
        self.palm_jac = np.zeros((2,6,41))
        self.arm_ik_data = mj.MjData(self.model)
        self.hand_control = 0.
        self.swing_blend = 0.

    def measure(self,s):
        m,d = self.model,self.data
        self.t = s[0]
        d.qpos[:36] = s[1:37]
        d.qvel[:35] = s[37:72]
        mj.mj_fwdPosition(m,d)
        mj.mj_fwdVelocity(m,d)
        mj.mj_comVel(m,d)
        self.base_rotation = d.xmat[1].reshape(3,3)
        self.foot = d.site_xpos[:2]
        self.foot_rotation = d.site_xmat[:2].reshape(2,3,3)
        self.com = d.subtree_com[1]
        mj.mj_jacSubtreeCom(m,d,self.j_com,1)
        self.com_velocity = self.j_com @ d.qvel
        self.com_bias = np.zeros(3) if self.com_jac_previous is None else (self.j_com-self.com_jac_previous) @ d.qvel / DT
        self.com_jac_previous = self.j_com.copy()
        for k in range(2):
            j,jdot = self.j_foot[k],self.j_foot_dot[k]
            mj.mj_jacSite(m,d,j[:3],j[3:],k)
            mj.mj_jacDot(m,d,jdot[:3],jdot[3:],self.foot[k],self.foot_bodies[k])

    def initialize(self):
        self.feet_ref = self.foot.copy()
        self.floor_z = np.mean(self.feet_ref[:,2])
        self.com_start = self.com.copy()
        self.height_start = self.data.qpos[2]
        self.base_start = self.base_rotation.copy()
        self.ready = True

    def plan(self,s):
        a = smooth((self.t-.24)/.85)
        self.com_ref = (1-a)*self.com_start + a*np.r_[np.mean(self.feet_ref[:,:2],axis=0)+[.027,0],self.com_start[2]]
        self.desired_height = (1-a)*self.height_start + a*.739
        self.base_ref = Rotation.from_rotvec((1-a)*Rotation.from_matrix(self.base_start).as_rotvec()).as_matrix()
        self.foot_target = self.feet_ref.copy()
        self.foot_velocity = np.zeros((2,3))
        self.foot_acceleration = np.zeros((2,3))
        self.com_ref_velocity = np.zeros(3)
        self.com_ref_acceleration = np.zeros(3)
        self.swing = -1
        self.swing_blend = 0.
        if self.t<self.walk_start:
            return
        if not self.carrying and self.pick_start is not None and self.t-self.pick_start>8.40 and s[81]>.44:
            self.carrying = True
            self.carry_upper = self.upper.copy()
            self.carry_height = self.data.qpos[2]
            self.carry_pitch = Rotation.from_matrix(self.base_rotation).as_rotvec()[1]
            self.walk = self.carry_walk
            self.walk_start = self.t
            self.gait_index = -1
            self.gait_duration = 2.44
            self.hand_control = 0.
        if self.carrying:
            self.upper[:] = self.carry_upper
            self.hand_control = 0.
        self.walk_plan(s)

    def walk_plan(self,s):
        step_duration = self.gait_duration
        transfer = 1.59 if self.carrying else 1.48
        flight = .62 if self.carrying else .69
        n = int((self.t-self.walk_start+1e-7)/step_duration)
        t = self.t-self.walk_start-n*step_duration
        self.base_ref = np.eye(3)
        self.desired_height = .685
        if n != self.gait_index:
            if 0<=self.gait_index<len(self.walk):
                past_swing = self.walk[self.gait_index][0]
                self.feet_ref[past_swing] = self.foot[past_swing]
            if n<len(self.walk):
                k, x, y = self.walk[n]
                self.step_init = self.foot[k].copy()
                self.step_goal = np.array([x,y,self.floor_z-.012])
                self.com_transfer_start = self.com.copy()
                margin = .005 if self.carrying else .017
                self.com_transfer_goal = np.r_[self.feet_ref[1-k,:2]+[.037,margin if k==0 else -margin],self.com[2]]
                self.gait_index = n
                self.roll_start = Rotation.from_matrix(self.base_rotation).as_rotvec()[0]
        self.foot_target = self.feet_ref.copy()
        if n>=len(self.walk):
            self.gait_index = n
            if self.carrying:
                self.finish_carry(s)
            else:
                self.pick(s)
            return
        if self.carrying:
            self.desired_height = .675 + (self.carry_height-.675)*(1-smooth((self.t-self.walk_start)/.68))
        else:
            self.desired_height = .645 + (.739-.645)*(1-smooth((self.t-self.walk_start)/.68))
        a,ad,add = trajectory(t,transfer)
        offset = self.com_transfer_goal-self.com_transfer_start
        self.com_ref = self.com_transfer_start+a*offset
        roll = (1-a)*self.roll_start + a*(.10 if self.walk[n][0]==0 else -.10)
        pitch = self.carry_pitch+.035 if self.carrying else 0.
        self.base_ref = Rotation.from_rotvec([roll,pitch,0]).as_matrix()
        self.com_ref_velocity = ad*offset
        self.com_ref_acceleration = add*offset
        if t>=transfer:
            k = self.walk[n][0]
            self.swing = k
            u = np.clip((t-transfer)/flight,0,1)
            # Use a smooth lift with zero vertical speed at liftoff and touchdown.
            a,ad,add = trajectory(t-transfer,flight)
            delta = self.step_goal-self.step_init
            self.foot_target[k] = self.step_init+a*delta
            self.foot_velocity[k] = ad*delta
            self.foot_acceleration[k] = add*delta
            self.foot_target[k,2] += .075*np.sin(np.pi*u)**2
            self.foot_velocity[k,2] += .075*np.pi/flight*np.sin(2*np.pi*u)
            if u<1:
                self.foot_acceleration[k,2] += .15*(np.pi/flight)**2*np.cos(2*np.pi*u)
            self.swing_blend = 1-smooth((t-transfer-flight+.02)/.15)


    def pick(self,s):
        d = self.data
        if self.pick_start is None:
            self.pick_start = self.t
            self.pick_com_start = self.com.copy()
            self.pick_roll = Rotation.from_matrix(self.base_rotation).as_rotvec()
            self.pick_height = d.qpos[2]
            self.pick_feet = self.feet_ref.copy()
        t = self.t-self.pick_start
        stand_center = self.pick_feet.mean(axis=0)+[.028,0,.56]
        a,ad,add = trajectory(t,1.12)
        delta = stand_center-self.pick_com_start
        self.com_ref = self.pick_com_start+a*delta
        self.com_ref_velocity = ad*delta
        self.com_ref_acceleration = add*delta
        self.desired_height = (1-a)*self.pick_height+a*.671
        self.base_ref = Rotation.from_rotvec((1-a)*self.pick_roll).as_matrix()
        if t<1.25:
            return
        down = smooth((t-1.25)/2.25)
        lift = smooth((t-5.30)/2.45)
        self.desired_height = .671 + (.405-.671)*down + .274*lift
        self.base_ref = Rotation.from_rotvec([0,.726*down-.576*lift,0]).as_matrix()
        self.upper[2] = .495*down-.385*lift
        arm = np.array([-1.25,.59,.26,.64,-.24,.40,-.22])
        mirrored = arm*np.array([1,-1,-1,1,-1,1,-1])
        self.upper[3:] = (1-down)*self.initial[23:37] + down*np.r_[arm,mirrored]
        if t<4.15:
            self.pick_box = s[79:82].copy()
            self.pick_yaw = Rotation.from_quat(s[82:86],scalar_first=True).as_euler('xyz')[2]
        box = self.pick_box
        yaw = Rotation.from_euler('z',self.pick_yaw).as_matrix()
        close = smooth((t-4.20)/.8)
        distance = .245-.078*close
        carry_height = box[2]+.021+lift*.444
        forward = box[0]-.035*lift
        center = np.r_[forward,box[1],carry_height]
        self.palm_target = np.array([center+yaw@[0,distance,0],center+yaw@[0,-distance,0]])
        self.palm_rotation = yaw @ Rotation.from_euler('y',.90-.82*lift).as_matrix()
        self.palm_rotations = [self.palm_rotation]*2
        self.hand_control = smooth((t-3.25)/.87)
        self.squeeze = 19*close
        self.upward = 4.8*smooth((t-5.20)/.55)

    def finish_carry(self,s):
        if not hasattr(self,'settle_start'):
            self.settle_start = self.t
            self.settle_com = self.com.copy()
            self.settle_rotation = Rotation.from_matrix(self.base_rotation).as_rotvec()
        a,ad,add = trajectory(self.t-self.settle_start,1.20)
        delta = self.feet_ref.mean(axis=0)+[.035,0,.61]-self.settle_com
        self.com_ref = self.settle_com+a*delta
        self.com_ref_velocity = ad*delta
        self.com_ref_acceleration = add*delta
        self.desired_height = .675
        self.base_ref = Rotation.from_rotvec((1-a)*self.settle_rotation+a*np.array([0,.12,0])).as_matrix()
        if self.t-self.settle_start >= 1.45:
            self.place_box(s)

    def place_box(self,s):
        d = self.data
        box = s[79:82]
        rotation = Rotation.from_quat(s[82:86],scalar_first=True).as_matrix()
        if not hasattr(self,'place_start'):
            self.place_start = self.t
            self.place_center = box.copy()
            self.place_rotation = rotation.copy()
            self.place_base = Rotation.from_matrix(self.base_rotation).as_rotvec()
            self.place_height = d.qpos[2]
            self.place_upper = self.upper.copy()
            self.grasp_offsets = (d.site_xpos[2:]-box) @ rotation
            self.grasp_rotations = rotation.T @ d.site_xmat[2:].reshape(2,3,3)
            yaw = np.arctan2(rotation[1,0],rotation[0,0])
            self.place_upright = Rotation.from_rotvec([0,0,yaw]).as_matrix()
            self.place_turn = Rotation.from_matrix(self.place_upright @ rotation.T).as_rotvec()
            self.box_last = box.copy()
            self.box_velocity = np.zeros(3)
            self.settled_for = 0.
            self.release_start = None
            self.hand_released = False
        t = self.t-self.place_start
        self.box_velocity = .94*self.box_velocity+.06*(box-self.box_last)/DT
        self.box_last = box.copy()
        box_tilt = np.arccos(np.clip(rotation[2,2],-1,1))
        bottom_height = box[2]-np.abs(rotation[2]) @ self.box_half_size
        ground_stable = (abs(bottom_height)<.003 and abs(box[2]-self.box_floor_height)<.011 and box_tilt<.13
                         and np.linalg.norm(self.box_velocity)<.026
                         and np.linalg.norm(box[:2]-self.target_xy)<self.target_radius-.018)
        if t>2.65 and ground_stable:
            self.settled_for += DT
        else:
            self.settled_for = 0.
        if self.release_start is None and self.settled_for>.34:
            self.release_start = self.t
        released_time = 0 if self.release_start is None else self.t-self.release_start
        open_hands = smooth(released_time/.83)
        stand = smooth((released_time-.96)/1.88)
        down = smooth(t/3.05)
        self.desired_height = self.place_height+(.405-self.place_height)*down+.275*stand
        orient = (1-down)*self.place_base+down*np.array([0,.757,0])
        orient *= 1-stand
        self.base_ref = Rotation.from_rotvec(orient).as_matrix()
        self.upper[:3] = (1-down)*self.place_upper[:3]+down*np.array([0,0,.492])
        self.upper[:3] *= 1-stand
        self.upper[3:] = (1-stand)*self.place_upper[3:]+stand*self.initial[23:37]
        upright = Rotation.from_rotvec(self.place_turn*smooth(t/2.4)).as_matrix() @ self.place_rotation
        target = np.r_[self.target_xy,self.box_floor_height-.005-.035*smooth((t-3.10)/1.7)]
        if self.release_start is None:
            self.frozen_place_target = target.copy()
        else:
            target = self.frozen_place_target
        center = self.place_center+down*(target-self.place_center)
        if self.release_start is not None:
            center[2] += .08*smooth((released_time-.70)/.55)
        offsets = self.grasp_offsets.copy()
        offsets[:,1] += np.array([1,-1])*(-.022*smooth(t/.8)+.116*open_hands)
        self.palm_target = center + offsets @ upright.T
        self.palm_rotations = upright @ self.grasp_rotations
        self.palm_rotation = upright
        self.hand_control = smooth(t/.42)*(1-stand)
        self.squeeze = 20*(1-open_hands)
        self.upward = 4.8*(1-smooth((t-2.60)/.70))*(1-open_hands)
        self.hand_released = released_time>1.2

    def hold_box(self,s):
        efforts = np.zeros(29)
        normal = Rotation.from_quat(s[82:86],scalar_first=True).as_matrix()[:,1]
        for k in range(2):
            j = self.palm_jac[k]
            mj.mj_jacSite(self.model,self.data,j[:3],j[3:],2+k)
            arm = slice(21+7*k,28+7*k)
            effort = j[:3,arm].T @ (normal*((-1 if k==0 else 1)*19)+[0,0,4.8])
            efforts[15+7*k:22+7*k] = effort
        return efforts

    def arms(self):
        m,d,kd = self.model,self.data,self.arm_ik_data
        kd.qpos[:] = d.qpos
        effort = np.zeros(41)
        fit_weight = np.array([1,1,1,.21,.21,.21])
        for k in range(2):
            j = self.palm_jac[k]
            arm = slice(21+7*k,28+7*k)
            arm_position = slice(22+7*k,29+7*k)
            arm_upper = slice(3+7*k,10+7*k)
            bounds = m.jnt_range[16+7*k:23+7*k]
            desired = self.upper[arm_upper].copy()
            if not hasattr(self,'arm_targets'):
                self.arm_targets = d.qpos[22:36].copy()
            q_previous = self.arm_targets[7*k:7*k+7].copy()
            kd.qpos[arm_position] = q_previous
            for _ in range(3):
                mj.mj_kinematics(m,kd)
                mj.mj_comPos(m,kd)
                mj.mj_jacSite(m,kd,j[:3],j[3:],2+k)
                p = kd.site_xpos[2+k]
                r = kd.site_xmat[2+k].reshape(3,3)
                err = np.r_[self.palm_target[k]-p,rot_error(self.palm_rotations[k],r)]
                jac = fit_weight[:,None]*j[:,arm]
                normal = jac.T@jac+.0019*np.eye(7)
                delta = np.linalg.solve(normal,jac.T@(fit_weight*err)+.0011*(desired-kd.qpos[arm_position]))
                kd.qpos[arm_position] = np.clip(kd.qpos[arm_position]+np.clip(delta,-.16,.16),bounds[:,0]+.035,bounds[:,1]-.035)
            q = q_previous+np.clip(kd.qpos[arm_position]-q_previous,-.016,.016)
            self.arm_targets[7*k:7*k+7] = q
            self.upper[arm_upper] = (1-self.hand_control)*desired+self.hand_control*q
            mj.mj_jacSite(m,d,j[:3],j[3:],2+k)
            press = self.palm_rotation[:,1] * ((-1 if k==0 else 1)*self.squeeze)
            press[2] += self.upward
            effort[arm] = j[:3,arm].T @ press
        return effort[6:35]

    def accelerations(self):
        # Solve the kinematics for base attitude and height, center of mass
        # motion in the horizontal plane, and motion of both soles.
        d = self.data
        qdd = np.zeros(41)
        qdd[18:35] = np.clip(UPPER_KP*(self.upper-d.qpos[19:36])-UPPER_KD*d.qvel[18:35],-180,180)
        A = np.zeros((18,18))
        b = np.zeros(18)
        A[:2] = self.j_com[:2,:18]
        b[:2] = (self.com_ref_acceleration[:2] + 32*(self.com_ref[:2]-self.com[:2])
                 + 11*(self.com_ref_velocity[:2]-self.com_velocity[:2]) - self.com_bias[:2]
                 - (self.j_com @ qdd)[:2])
        A[2,2] = 1
        b[2] = 115*(self.desired_height-d.qpos[2]) - 19*d.qvel[2]
        A[3:6,3:6] = self.base_rotation
        b[3:6] = (150*rot_error(self.base_ref,self.base_rotation)
                  - 21*(self.base_rotation @ d.qvel[3:6]))
        for k in range(2):
            start = 6+6*k
            A[start:start+6] = self.j_foot[k,:,:18]
            v = self.j_foot[k] @ d.qvel
            in_air = self.swing==k
            kp = 230 if in_air else 35
            kd = 27 if in_air else 10
            b[start:start+3] = (self.foot_acceleration[k]+kp*(self.foot_target[k]-self.foot[k])
                               + kd*(self.foot_velocity[k]-v[:3]))
            b[start+3:start+6] = (kp*rot_error(np.eye(3),self.foot_rotation[k])-kd*v[3:])
            b[start:start+6] -= self.j_foot_dot[k] @ d.qvel
        rhs = np.zeros((18,3))
        rhs[:,0] = b
        rhs[:2,1:] = np.eye(2)
        solution = np.linalg.solve(A,rhs)
        qdd[:18] = np.clip(solution[:,0],-130,130)
        self.accel_map = solution[:,1:]
        return qdd

    def inverse_dynamics(self,qdd):
        m,d = self.model,self.data
        mj.mj_fullM(m,self.mass_matrix,d.qM)
        generalized = self.mass_matrix @ qdd + d.qfrc_bias
        force = generalized[:3].copy()
        moment = self.base_rotation @ generalized[3:6]
        force[2] = max(force[2],70.)
        ground_point = np.mean(self.foot,axis=0)
        moment_ground = moment+cross(d.qpos[:3]-ground_point,force)
        cop = ground_point[:2] + np.array([-moment_ground[1],moment_ground[0]])/force[2]
        left = np.clip((cop[1]-self.foot[1,1])/max(.10,self.foot[0,1]-self.foot[1,1]),.0,1.)
        weights = np.array([left,1-left])
        if self.swing>=0:
            single_support = np.array([self.swing==1,self.swing==0],dtype=float)
            weights = (1-self.swing_blend)*weights + self.swing_blend*single_support
        support = weights @ self.foot
        width = .023 if self.carrying else .019
        offset = np.clip(cop-support[:2],[-.037,-width],[.088,width])
        achieved_point = support + np.r_[offset,0.]
        # Keep the requested wrench inside the ground support area. If needed,
        # trade horizontal tracking acceleration for control of body attitude.
        lever = d.qpos[:3]-achieved_point
        residual = (moment+cross(lever,force))[:2]
        if np.linalg.norm(residual)>.05:
            wrench_map = self.mass_matrix[:6,:18] @ self.accel_map
            moments = self.base_rotation @ wrench_map[3:6]
            moments[:,0] += cross(lever,wrench_map[:3,0])
            moments[:,1] += cross(lever,wrench_map[:3,1])
            change = np.clip(np.linalg.solve(moments[:2],-residual),-9,9)
            qdd[:18] = np.clip(qdd[:18]+self.accel_map @ change,-180,180)
            generalized = self.mass_matrix @ qdd + d.qfrc_bias
            force = generalized[:3].copy()
            moment = self.base_rotation @ generalized[3:6]
        force[2] = max(force[2],70.)
        force[:2] = np.clip(force[:2],-0.5*force[2],0.5*force[2])
        yaw = (moment + cross(lever,force))[2]
        moment_at_foot = cross(np.r_[offset,0],force)
        moment_at_foot[2] += np.clip(yaw,-force[2]*.045,force[2]*.045)
        wrench = np.r_[force,moment_at_foot]
        generalized -= (weights[0]*self.j_foot[0]+weights[1]*self.j_foot[1]).T @ wrench
        return generalized[6:35]

    def step(self,s):
        if s[0]<.24:
            return INITIAL_KP*(self.initial[8:37]-s[8:37])-INITIAL_KD*s[43:72]
        self.measure(s)
        if not self.ready:
            self.initialize()
        self.plan(s)
        if self.hand_control>0:
            effort = self.arms()
        elif self.carrying and not getattr(self,'hand_released',False):
            effort = self.hold_box(s)
        else:
            effort = np.zeros(29)
        qdd = self.accelerations()
        tau = self.inverse_dynamics(qdd)+effort
        a = smooth((s[0]-.24)/.18)
        initial_tau = INITIAL_KP*(self.initial[8:37]-s[8:37])-INITIAL_KD*s[43:72]
        tau = (1-a)*initial_tau + a*tau
        return np.clip(tau,-MAX_TORQUE,MAX_TORQUE)

def main():
    controller = None
    peak_box_height = 0.
    for s in states():
        if controller is None:
            controller = Controller(s)
        peak_box_height = max(peak_box_height,float(s[81]))
        tau = controller.step(s)
        if s[0]>44.7 or s[3]<.25:
            box_rotation = Rotation.from_quat(s[82:86],scalar_first=True).as_matrix()
            bottom = s[81]-np.abs(box_rotation[2]) @ controller.box_half_size
            distance = np.linalg.norm(s[79:81]-controller.target_xy)
            result = {
                'time_s': round(float(s[0]),3),
                'peak_box_height_m': round(peak_box_height,4),
                'box_center_m': s[79:82].round(5).tolist(),
                'distance_to_marker_m': round(float(distance),4),
                'box_bottom_height_m': round(float(bottom),4),
                'box_speed_m_s': round(float(np.linalg.norm(getattr(controller,'box_velocity',np.zeros(3)))),5),
                'hands_released': bool(getattr(controller,'hand_released',False)),
                'palm_center_height_m': controller.data.site_xpos[2:,2].round(4).tolist(),
            }
            print(json.dumps(result),file=sys.stderr,flush=True)
            break
        send(tau)

if __name__=='__main__':
    main()
