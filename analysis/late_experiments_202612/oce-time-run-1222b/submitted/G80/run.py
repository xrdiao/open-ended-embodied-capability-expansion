import os
os.environ['OPENBLAS_NUM_THREADS'] = '1'
os.environ['OMP_NUM_THREADS'] = '1'

import sys

import mujoco as mj
import numpy as np
from scipy.linalg import cho_factor, cho_solve, solve
from scipy.spatial.transform import Rotation

from g1 import send, states
from model import model, set_kinematics
from motion import FOOT_NAMES, SOLE, Motion

TORQUE_LIMIT = np.array([88,139,88,139,50,50]*2 + [88,50,50] + [25,25,25,25,25,5,5]*2)
WRENCH_SCALE = np.array([170.,170.,170.,15.,15.,15.])


def orientation_error(wanted, actual):
    return (wanted*Rotation.from_matrix(actual).inv()).as_rotvec()


def foot_map(m, d, foot):
    point = d.xpos[foot] + d.xmat[foot].reshape(3,3) @ SOLE
    jac = np.zeros((6,m.nv))
    deriv = np.zeros_like(jac)
    mj.mj_jac(m,d,jac[:3],jac[3:],point,foot)
    mj.mj_jacDot(m,d,deriv[:3],deriv[3:],point,foot)
    return point,jac,deriv@d.qvel


def wrench_bounds(limits, mass):
    blocks = len(limits)
    rows = np.zeros((12*blocks,6*blocks))
    values = np.zeros(12*blocks)
    local = np.array([
        [0,0,-1,0,0,0], [0,0,1,0,0,0],
        [1,0,-.56,0,0,0], [-1,0,-.56,0,0,0],
        [0,1,-.56,0,0,0], [0,-1,-.56,0,0,0],
        [0,0,-.022,1,0,0], [0,0,-.022,-1,0,0],
        [0,0,-.071,0,1,0], [0,0,-.070,0,-1,0],
        [0,0,-.023,0,0,1], [0,0,-.023,0,0,-1],
    ])
    for j,maximum in enumerate(limits):
        rows[j*12:j*12+12,j*6:j*6+6] = local*WRENCH_SCALE
        values[j*12+1] = maximum*mass*9.81
    return rows,values


def constrained_minimum(hessian, linear, eq, rhs, bounds, limit, warm):
    factor = cho_factor(hessian,check_finite=False)
    inv = cho_solve(factor,np.column_stack((linear,eq.T,bounds.T)),check_finite=False)
    free = inv[:,0]
    equality = inv[:,1:1+len(eq)]
    inequalities = inv[:,1+len(eq):]
    projection = solve(eq@equality,np.column_stack((rhs-eq@free,eq@inequalities)),
                       assume_a='pos',check_finite=False)
    free = free+equality@projection[:,0]
    inequalities -= equality@projection[:,1:]
    gram = bounds@inequalities
    error = bounds@free-limit
    if np.max(error)<=1.e-5:
        return free, []
    active = list(warm)
    dual = np.zeros(len(error))
    gram = (gram+gram.T)*.5
    gram.flat[::len(gram)+1] += 1.e-6
    for _ in range(40):
        if active:
            active_array = np.asarray(active)
            inside = solve(gram[np.ix_(active_array,active_array)],error[active_array],
                           assume_a='pos',check_finite=False)
            if np.min(inside)<-1.e-8:
                del active[int(np.argmin(inside))]
                continue
            dual[:] = 0.
            dual[active_array] = inside
        else:
            dual[:] = 0.
        gap = error-gram@dual
        if active:
            gap[active_array] = -np.inf
        worst = int(np.argmax(gap))
        if gap[worst]<1.e-4:
            break
        active.append(worst)
    return free-inequalities@dual, active


class Controller:
    def __init__(self, initial):
        self.m = model()
        self.m.opt.disableflags |= mj.mjtDisableBit.mjDSBL_CONTACT
        self.d = mj.MjData(self.m)
        self.ahead = mj.MjData(self.m)
        self.motion = Motion(self.m,initial[1:37])
        self.foot_ids = [self.m.body(name).id for name in FOOT_NAMES]
        self.mass = self.m.body_subtreemass[1]
        self.mass_matrix = np.zeros((35,35))
        self.jcom = np.zeros((3,35))
        self.jcom_ahead = self.jcom.copy()
        self.previous_contacts = ()
        self.active = []
        self.previous_com_vel = None
        self.previous_com_accel = np.zeros(2)
        self.com_disturbance = np.zeros(2)

    def step(self,s):
        m,d,p = self.m,self.d,self.motion
        t = min(float(s[0]),p.end+1.9)
        d.qpos[:] = s[1:37]
        d.qvel[:] = s[37:72]
        mj.mj_fwdPosition(m,d)
        mj.mj_fwdVelocity(m,d)
        mj.mj_fullM(m,self.mass_matrix,d.qM)
        mj.mj_jacSubtreeCom(m,d,self.jcom,1)
        com = d.subtree_com[1]
        com_vel = self.jcom @ d.qvel
        qpos_next = d.qpos.copy()
        epsilon = .0005
        mj.mj_integratePos(m,qpos_next,d.qvel,epsilon)
        set_kinematics(m,self.ahead,qpos_next)
        mj.mj_jacSubtreeCom(m,self.ahead,self.jcom_ahead,1)
        com_bias = (self.jcom_ahead-self.jcom) @ d.qvel / epsilon

        foot_rot = p.foot_angles(t)
        desired_points = p.feet(t) + Rotation.from_euler('xyz',foot_rot).apply(np.tile(SOLE,(2,1)))
        expected = p.contact_limits(t)
        stance = tuple(np.flatnonzero(expected>0.))
        nvar = 35+6*len(stance)
        eq = np.zeros((6,nvar))
        eq[:,:35] = self.mass_matrix[:6]
        joint_map = np.zeros((29,nvar))
        joint_map[:,:35] = self.mass_matrix[6:]
        tasks = []
        targets = []

        def task(jac, accel, weight):
            piece = np.zeros((len(jac),nvar))
            weight = np.broadcast_to(weight,(len(jac),))
            piece[:,:35] = jac*weight[:,None]
            tasks.append(piece)
            targets.append(weight*accel)

        eye = np.eye(35)
        joint_error = p.joints(t)-d.qpos[7:]
        joint_vel_error = p.joints(t,1)-d.qvel[6:]
        kp = np.array([110,110,90,125,80,80]*2+[140,140,150]+[170,175,155,190,105,105,105]*2)
        kd = np.array([16,16,14,17,13,13]*2+[19,19,20]+[23,23,20,24,15,15,15]*2)
        joint_accel = np.clip(p.joints(t,2),-120.,120.)+kp*joint_error+kd*joint_vel_error
        task(eye[6:],joint_accel,
             [.105,.115,.10,.13,.08,.08]*2+[.43,.44,.44]+[.39,.39,.35,.39,.15,.15,.15]*2)

        base_rot = Rotation.from_euler('xyz',p.base(t))
        base_mat = d.xmat[1].reshape(3,3)
        rot_err = orientation_error(base_rot,base_mat)
        ang_vel = base_mat @ d.qvel[3:6]
        ang = p.base(t,2)+140.*rot_err+22.*(p.base(t,1)-ang_vel)
        task(base_mat @ eye[3:6],ang,[1.45,1.6,2.3])
        height_accel = p.height(t,2)+125.*(p.height(t)-s[3])+21.*(p.height(t,1)-d.qvel[2])
        task(eye[2:3],np.array([height_accel]),4.5)

        com_goal = p.horizontal(t)
        com_accel = p.horizontal(t,2)+96.*(com_goal-com[:2])+20.*(p.horizontal(t,1)-com_vel[:2])
        if self.previous_com_vel is not None and t>.18:
            measured_accel = (com_vel[:2]-self.previous_com_vel)*500.
            residual = np.clip(measured_accel-self.previous_com_accel,-4.,4.)
            self.com_disturbance += .032*(residual-self.com_disturbance)
        self.previous_com_vel = com_vel[:2].copy()
        task(self.jcom[:2],com_accel-com_bias[:2]-self.com_disturbance,6.0)

        for i,id_ in enumerate(self.foot_ids):
            pos,jac,bias = foot_map(m,d,id_)
            rot_mat = d.xmat[id_].reshape(3,3)
            ref_rotation = Rotation.from_euler('xyz',foot_rot[i])
            err = orientation_error(ref_rotation,rot_mat)
            vel = jac @ d.qvel
            if i in stance:
                block = stance.index(i)
                wmap = np.zeros((6,6))
                yaw = Rotation.from_euler('z', np.arctan2(rot_mat[1,0],rot_mat[0,0])).as_matrix()
                wmap[:3,:3] = yaw*WRENCH_SCALE[:3]
                wmap[3:,3:] = yaw*WRENCH_SCALE[3:]
                effect = jac.T @ wmap
                col = slice(35+6*block,41+6*block)
                eq[:,col] = -effect[:6]
                joint_map[:,col] = -effect[6:]
                angular = np.array([120.,120.,35.])*err-np.array([16.,16.,8.])*vel[3:]
                vertical = np.clip(-145.*pos[2]-19.*vel[2],-7.,7.)
                linear = np.array([-15.*vel[0],-15.*vel[1],vertical])
                task(jac,np.r_[linear,angular]-bias,[17.,17.,20.,2.5,2.5,2.8])
            else:
                error = desired_points[i]-pos
                target_vel = p.feet(t,1)[i] + np.cross(p.foot_angles(t,1)[i],
                                                        desired_points[i]-p.feet(t)[i])
                linear = p.feet(t,2)[i] + 650.*error + 42.*(target_vel-vel[:3])
                angular = p.foot_angles(t,2)[i]+310.*err+28.*(p.foot_angles(t,1)[i]-vel[3:])
                task(jac,np.r_[linear,angular]-bias,[12.,12.,15.,2.8,2.8,2.3])

        matrix = np.concatenate(tasks)
        target = np.concatenate(targets)
        h = matrix.T@matrix
        h.flat[::nvar+1] += np.r_[np.full(35,.012),np.tile([.17,.17,.045,.15,.15,.17],len(stance))]
        h += .000035*(joint_map.T@joint_map)
        linear = matrix.T@target
        friction = -d.qfrc_passive[6:]
        linear -= .000035*joint_map.T@(d.qfrc_bias[6:]+friction)
        bounds,limit = wrench_bounds(expected[list(stance)],self.mass)
        bounds = np.pad(bounds,((0,0),(35,0)))
        if stance!=self.previous_contacts:
            self.active = []
            self.previous_contacts = stance
        sol,self.active = constrained_minimum(h,linear,eq,-d.qfrc_bias[:6],bounds,limit,self.active)
        raw = joint_map@sol+d.qfrc_bias[6:]+friction
        self.previous_com_accel = (self.jcom@sol[:35]+com_bias)[:2]
        return np.clip(raw, -TORQUE_LIMIT, TORQUE_LIMIT)


def main():
    observations = iter(states())
    initial = next(observations, None)
    if initial is None:
        return

    controller = Controller(initial)
    send(controller.step(initial))
    for obs in observations:
        if obs[0] >= controller.motion.end + 2.5 - 1.e-9:
            angle = 2.*np.arctan2(np.linalg.norm(obs[5:8]), abs(obs[4]))
            speed = np.linalg.norm(obs[37:40])
            angular_speed = np.linalg.norm(obs[40:43])
            print(f't={obs[0]:.3f} s, height={obs[3]:.4f} m, tilt={np.degrees(angle):.3f} deg, '
                  f'speed={speed:.5f} m/s, angular_speed={angular_speed:.5f} rad/s',
                  file=sys.stderr)
            return
        send(controller.step(obs))


if __name__ == '__main__':
    main()
