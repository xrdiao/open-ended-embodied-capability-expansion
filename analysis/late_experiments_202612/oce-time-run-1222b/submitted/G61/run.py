import os
import sys

sys.dont_write_bytecode = True
os.environ['OPENBLAS_NUM_THREADS'] = '1'
os.environ['OMP_NUM_THREADS'] = '1'

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from g1 import send, states
from model import CORNERS, FOOT_NAMES, SOLE_HEIGHT, make_model
from trajectory import FINISH, SAMPLE, Trajectory, smoothstep

TORQUE_LIMIT = np.array([88,139,88,139,50,50]*2 + [88,50,50] + [25,25,25,25,25,5,5]*2)
UPPER_RATE = np.array([20, 20, 20] + [23, 23, 20, 23, 16, 16, 16] * 2)
ARM_KP = np.array([0, 0, 0] + [10, 10, 8, 12, 3.5, 3.5, 2.5] * 2)
ARM_KD = np.array([0, 0, 0] + [.6, .6, .45, .5, .18, .13, .10] * 2)
UPDATE = .002

def angle_error(target, current):
    return Rotation.from_matrix(target @ current.T).as_rotvec()

def yaw_matrix(yaw):
    co, si = np.cos(yaw), np.sin(yaw)
    return np.array([[co,-si,0], [si,co,0], [0,0,1]])

class Controller:
    def __init__(self, first):
        self.model = make_model()
        self.data = mj.MjData(self.model)
        self.foot_ids = [self.model.body(name).id for name in FOOT_NAMES]
        self.mass = self.model.body_mass.sum()
        self.M = np.zeros((35,35))
        self.j = np.zeros((2,6,35))
        self.jd = np.zeros((6,35))
        self.load(first)
        self.plan = Trajectory(self.model, self.data)
        self.integral = np.zeros(2)
        self.reference_ids = [self.model.body(name).id for name in self.plan.reference_names]
        self.position_errors = []
        self.rotation_errors = []
        self.hold = []

    def load(self, state):
        self.data.qpos[:] = state[1:37]
        self.data.qvel[:] = state[37:72]
        mj.mj_fwdPosition(self.model, self.data)
        mj.mj_fwdVelocity(self.model, self.data)

    def contact_wrench(self, desired, feet, rotations, gaps, lower, upper, alpha_hint, time):
        """Distribute the net wrench over the active soles with bounded pressure centers."""
        data = self.data
        root = data.qpos[:3]
        rotation = data.xmat[1].reshape(3,3)
        force = desired[:3].copy()
        moment = rotation @ desired[3:6]
        startup = 1 - smoothstep((time-.12)/.10)
        width = .031 - startup*.025
        enable = 1 - smoothstep((gaps.min()-(.004-.003*startup)) / width)
        height = max(root[2], .25)
        fz_reference = np.clip(force[2], self.mass*3., self.mass*(17. + 11.*startup))
        wanted = root[:2] - (force[:2]*height + np.array([moment[1],-moment[0]]))/fz_reference
        foot_center = feet[:, :2] + rotations[:, :2, 0]*.031
        vector = foot_center[0] - foot_center[1]
        geometric = (wanted-foot_center[1]) @ vector / max(vector@vector,.002)
        actual_contact = 1 - smoothstep((gaps-.008)/.027)
        allow_left = max(lower, min(upper, 1-actual_contact[1]))
        allow_right = min(upper, max(lower, actual_contact[0]))
        if allow_left > allow_right:
            allow_left = allow_right = np.clip(alpha_hint, lower, upper)
        alpha = np.clip(.95*geometric + .05*alpha_hint, allow_left, allow_right)
        weight = np.array([alpha, 1-alpha])
        shift = wanted - weight@foot_center
        points = np.zeros((2,3))
        for side in range(2):
            axes = rotations[side, :2, :2]
            local = axes.T@shift
            local = np.clip(local, [-.066,-.021], [.074,.021])
            points[side,:2] = foot_center[side] + axes@local
        cop = weight @ points[:, :2]
        force[:2] += .72*(wanted-cop)*fz_reference/height
        force[:2] = np.clip(force[:2], -.45*fz_reference, .45*fz_reference)
        force[2] = fz_reference
        force *= enable
        yaw_from_force = np.cross(np.r_[cop,0.] - root, force)[2]
        yaw_moment = np.clip(moment[2] - yaw_from_force, -.023*force[2], .023*force[2])
        generalized = np.zeros(35)
        for side in range(2):
            local_force = weight[side]*force
            local_moment = np.cross(points[side]-feet[side], local_force)
            local_moment[2] += weight[side]*yaw_moment
            generalized += self.j[side].T @ np.r_[local_force, local_moment]
        return generalized

    def torques(self, state):
        t = state[0]
        self.load(state)
        m, d = self.model, self.data
        pos, vel = d.qpos, d.qvel
        mj.mj_fullM(m, self.M, d.qM)
        mass = self.M
        bias = d.qfrc_bias.copy()
        feet = d.xpos[self.foot_ids]
        foot_rot = d.xmat[self.foot_ids].reshape(2,3,3)
        gaps = (feet[:, None, 2] + np.einsum('ij,kj->ki', CORNERS, foot_rot[:, 2])).min(axis=1) - .005

        plan = self.plan
        com = d.subtree_com[1].copy()
        com_jac = mass[:3]/self.mass
        com_vel = com_jac @ vel
        com_bias = bias[:3]/self.mass - [0,0,9.81]
        com_pos_error = plan.com(t) - com
        com_vel_error = plan.com(t,1) - com_vel
        self.integral = np.clip(self.integral + UPDATE*com_pos_error[:2], -.07, .07)
        com_acc = plan.com(t,2) + [40,42,85]*com_pos_error + [12,12.5,19]*com_vel_error
        com_acc[:2] += 8*self.integral
        com_acc = np.clip(com_acc, [-8,-8,-9], [8,8,9+10*(1-smoothstep((t-.16)/.18))])

        base_rot = d.xmat[1].reshape(3,3)
        target_rot = Rotation.from_euler('xyz', plan.base_rot(t)).as_matrix()
        base_error = base_rot.T @ angle_error(target_rot, base_rot)
        base_acc = (base_rot.T @ plan.base_rot(t, 2) + [115, 125, 105]*base_error
                    + [18, 19, 16]*(base_rot.T @ plan.base_rot(t, 1) - vel[3:6]))
        base_acc = np.clip(base_acc, -45, 45)

        target_feet = plan.feet(t)
        target_yaw = plan.yaw(t)
        target_feet_vel = plan.feet(t,1)
        target_yaw_vel = plan.yaw(t,1)
        target_feet_acc = np.clip(plan.feet(t,2), -24, 24)
        target_yaw_acc = np.clip(plan.yaw(t,2), -30, 30)
        task_foot = np.empty((2,6))
        for side, foot in enumerate(self.foot_ids):
            jac = self.j[side]
            jd = self.jd
            mj.mj_jacBody(m, d, jac[:3], jac[3:], foot)
            mj.mj_jacDot(m, d, jd[:3], jd[3:], feet[side], foot)
            speed = jac @ vel
            swing = smoothstep((target_feet[side,2]-SOLE_HEIGHT)/.027)
            stiffness = 135 + 230*swing
            damping = 22 + 10*swing
            target_orientation = yaw_matrix(target_yaw[side])
            linear = (target_feet_acc[side] + stiffness*(target_feet[side]-feet[side])
                      + damping*(target_feet_vel[side]-speed[:3]))
            angular = (np.array([0.,0.,target_yaw_acc[side]])
                       + 185*angle_error(target_orientation, foot_rot[side])
                       + 25*(np.array([0.,0.,target_yaw_vel[side]])-speed[3:]))
            task_foot[side] = np.r_[np.clip(linear, -36, 36), np.clip(angular, -80, 80)] - jd@vel

        angle = plan.angles(t)
        joint_velocity = plan.angles(t,1)
        joint_acceleration = np.clip(plan.angles(t,2), -140,140)
        upper = (joint_acceleration[12:] + UPPER_RATE**2*(angle[12:]-pos[19:])
                 + 1.8*UPPER_RATE*(joint_velocity[12:]-vel[18:]))
        upper = np.clip(upper, -180, 180)

        # First solve the tracking tasks to obtain a requested floating-base wrench.
        kinematics = np.zeros((18,18))
        kinematics[:3] = com_jac[:,:18]
        kinematics[3:6,3:6] = np.eye(3)
        kinematics[6:] = self.j[:,:,:18].reshape(12,18)
        foot_rhs = task_foot.ravel()
        reference_rhs = np.r_[com_acc-com_bias-com_jac[:,18:]@upper, base_acc, foot_rhs]
        expected = np.linalg.solve(kinematics, reference_rhs)
        desired = mass[:6,:18] @ expected + mass[:6,18:] @ upper + bias[:6]

        index = min(int(t/SAMPLE), len(plan.alpha)-2)
        fraction = np.clip(t/SAMPLE - index, 0, 1)
        lower, upper_alpha = (1-fraction)*plan.limits[index] + fraction*plan.limits[index+1]
        alpha_hint = (1-fraction)*plan.alpha[index] + fraction*plan.alpha[index+1]
        contact = self.contact_wrench(
            desired, feet, foot_rot, gaps, lower, upper_alpha, alpha_hint, t
        )
        # Recompute the base and leg accelerations from the feasible contact wrench.
        dynamics = kinematics.copy()
        dynamics[:6] = mass[:6,:18]
        planted_rhs = np.r_[contact[:6] - bias[:6] - mass[:6,18:] @ upper, foot_rhs]
        acceleration = np.r_[np.linalg.solve(dynamics, planted_rhs), upper]
        acceleration[6:18] = np.clip(acceleration[6:18], -260, 260)
        torque = (mass@acceleration + bias - contact - d.qfrc_passive)[6:]

        step = round(t/UPDATE)
        if t <= plan.reference_time[-1] + .0001 and step % round(SAMPLE/UPDATE) == 0:
            frame = round(t/SAMPLE)
            self.position_errors.append(np.linalg.norm(
                d.xpos[self.reference_ids] - plan.reference_xyz[frame], axis=1
            ))
            alignment = np.sum(d.xquat[self.reference_ids]*plan.reference_quat[frame], axis=1)
            self.rotation_errors.append(2*np.arccos(np.clip(np.abs(alignment),0,1)))
        if t >= FINISH - 1.:
            tilt = np.arccos(np.clip(base_rot[2,2],-1,1))
            self.hold.append(np.r_[np.linalg.norm(vel[:3]), np.linalg.norm(vel[3:6]), tilt, pos[2]])
        torque[12:] += (ARM_KP*(angle[12:]-pos[19:])
                        + ARM_KD*(joint_velocity[12:]-vel[18:]))
        return np.clip(torque, -TORQUE_LIMIT, TORQUE_LIMIT)

def main():
    controller = None
    for state in states():
        if state[0] >= FINISH:
            break
        if controller is None:
            controller = Controller(state)
        command = controller.torques(state)
        send(command)
    if controller is not None:
        position = np.asarray(controller.position_errors)
        rotation = np.asarray(controller.rotation_errors)
        if len(position):
            print(f'Reference samples {len(position)}', file=sys.stderr)
            for name, group in (('pelvis',[0]), ('ankles',[4,10]), ('wrists',[7,13]),
                                ('all reference bodies',slice(None))):
                rms = np.sqrt(np.mean(position[:,group]**2))
                angle = np.rad2deg(np.sqrt(np.mean(rotation[:,group]**2)))
                print(f'{name} RMS {rms:.4f} m, {angle:.2f} deg', file=sys.stderr)
        if controller.hold:
            hold = np.asarray(controller.hold)
            speed, spin = np.sqrt(np.mean(hold[:,:2]**2, axis=0))
            peak_tilt = np.rad2deg(hold[:,2].max())
            print(f'Final second RMS {speed:.5f} m/s, {spin:.5f} rad/s, '
                  f'peak tilt {peak_tilt:.2f} deg, pelvis height {hold[-1,3]:.4f} m',
                  file=sys.stderr)

if __name__ == '__main__':
    main()
