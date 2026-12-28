from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from walk_control import LIMIT


def yaw_of(rotation):
    return np.arctan2(rotation[1, 0], rotation[0, 0])


def orientation_error(target, actual):
    return Rotation.from_matrix(target @ actual.T).as_rotvec()


class Robot:
    def __init__(self):
        self.model = mj.MjModel.from_xml_path(str(Path(__file__).with_name('g1_kin.xml')))
        self.data = mj.MjData(self.model)
        self.ik = mj.MjData(self.model)
        self.mass = self.model.body_subtreemass[1]
        self.feet = [self.model.site(side + '_sole').id for side in ('left', 'right')]
        self.hands = [self.model.site(side + '_palm').id for side in ('left', 'right')]
        self.bounds = self.model.jnt_range[1:]
        self.inertia = np.zeros((35, 35))

    def observe(self, state):
        self.data.qpos[:] = state[1:37]
        self.data.qvel[:] = state[37:72]
        mj.mj_fwdPosition(self.model, self.data)
        mj.mj_fwdVelocity(self.model, self.data)

    def jacobian(self, site, data=None):
        data = self.data if data is None else data
        jac = np.empty((6, 35))
        mj.mj_jacSite(self.model, data, jac[:3], jac[3:], site)
        return jac

    def com_jacobian(self):
        jac = np.empty((3, 35))
        mj.mj_jacSubtreeCom(self.model, self.data, jac, 1)
        return jac

    def arm_ik(self, goals, orientations, start=None, preferred=None):
        model, data = self.model, self.ik
        data.qpos[:] = self.data.qpos
        if start is not None:
            data.qpos[22:] = start
        for _ in range(12):
            mj.mj_kinematics(model, data)
            mj.mj_comPos(model, data)
            max_error = 0.
            for i, site in enumerate(self.hands):
                q_indices = slice(22 + 7*i, 29 + 7*i)
                v_indices = slice(21 + 7*i, 28 + 7*i)
                arm = data.qpos[q_indices]
                error = np.r_[goals[i] - data.site_xpos[site],
                              .22 * orientation_error(orientations[i], data.site_xmat[site].reshape(3,3))]
                max_error = max(max_error, np.linalg.norm(error))
                jac = self.jacobian(site, data)[:, v_indices].copy()
                jac[3:] *= .22
                damping = .00017
                bias = .00040 if preferred is not None else 0.
                rhs = jac.T @ error
                if preferred is not None:
                    rhs += bias * (preferred[i*7:(i+1)*7] - arm)
                update = np.linalg.solve(jac.T @ jac + (damping+bias)*np.eye(7), rhs)
                lower = self.bounds[v_indices.start-6:v_indices.stop-6, 0]
                upper = self.bounds[v_indices.start-6:v_indices.stop-6, 1]
                arm[:] = np.clip(arm + np.clip(update, -.22, .22), lower+.009, upper-.009)
            if max_error < .001:
                break
        return data.qpos[22:].copy()

    def arm_command(self, reference, force):
        data = self.data
        q, dq = data.qpos[22:], data.qvel[21:]
        kp = np.tile([100,100,75,94,45,30,32],2)
        kd = np.tile([5,5,4,5,2.2,1.2,1.4],2)
        torque = kp * (reference-q) - kd * dq + data.qfrc_bias[21:]
        external = np.zeros(35)
        for i, site in enumerate(self.hands):
            contribution = self.jacobian(site)[:3].T @ force[i]
            external -= contribution
            torque += contribution[21:]
        return torque, external


class Stance:
    def __init__(self, robot):
        self.robot = robot
        data = robot.data
        self.feet_xyz = data.site_xpos[robot.feet].copy()
        self.feet_xyz[:,2] = np.clip(self.feet_xyz[:,2], -.003, .001)
        self.feet_rot = [
            Rotation.from_euler('z',yaw_of(data.site_xmat[foot].reshape(3,3))).as_matrix()
            for foot in robot.feet
        ]
        self.com_xy = self.feet_xyz.mean(axis=0)[:2] + [.002,0.]
        self.yaw = yaw_of(data.xmat[1].reshape(3,3))

    def control(self, height, pitch, upper_reference, arm_torque, hand_external):
        robot = self.robot
        model, data = robot.model, robot.data
        dq = data.qvel
        qdd = np.zeros(35)
        body_rotation = data.xmat[1].reshape(3,3)
        orientation = Rotation.from_euler('ZYX', [self.yaw,pitch,0.]).as_matrix()
        qdd[2] = 120*(height-data.qpos[2]) + 21*(0.-dq[2])
        qdd[3:6] = 105*(body_rotation.T @ orientation_error(orientation, body_rotation))
        qdd[3:6] += 19*(0.-dq[3:6])
        ref_error = upper_reference-data.qpos[19:]
        qdd[18:] = np.clip(np.r_[[180,180,160], np.tile([110,110,85,100,85,75,75],2)] * ref_error
                            - np.r_[[23,23,24],np.tile([20,20,18,20,13,13,13],2)] * dq[18:], -160, 160)

        feet_jac = np.vstack([robot.jacobian(foot) for foot in robot.feet])
        foot_acceleration = np.zeros(12)
        for i, foot in enumerate(robot.feet):
            row = slice(6*i,6*(i+1))
            dot = np.empty((6,35))
            mj.mj_jacDot(model, data, dot[:3], dot[3:], data.site_xpos[foot], model.site_bodyid[foot])
            pos_error = self.feet_xyz[i]-data.site_xpos[foot]
            rot_error = orientation_error(self.feet_rot[i], data.site_xmat[foot].reshape(3,3))
            foot_acceleration[row] = 100*np.r_[pos_error,rot_error]
            foot_acceleration[row] += 18*(0.-feet_jac[row] @ dq) - dot @ dq

        # Eliminate the leg accelerations using the two fixed-foot constraints.
        leg_jac = feet_jac[:,6:18]
        leg_solve = np.linalg.solve(leg_jac.T@leg_jac + .00008*np.eye(12), leg_jac.T)
        qdd[6:18] = leg_solve @ (foot_acceleration-feet_jac@qdd)
        leg_for_xy = -leg_solve @ feet_jac[:,:2]
        com_jac = robot.com_jacobian()[:2]
        com_acceleration = 30*(self.com_xy-data.subtree_com[1,:2])+11*(0.-com_jac@dq)
        qdd[:2] = np.linalg.solve(com_jac[:,:2]+com_jac[:,6:18]@leg_for_xy,
                                 com_acceleration-com_jac@qdd)
        qdd[:2] = np.clip(qdd[:2],-5,5)
        qdd[6:18] += leg_for_xy @ qdd[:2]

        mj.mj_fullM(model, robot.inertia, data.qM)
        net = robot.inertia@qdd + data.qfrc_bias - hand_external
        # Distribute the support wrench between the two soles.
        map_wrench = feet_jac[:,:6].T
        nominal = np.tile(.5*np.array([0.,0.,robot.mass*9.81,0.,0.,0.]),2)
        compliance = np.tile(.5*np.array([1.,1.,1.,.002,.028,.004]),2)
        weighted = compliance[:,None]*map_wrench.T
        wrench = nominal + weighted@np.linalg.solve(map_wrench@weighted,net[:6]-map_wrench@nominal)
        torque = (net-feet_jac.T@wrench)[6:]
        torque[:12] -= 1.0*dq[6:18]
        torque[12:15] = data.qfrc_bias[18:21] + np.array([130.,140.,155.])*ref_error[:3] - 9*dq[18:21]
        torque[15:] = arm_torque
        return np.clip(torque,-LIMIT,LIMIT)
