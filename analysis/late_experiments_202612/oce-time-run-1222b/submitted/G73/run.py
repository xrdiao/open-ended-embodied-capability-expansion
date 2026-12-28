import os
import sys
from pathlib import Path

# The inverse dynamics solves many small linear systems on a single CPU.
os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"
os.environ["MKL_NUM_THREADS"] = "1"

import mujoco as mj
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.linalg import cho_factor, cho_solve

from g1 import send, states


HERE = Path(__file__).resolve().parent
DT = .002
STAND_TIME = 3.
LEG_LIMIT = [88, 139, 88, 139, 50, 50]
ARM_LIMIT = [25, 25, 25, 25, 25, 5, 5]
LIMIT = np.array(LEG_LIMIT * 2 + [88, 50, 50] + ARM_LIMIT * 2)
FEET = ("left_ankle_roll_link", "right_ankle_roll_link")
# Corner locations in the ankle roll frame. Forces act at the soles.
SOLE = np.array([[-.05, .025, -.035], [-.05, -.025, -.035], [.12, .030, -.035], [.12, -.030, -.035]])
FRICTION = .42 / np.sqrt(2)
CONTACT_RAYS = np.array([[FRICTION, FRICTION, 1], [FRICTION, -FRICTION, 1],
                         [-FRICTION, FRICTION, 1], [-FRICTION, -FRICTION, 1]]).T
NV = 35
NU = 29
NVAR = NU + 32
ROOT_KP = np.array([175., 185., 255.])
ROOT_KD = np.array([26., 28., 31.])
ORIENTATION_KP = np.array([280., 280., 170.])
ORIENTATION_KD = np.array([30., 30., 22.])
JOINT_KP = np.array([185.] * 12 + [340.] * 3 + [510.] * 14)
JOINT_KD = np.array([20.] * 12 + [28.] * 3 + [37.] * 14)
POSE_WEIGHTS = np.array([2.5, 3.0, 4.2, 1.75, 1.75, 1.1]
                        + [.26] * 12 + [1.1] * 3 + [1.15] * 14)
FOOT_WEIGHTS = np.array([6.8, 6.8, 6.8, 3.5, 3.5, 2.5])


def smoothstep(x):
    x = np.clip(x, 0., 1.)
    return x * x * (3. - 2. * x)


class Dance:
    def __init__(self):
        self.model = mj.MjModel.from_xml_path(str(HERE / "g1_dynamics.xml"))
        self.data = mj.MjData(self.model)
        with np.load(HERE / "trajectory.npz") as reference:
            time = reference["time"]
            self.end = float(time[-1])
            self.pose = CubicSpline(time, reference["pose"], bc_type="clamped")
            self.foot = CubicSpline(time, reference["foot_position"], bc_type="clamped")
            self.foot_yaw = CubicSpline(time, reference["foot_yaw"], bc_type="clamped")
            self.com = CubicSpline(time, reference["com"], bc_type="clamped")
        self.feet = [self.model.body(name).id for name in FEET]
        self.mass = np.empty((NV, NV))
        self.jpos = np.empty((3, NV))
        self.jrot = np.empty((3, NV))
        self.com_jac = np.empty((3, NV))
        self.com_jac_prev = None
        self.sol = np.zeros(NVAR)
        self.qp_workspace = np.empty((NVAR, NVAR + 7))
        self.control_map = np.zeros((NV, NVAR))
        self.control_map[6:, :NU] = np.eye(NU)
        self.bounds = np.r_[LIMIT, np.zeros(32)]
        self.lower = np.r_[-LIMIT, np.zeros(32)]
        self.target_quat = np.zeros(4)
        self.rot_error = np.zeros(3)
        self.reg = np.r_[np.full(NU, .007), np.full(32, .004)]
        self.reg[4:6] = .012
        self.reg[10:12] = .012

    def torque(self, state):
        time = state[0]
        phase = min(time, self.end)
        q = self.pose(phase)
        if phase >= self.end:
            qv = np.zeros_like(q)
            qa = np.zeros_like(q)
            fpv = np.zeros((2, 3))
            fpa = fpv
            fyv = np.zeros(2)
            fya = fyv
            cv = np.zeros(3)
            ca = cv
        else:
            qv = self.pose(phase, 1)
            qa = self.pose(phase, 2)
            fpv = self.foot(phase, 1)
            fpa = self.foot(phase, 2)
            fyv = self.foot_yaw(phase, 1)
            fya = self.foot_yaw(phase, 2)
            cv = self.com(phase, 1)
            ca = self.com(phase, 2)

        d, m = self.data, self.model
        d.qpos[:] = state[1:37]
        d.qvel[:] = state[37:72]
        mj.mj_fwdPosition(m, d)
        mj.mj_fwdVelocity(m, d)
        mj.mj_fullM(m, self.mass, d.qM)
        v = d.qvel
        yaw_quat = np.array([np.cos(q[3] / 2), 0., 0., np.sin(q[3] / 2)])
        mj.mju_subQuat(self.rot_error, yaw_quat, d.qpos[3:7])

        root_acc = qa[:3] + ROOT_KP * (q[:3] - d.qpos[:3]) + ROOT_KD * (qv[:3] - v[:3])
        rate = np.array([0., 0., qv[3]])
        ang_acc = np.array([0., 0., qa[3]]) + ORIENTATION_KP * self.rot_error
        ang_acc += ORIENTATION_KD * (rate - v[3:6])
        joint_acc = qa[4:] + JOINT_KP * (q[4:] - d.qpos[7:]) + JOINT_KD * (qv[4:] - v[6:])

        operators = [np.diag(POSE_WEIGHTS)]
        target = [POSE_WEIGHTS * np.r_[root_acc, ang_acc, joint_acc]]

        mj.mj_jacSubtreeCom(m, d, self.com_jac, 1)
        com_dot = self.com_jac @ v
        com_bias = np.zeros(3)
        if self.com_jac_prev is not None:
            com_bias = (self.com_jac - self.com_jac_prev) @ v / DT
        self.com_jac_prev = self.com_jac.copy()
        com_acc = ca + np.array([155., 190., 0.]) * (self.com(phase) - d.subtree_com[1]) + 24. * (cv - com_dot)
        operators.append(24. * self.com_jac[:2])
        target.append(24. * (com_acc - com_bias)[:2])

        fp = self.foot(phase)
        fy = self.foot_yaw(phase)
        # Bring the initial wide stance in while the feet are above the floor.
        startup = 1. - smoothstep((time - .025) / .065)
        foot_kp = np.array([750., 750. + 2550. * startup, 790.])
        foot_kd = np.array([47., 47. + 48. * startup, 47.])
        for i, body in enumerate(self.feet):
            p = d.xpos[body]
            r = d.xmat[body].reshape(3, 3)
            mj.mj_jacBody(m, d, self.jpos, self.jrot, body)
            jac = np.vstack((self.jpos, self.jrot))
            velocity = jac @ v
            mj.mj_jacDot(m, d, self.jpos, self.jrot, p, body)
            bias = np.vstack((self.jpos, self.jrot)) @ v

            lifted = smoothstep((fp[i, 2] - .036) / .012)
            pos_error = fp[i] - p
            point_positions = p + SOLE @ r.T
            closest_height = point_positions[:, 2].min()
            supported = (1. - lifted) * smoothstep((.004 - closest_height) / .003)
            # A planted foot targets zero horizontal motion until the next lift.
            pos_error[:2] *= 1.0 - supported
            pos_error[2] -= .0015 * (1 - lifted)
            pos_error[2] += .018 * startup
            pos_acc = (1. - supported) * fpa[i] + foot_kp * pos_error
            pos_acc += foot_kd * ((1. - supported) * fpv[i] - velocity[:3])
            self.target_quat[:] = [np.cos(fy[i] / 2), 0., 0., np.sin(fy[i] / 2)]
            mj.mju_subQuat(self.rot_error, self.target_quat, d.xquat[body])
            ang = np.array([0., 0., fya[i]]) + r @ (430. * self.rot_error)
            ang += 36. * (np.array([0., 0., fyv[i]]) - velocity[3:])
            operators.append(FOOT_WEIGHTS[:, None] * jac)
            target.append(FOOT_WEIGHTS * (np.r_[pos_acc, ang] - bias))

            for j, point in enumerate(point_positions):
                idx = NU + (i * 4 + j) * 4
                cols = slice(idx, idx + 4)
                mj.mj_jac(m, d, self.jpos, None, point, body)
                self.control_map[:, cols] = self.jpos.T @ CONTACT_RAYS
                near_ground = smoothstep((.003 - point[2]) / .004)
                self.bounds[cols] = 1e-7 + 115. * near_ground * (1. - .995 * lifted)

        # Substitute the rigid-body equations into the acceleration objective.
        # The decision variables are motor torques and nonnegative contact forces
        # along the rays of each sole corner's friction pyramid.
        task = np.vstack(operators)
        desired = np.concatenate(target)
        factor = cho_factor(self.mass, lower=True, check_finite=False)
        dynamics = cho_solve(factor, task.T, check_finite=False).T
        response = dynamics @ self.control_map
        bias_force = d.qfrc_bias - d.qfrc_passive
        upper = slice(18, None)
        preview = v[upper] + .018 * joint_acc[12:]
        bias_force[upper] += .84 * m.dof_frictionloss[upper] * np.tanh(preview / .17)
        desired += dynamics @ bias_force
        hessian = response.T @ response
        hessian.flat[::NVAR + 1] += self.reg
        gradient = -(response.T @ desired)
        np.clip(self.sol, self.lower, self.bounds, out=self.sol)
        rank = mj.mju_boxQP(self.sol, self.qp_workspace, None, hessian, gradient, self.lower, self.bounds)
        if rank < 0:
            return np.clip(55. * (q[4:] - d.qpos[7:]) - 3. * v[6:], -LIMIT, LIMIT)
        return self.sol[:NU].copy()


def main():
    controller = Dance()
    with np.load(HERE / "reference.npz") as reference:
        reference_steps = np.rint(reference["time"] / DT).astype(int)
        reference_pos = reference["xyz"]
        reference_quat = reference["wxyz"]
        body_ids = [controller.model.body(name).id for name in reference["body"]]

    frame = 0
    position_error = 0.
    orientation_error = 0.
    end = controller.end + STAND_TIME
    max_standing_speed = 0.
    max_standing_turn_rate = 0.
    for step, state in enumerate(states()):
        tau = controller.torque(state)
        time = state[0]
        send(tau)
        if frame < len(reference_steps) and step == reference_steps[frame]:
            pos = controller.data.xpos[body_ids]
            quat = controller.data.xquat[body_ids]
            position_error += np.linalg.norm(pos - reference_pos[frame], axis=1).mean()
            alignment = np.abs(np.sum(quat * reference_quat[frame], axis=1))
            orientation_error += 2. * np.degrees(np.arccos(np.minimum(1., alignment))).mean()
            frame += 1
        if step % 500 == 0:
            foot_height = controller.data.xpos[controller.feet, 2].round(3)
            print(f"{time:.2f} pelvis={state[1:4].round(3)} ankle_height={foot_height}", file=sys.stderr)
        if time >= end - 1.:
            max_standing_speed = max(max_standing_speed, np.linalg.norm(state[37:40]))
            max_standing_turn_rate = max(max_standing_turn_rate, np.linalg.norm(state[40:43]))
        if time >= end:
            print(f"tracked_frames={frame} mean_position_error_m={position_error / frame:.5f} "
                  f"mean_orientation_error_deg={orientation_error / frame:.3f}", file=sys.stderr)
            print(f"standing_max_speed_m_s={max_standing_speed:.5f} "
                  f"standing_max_turn_rate_rad_s={max_standing_turn_rate:.5f}", file=sys.stderr)
            break


if __name__ == "__main__":
    main()
