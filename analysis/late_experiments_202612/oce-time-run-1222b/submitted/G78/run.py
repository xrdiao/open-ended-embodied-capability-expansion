import os

os.environ['OPENBLAS_NUM_THREADS'] = '1'
os.environ['OMP_NUM_THREADS'] = '1'

import sys
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.linalg import cho_factor, cho_solve, solve
from scipy.spatial.transform import Rotation

from g1 import send, states

DIRECTORY = Path(__file__).resolve().parent
DANCE_DURATION = 10.0
END_TIME = DANCE_DURATION + 3.0
STEPS = (
    (1.22, 1.78, 0),
    (2.22, 2.78, 1),
    (3.22, 3.78, 0),
    (4.22, 4.78, 1),
    (5.22, 5.78, 1),
    (6.22, 6.78, 0),
    (7.22, 7.78, 1),
    (8.22, 8.78, 0),
)
SOLE = np.array([.035, 0., -.035])
FORCE_SCALE = np.array([100., 100., 330., 8., 26., 8.])
TORQUE_LIMIT = np.array([88, 139, 88, 139, 50, 50] * 2 + [88, 50, 50] + [25, 25, 25, 25, 25, 5, 5] * 2)
JOINT_KP = np.array([110, 105, 110, 135, 100, 115] * 2 + [240, 245, 240] + [440, 490, 390, 410, 140, 180, 180] * 2)
JOINT_KD = 1.75 * np.sqrt(JOINT_KP)
JOINT_WEIGHT = np.array([1.0, .95, 1.45, .95, .95, .90] * 2 + [2.8, 2.8, 2.8] + [2.3, 2.3, 2.3, 2.3, 1.4, 1.4, 1.4] * 2)
BOX = np.array([
    [1, 0, -.52, 0, 0, 0],
    [-1, 0, -.52, 0, 0, 0],
    [0, 1, -.52, 0, 0, 0],
    [0, -1, -.52, 0, 0, 0],
    [0, 0, -.024, 1, 0, 0],
    [0, 0, -.024, -1, 0, 0],
    [0, 0, -.078, 0, 1, 0],
    [0, 0, -.078, 0, -1, 0],
    [0, 0, -.02, 0, 0, 1],
    [0, 0, -.02, 0, 0, -1],
    [0, 0, -1, 0, 0, 0],
    [0, 0, 1, 0, 0, 0],
], dtype=float)


def rotation(wxyz):
    return Rotation.from_quat(wxyz[[1, 2, 3, 0]])


def smoothstep(u):
    u = np.clip(u, 0., 1.)
    return u**3 * (10 + u * (-15 + 6*u))


def support_limits(t):
    limits = np.ones(2)
    for start, end, side in STEPS:
        distance = max(start - t, t - end, 0.)
        if distance < .14:
            limits[side] = smoothstep(distance / .14)
    return limits


def bounded_least_squares(matrix, target, constraints, limits, previous):
    """Solve the small contact QP by projecting onto an active set of wrench bounds."""
    hessian = matrix.T @ matrix
    factor = cho_factor(hessian, check_finite=False)
    optimum = cho_solve(factor, matrix.T @ target, check_finite=False)
    if not len(limits):
        return optimum, []
    projection = cho_solve(factor, constraints.T, check_finite=False)
    gram = constraints @ projection
    excess = constraints @ optimum - limits
    active = previous.copy()
    coordinates = optimum
    for _ in range(32):
        if active:
            submatrix = gram[np.ix_(active, active)] + np.eye(len(active)) * 1e-12
            dual = solve(submatrix, excess[active], assume_a='pos', check_finite=False)
            if np.min(dual) < -1e-6:
                active.pop(int(np.argmin(dual)))
                continue
            coordinates = optimum - projection[:, active] @ dual
        else:
            coordinates = optimum
        violation = constraints @ coordinates - limits
        idx = int(np.argmax(violation))
        if violation[idx] <= 2e-6 or idx in active:
            break
        active.append(idx)
    return coordinates, active


class DanceController:
    def __init__(self):
        self.model = mj.MjModel.from_xml_path(str(DIRECTORY / 'g1_dynamics.xml'))
        self.data = mj.MjData(self.model)
        self.mass = np.zeros((35, 35))
        self.total_mass = self.model.body_mass.sum()
        self.foot_ids = [self.model.body(name + '_ankle_roll_link').id for name in ('left', 'right')]
        with np.load(DIRECTORY / 'dance_plan.npz') as plan:
            self.posture = CubicSpline(plan['t'], plan['posture'])
            self.com = CubicSpline(plan['t'], plan['com'])
            self.foot = CubicSpline(plan['t'], plan['foot'])
            self.yaw = CubicSpline(plan['t'], plan['yaw'])
            self.roll = CubicSpline(plan['t'], plan['roll'])
            self.cop = CubicSpline(plan['t'], plan['cop'])
        self.active = []
        self.contact_sides = ()
        self.desired_force = np.zeros(2)
        self.feet = np.zeros((2, 3))
        self.com_error = np.zeros(3)

    def update_kinematics(self, obs):
        self.data.qpos[:] = obs[1:37]
        self.data.qvel[:] = obs[37:72]
        mj.mj_fwdPosition(self.model, self.data)
        mj.mj_fwdVelocity(self.model, self.data)
        mj.mj_fullM(self.model, self.mass, self.data.qM)

    def torque(self, obs):
        self.update_kinematics(obs)
        d = self.data
        t = min(float(obs[0]), END_TIME)
        qref = self.posture(t)
        vref = self.posture(t, 1)
        aref = self.posture(t, 2)
        nominal_rotation = rotation(qref[3:7])
        actual_rotation = rotation(d.qpos[3:7])
        rotation_matrix = actual_rotation.as_matrix()
        bias = d.qfrc_bias - d.qfrc_passive
        contact_limits = support_limits(t)
        feet_ref = self.foot(t)
        feet_speed = self.foot(t, 1)
        feet_accel = self.foot(t, 2)
        yaw = self.yaw(t)
        feet_rot = Rotation.from_euler('z', yaw)
        swing_rot = Rotation.from_euler('ZX', np.column_stack((yaw, self.roll(t))))
        bank_axis = feet_rot.apply(np.tile([1.,0.,0.], (2,1)))
        yaw_speed = self.yaw(t, 1)
        yaw_accel = self.yaw(t, 2)
        roll_speed = self.roll(t, 1)
        roll_accel = self.roll(t, 2)

        foot_jac, foot_drift, world_jac = [], [], []
        for side, body_id in enumerate(self.foot_ids):
            jac, jac_dot = np.zeros((6, 35)), np.zeros((6, 35))
            self.feet[side] = d.xpos[body_id] + d.xmat[body_id].reshape(3, 3) @ SOLE
            mj.mj_jac(self.model, d, jac[:3], jac[3:], self.feet[side], body_id)
            mj.mj_jacDot(self.model, d, jac_dot[:3], jac_dot[3:], self.feet[side], body_id)
            transform = feet_rot[side].as_matrix().T
            world_jac.append(np.vstack([transform @ jac[:3], transform @ jac[3:]]))
            foot_jac.append(jac)
            foot_drift.append(jac_dot @ d.qvel)
            # The initial state can be a few centimeters above the floor.
            if t < .11:
                contact_limits[side] *= smoothstep((.024 - self.feet[side, 2]) / .018)

        contacts = tuple(s for s in range(2) if contact_limits[s] > .004)
        if contacts != self.contact_sides:
            self.active = []
            self.contact_sides = contacts
        n = 29 + 6 * len(contacts)
        load_map = np.zeros((35, 6 * len(contacts)))
        inequality = np.zeros((12*len(contacts), n))
        upper = np.zeros(12*len(contacts))
        contact_prior = np.zeros(n - 29)
        for i, side in enumerate(contacts):
            block = slice(6*i, 6*i+6)
            load_map[:, block] = world_jac[side].T * FORCE_SCALE
            row = slice(12*i, 12*i+12)
            inequality[row, 29+6*i:29+6*i+6] = BOX * FORCE_SCALE[None, :]
            upper[12*i+11] = 1.45 * self.total_mass * 9.81 * contact_limits[side]
        if contacts:
            # Prefer distributing weight near the planned pressure center.
            distance = self.feet[1, :2] - self.feet[0, :2]
            ratio = np.clip((self.cop(t) - self.feet[0, :2]) @ distance / max(.01, distance @ distance), 0., 1.)
            weights = np.array([1-ratio, ratio])
            for i, side in enumerate(contacts):
                fraction = weights[side] if len(contacts) == 2 else 1.
                contact_prior[6*i+2] = fraction * self.total_mass * 9.81 / FORCE_SCALE[2]

        # Eliminate the six unactuated equations of motion.
        floating = solve(
            self.mass[:6, :6],
            np.column_stack((-bias[:6], -self.mass[:6, 6:], load_map[:6])),
            assume_a='pos',
            check_finite=False,
        )
        acceleration_bias = np.r_[floating[:, 0], np.zeros(29)]
        acceleration_map = np.vstack([floating[:, 1:], np.eye(29, n)])
        tasks, desired = [], []

        def track(jacobian, target, weight):
            tasks.append((jacobian @ acceleration_map) * weight[:, None])
            desired.append((target - jacobian @ acceleration_bias) * weight)

        joint_target = aref[7:] + JOINT_KP * (qref[7:] - d.qpos[7:]) + JOINT_KD * (vref[7:] - d.qvel[6:])
        track(np.eye(35)[6:], np.clip(joint_target, -130., 130.), JOINT_WEIGHT)

        pelvis_jac = np.zeros((3, 35))
        pelvis_jac[:, 3:6] = rotation_matrix
        orientation_error = (nominal_rotation * actual_rotation.inv()).as_rotvec()
        q_next = rotation(self.posture(t+.001)[3:7])
        q_prev = rotation(self.posture(t-.001)[3:7])
        desired_omega = (q_next * q_prev.inv()).as_rotvec() / .002
        pelvis_target = np.array([80., 90., 70.]) * orientation_error + 15. * (desired_omega - pelvis_jac @ d.qvel)
        track(pelvis_jac, pelvis_target, np.array([2.7, 3.3, 2.4]))

        com_jac = np.zeros((3, 35))
        mj.mj_jacSubtreeCom(self.model, d, com_jac, 1)
        com_vel = com_jac @ d.qvel
        self.com_error = self.com(t) - d.subtree_com[1]
        com_acc = self.com(t, 2) + np.array([65., 70., 135.]) * self.com_error + np.array([17., 18., 23.]) * (self.com(t, 1) - com_vel)
        com_acc = np.clip(com_acc, [-8., -8., -8.], [8., 8., 12.])
        # Internal momentum can change substantially while the arms are swinging.
        # Net external force determines COM acceleration without a Jacobian derivative.
        force_jac = np.zeros((3, n))
        for i, side in enumerate(contacts):
            force_jac[:, 29+6*i:32+6*i] = feet_rot[side].as_matrix() * FORCE_SCALE[:3] / self.total_mass
        tasks.append(force_jac * np.array([28., 38., 21.])[:, None])
        desired.append((com_acc - self.model.opt.gravity) * [28., 38., 21.])

        for s, body_id in enumerate(self.foot_ids):
            stance = feet_ref[s, 2] < .003 and contact_limits[s] > .01
            kp = np.array([270., 270., 470.]) if stance else np.array([345., 345., 440.])
            kd = np.array([31., 31., 37.])
            vel = foot_jac[s] @ d.qvel
            translation = feet_accel[s] + kp * (feet_ref[s] - self.feet[s]) + kd * (feet_speed[s] - vel[:3])
            angle_error = (swing_rot[s] * rotation(d.xquat[body_id]).inv()).as_rotvec()
            angular_acc = np.r_[0., 0., yaw_accel[s]] + roll_accel[s] * bank_axis[s]
            desired_foot_omega = np.r_[0., 0., yaw_speed[s]] + roll_speed[s] * bank_axis[s]
            angular_acc += 210. * angle_error + 25. * (desired_foot_omega - vel[3:])
            weights = np.array([40., 40., 42., 7., 8., 8.]) if stance else np.array([20., 20., 21., 3., 5., 5.])
            target = np.clip(np.r_[translation, angular_acc], -100., 100.) - foot_drift[s]
            track(foot_jac[s], target, weights)
        if contacts:
            effort = np.tile([.7, .7, 2.5, 2.4, 1.8, 1.8], len(contacts))
            tasks.append(np.eye(n)[29:] * effort[:, None])
            desired.append(contact_prior * effort)

        solution, self.active = bounded_least_squares(np.vstack(tasks), np.concatenate(desired), inequality, upper, self.active)
        self.desired_force[:] = 0.
        for i, side in enumerate(contacts):
            self.desired_force[side] = solution[31+6*i] * FORCE_SCALE[2]
        a = acceleration_bias + acceleration_map @ solution
        tau = self.mass[6:] @ a + bias[6:] - load_map[6:] @ solution[29:]
        return np.clip(tau, -TORQUE_LIMIT, TORQUE_LIMIT)


def run():
    controller = DanceController()
    with np.load(DIRECTORY / 'reference.npz') as reference:
        target_positions = reference['xyz']
        reference_links = [controller.model.body(name).id for name in reference['body']]

    tracking_errors = []
    hold_origin = None
    max_drift = 0.0
    for obs in states():
        now = float(obs[0])
        if now >= DANCE_DURATION - 1e-8:
            if hold_origin is None:
                hold_origin = obs[1:4].copy()
            max_drift = max(max_drift, np.linalg.norm(obs[1:4] - hold_origin))
        if now >= END_TIME - 1e-8:
            print(
                f'Completed {DANCE_DURATION:.1f} s of dance. '
                f'Mean world-space link error: {np.mean(tracking_errors):.4f} m. '
                f'Standing pelvis drift: {max_drift:.4f} m. '
                f'Final base speed: {np.linalg.norm(obs[37:40]):.5f} m/s. '
                f'Final base angular speed: {np.linalg.norm(obs[40:43]):.5f} rad/s.',
                file=sys.stderr,
            )
            return
        tau = controller.torque(obs)
        step = round(now * 500)
        if now <= DANCE_DURATION and step % 10 == 0:
            frame = step // 10
            position_error = controller.data.xpos[reference_links] - target_positions[frame]
            tracking_errors.append(np.linalg.norm(position_error, axis=1).mean())
        if step % 250 == 0:
            print(
                f't={now:.2f} pelvis={obs[1:4].round(3)} '
                f'foot z={controller.feet[:, 2].round(3)}',
                file=sys.stderr,
            )
        send(tau)


if __name__ == '__main__':
    run()
