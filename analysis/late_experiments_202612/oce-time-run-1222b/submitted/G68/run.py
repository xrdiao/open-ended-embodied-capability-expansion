"""Pick up, carry and set down a box with the torque-controlled G1."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"

import json
import sys
from pathlib import Path
import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation
from g1 import states, send

ROOT = Path(__file__).resolve().parent
DT = 0.002
FEET = ("left_foot", "right_foot")
HANDS = ("left_palm", "right_palm")
LIMIT = np.array([88, 139, 88, 139, 50, 50] * 2 + [88, 50, 50] + [25, 25, 25, 25, 25, 5, 5] * 2)
ARMS = (slice(21, 28), slice(28, 35))
IDENTITY = np.eye(3)
TASK = json.loads((ROOT / "target.json").read_text())
TARGET = np.array(TASK["center_m"])
HALF_BOX = np.array(TASK["box_dimensions_m"]) * 0.5
TARGET_RADIUS = TASK["radius_m"]


def smooth(u):
    u = np.clip(u, 0.0, 1.0)
    return u * u * u * (10 + u * (-15 + 6 * u))


def mix(a, b, u):
    return a + smooth(u) * (b - a)


def rot(q):
    return Rotation.from_quat(q[[1, 2, 3, 0]]).as_matrix()


def ry(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def error_rotation(goal, actual):
    return Rotation.from_matrix(goal @ actual.T).as_rotvec()


class WalkingPolicy:
    """NumPy inference for the December 2024 Unitree RL Gym G1 policy.

    The arrays are the actor and LSTM parameters from deploy/pre_train/g1/motion.pt
    at Unitree RL Gym revision a5775857053cbd30e2901fc5e0d18ccac12c2ee8.
    """

    def __init__(self):
        with np.load(ROOT / "walk_weights.npz") as weights:
            self.w1, self.b1, self.w2, self.b2, self.wi, self.wh, self.b = (
                weights[n] for n in ("w1", "b1", "w2", "b2", "wi", "wh", "b")
            )
        self.hidden = np.zeros(64, dtype=np.float32)
        self.cell = self.hidden.copy()
        self.action = np.zeros(12, dtype=np.float32)
        self.nominal = np.array([-0.1, 0, 0, 0.3, -0.2, 0] * 2)
        self.kp = np.array([100, 100, 100, 150, 40, 40] * 2)
        self.kd = np.array([2, 2, 2, 4, 2, 2] * 2)
        self.frame = 0

    def torque(self, t, orientation, q, v, command):
        if self.frame % 10 == 0:
            phase = (2 * np.pi / 0.8) * t
            obs = np.r_[
                0.25 * v[3:6],
                -orientation[2],
                command * np.array([2, 2, 0.25]),
                q[:12] - self.nominal,
                0.05 * v[6:18],
                self.action,
                np.sin(phase),
                np.cos(phase),
            ].astype(np.float32)
            incoming, forget, candidate, output = np.split(
                self.wi @ obs + self.wh @ self.hidden + self.b, 4
            )

            def sigmoid(x):
                return 1 / (1 + np.exp(-np.clip(x, -40, 40)))

            self.cell = sigmoid(forget) * self.cell + sigmoid(incoming) * np.tanh(candidate)
            self.hidden = sigmoid(output) * np.tanh(self.cell)
            activation = self.w1 @ self.hidden + self.b1
            activation[activation < 0] = np.expm1(activation[activation < 0])
            self.action = self.w2 @ activation + self.b2
        self.frame += 1
        return self.kp * (self.nominal + 0.25 * self.action - q[:12]) - self.kd * v[6:18]


class Controller:
    def __init__(self):
        self.model = mj.MjModel.from_xml_path(str(ROOT / "g1_model.xml"))
        self.data = mj.MjData(self.model)
        self.future = mj.MjData(self.model)
        self.nv = self.model.nv
        self.foot = [self.model.site(n).id for n in FEET]
        self.hand = [self.model.site(n).id for n in HANDS]
        self.foot_body = self.model.site_bodyid[self.foot]
        self.mass = self.model.body_subtreemass[1]
        self.nsteps = 0
        self.world_feet = None
        self.walk_policy = WalkingPolicy()
        self.walk_start = None
        self.stop_walk = None
        self.hand_carry_start = None
        self.last_walk_tau = None
        self.prev_hand_target = None
        self.prev_box = None
        self.box_vel = np.zeros(3)
        self.grounded_time = 0.0
        self.release_time = None
        self.floor_contact_time = None
        self.done = False

    def observe(self, state):
        self.t = state[0]
        self.data.qpos[:] = state[1:37]
        self.data.qvel[:] = state[37:72]
        mj.mj_fwdPosition(self.model, self.data)
        mj.mj_fwdVelocity(self.model, self.data)
        self.q = self.data.qpos[7:]
        self.v = self.data.qvel
        self.root_pos = self.data.qpos[:3]
        self.root_rotation = self.data.xmat[1].reshape(3, 3)
        self.com = self.data.subtree_com[1]
        self.box = state[79:82]
        self.box_rotation = rot(state[82:86])
        if self.prev_box is not None:
            self.box_vel += 0.05 * ((self.box - self.prev_box) / DT - self.box_vel)
        self.prev_box = self.box.copy()

    def jac(self, site):
        jac = np.empty((6, self.nv))
        mj.mj_jacSite(self.model, self.data, jac[:3], jac[3:], site)
        return jac

    def feet_reset(self):
        self.world_feet = self.data.site_xpos[self.foot].copy()
        self.foot_rot = [
            rz(np.arctan2(self.data.site_xmat[i, 3], self.data.site_xmat[i, 0])) for i in self.foot
        ]
        self.home = self.world_feet.mean(axis=0)
        self.com_start = self.com.copy()

    def arm_torque(self, target, rotations, extra):
        torque = []
        target_vel = np.zeros_like(target)
        if self.prev_hand_target is not None:
            target_vel = np.clip((target - self.prev_hand_target) / DT, -1.0, 1.0)
        self.prev_hand_target = target.copy()
        for i, sl in enumerate(ARMS):
            index = self.hand[i]
            jp = self.jac(index)
            arm = jp[:, sl]
            pos = self.data.site_xpos[index]
            mat = self.data.site_xmat[index].reshape(3, 3)
            vel = jp @ self.v
            force = (
                np.array([270, 290, 300]) * (target[i] - pos)
                - np.array([11, 11, 12]) * (vel[:3] - 0.70 * target_vel[i])
                + extra[i]
            )
            moment = 9.0 * error_rotation(rotations[i], mat) - 0.42 * vel[3:]
            wrench = np.r_[np.clip(force, -55, 55), np.clip(moment, -6, 6)]
            neutral = np.array([-0.65, (1 - 2 * i) * 0.42, 0, 1.1, 0, 0, 0])
            attitude = 3.8 * (neutral - self.data.qpos[sl.start + 1 : sl.stop + 1])
            # Keep the redundant elbow degree of freedom in a comfortable posture.
            null = np.eye(7) - arm.T @ np.linalg.solve(arm @ arm.T + 0.001 * np.eye(6), arm)
            damp = np.array([1.4, 1.4, 1.0, 0.8, 0.42, 0.35, 0.30]) * self.v[sl]
            torque.append(self.data.qfrc_bias[sl] + arm.T @ wrench + null @ attitude - damp)
        return np.concatenate(torque)

    def stance(self, com_goal, pelvis_goal, waist_goal):
        """Track the crouch and rise while both feet support the robot."""
        m, d = self.model, self.data
        cv = np.zeros((3, self.nv))
        mj.mj_jacSubtreeCom(m, d, cv, 1)
        self.future.qpos[:] = d.qpos
        epsilon = 0.0003
        mj.mj_integratePos(m, self.future.qpos, self.v, epsilon)
        mj.mj_kinematics(m, self.future)
        mj.mj_comPos(m, self.future)
        future_cv = np.zeros_like(cv)
        mj.mj_jacSubtreeCom(m, self.future, future_cv, 1)
        com_jdv = (future_cv - cv) @ self.v / epsilon
        com_acc = np.array([65, 78, 90]) * (com_goal - self.com) - np.array([15, 16, 17]) * (
            cv @ self.v
        )
        com_acc = np.clip(com_acc, [-4, -4, -8], [4, 4, 8])

        waist_q = self.q[12:15]
        waist_v = self.v[18:21]
        waist_acc = 170 * (waist_goal - waist_q) - 23 * waist_v

        pelvis_error = error_rotation(pelvis_goal, self.root_rotation)
        pelvis_acc = np.array([115, 130, 75]) * pelvis_error - np.array([18, 20, 13]) * (
            self.root_rotation @ self.v[3:6]
        )
        rot_row = np.zeros((3, 18))
        rot_row[:, 3:6] = self.root_rotation

        jac_feet = []
        acc_feet = []
        for i, idx in enumerate(self.foot):
            foot_jac = self.jac(idx)
            jp_dot = np.empty_like(foot_jac)
            pos = d.site_xpos[idx]
            mat = d.site_xmat[idx].reshape(3, 3)
            mj.mj_jacDot(m, d, jp_dot[:3], jp_dot[3:], pos, int(self.foot_body[i]))
            foot_v = foot_jac @ self.v
            pos_err = np.clip(self.world_feet[i] - pos, -0.03, 0.03)
            angle_err = error_rotation(self.foot_rot[i], mat)
            desired = np.r_[
                np.array([25, 25, 0]) * pos_err - np.array([5, 5, 0]) * foot_v[:3],
                np.array([26, 26, 24]) * angle_err - np.array([5, 5, 4]) * foot_v[3:],
            ]
            jac_feet.append(foot_jac)
            acc_feet.append(desired - jp_dot @ self.v)
        jac = np.vstack(
            [jac_feet[0][:, :18], jac_feet[1][:, :18], cv[:, :18] * 1.5, rot_row * 0.45]
        )
        rhs = np.r_[
            acc_feet[0],
            acc_feet[1],
            (com_acc - com_jdv - cv[:, 18:21] @ waist_acc) * 1.5,
            pelvis_acc * 0.45,
        ]
        regularization = np.array([0.00002] * 6 + [0.0003] * 12)
        qacc = np.zeros(self.nv)
        qacc[:18] = np.linalg.solve(jac.T @ jac + np.diag(regularization), jac.T @ rhs)
        qacc[18:21] = waist_acc
        qacc[6:] = np.clip(qacc[6:], -110, 110)
        inertia = np.empty((self.nv, self.nv))
        mj.mj_fullM(m, inertia, d.qM)
        generalized = inertia @ qacc + d.qfrc_bias

        # Choose a center of pressure and split the supporting wrench between the feet.
        force = generalized[:3].copy()
        force[2] = np.clip(force[2], 0.30 * self.mass * 9.81, 1.75 * self.mass * 9.81)
        force[:2] = np.clip(force[:2], -0.45 * force[2], 0.45 * force[2])
        foot_positions = d.site_xpos[self.foot]
        center = foot_positions.mean(axis=0)
        moment = self.root_rotation @ generalized[3:6] - np.cross(center - self.root_pos, force)
        support_span = foot_positions[0, :2] - foot_positions[1, :2]
        cop = np.array([-moment[1], moment[0]]) / force[2]
        frac = np.clip(
            0.5 + np.dot(support_span, cop) / max(np.dot(support_span, support_span), 0.01),
            0.06,
            0.94,
        )
        force_center = np.r_[support_span * (frac - 0.5), 0]
        moment -= np.cross(force_center, force)
        moment[0] = np.clip(moment[0], -0.022 * force[2], 0.022 * force[2])
        moment[1] = np.clip(moment[1], -0.071 * force[2], 0.071 * force[2])
        moment[2] = np.clip(moment[2], -0.032 * force[2], 0.032 * force[2])
        for weight, jacobian in zip([frac, 1 - frac], jac_feet):
            generalized -= jacobian.T @ (weight * np.r_[force, moment])
        generalized[18:21] += 45 * (waist_goal - waist_q) - 2 * waist_v
        return generalized[6:21]

    def tick(self, state):
        self.observe(state)
        t = self.t
        if self.nsteps == 0:
            self.init_joints = self.q.copy()
            self.box0 = self.box.copy()
            self.box_R0 = self.box_rotation.copy()
            self.hand0 = self.data.site_xpos[self.hand].copy()
            self.hand_R0 = [self.data.site_xmat[h].reshape(3, 3).copy() for h in self.hand]
        self.nsteps += 1
        if t < 0.088:
            kp = np.array(
                [100, 150, 80, 160, 90, 70] * 2 + [110] * 3 + [55, 55, 38, 42, 12, 10, 10] * 2
            )
            kd = np.array([4, 5, 3, 5, 4, 4] * 2 + [4] * 3 + [3, 3, 2, 2, 1, 0.6, 0.6] * 2)
            return np.clip(
                self.data.qfrc_bias[6:] + kp * (self.init_joints - self.q) - kd * self.v[6:],
                -LIMIT,
                LIMIT,
            )
        if self.world_feet is None:
            self.feet_reset()

        if t >= 8.85:
            return self.carry_and_place(t)
        lower = smooth((t - 1.0) / 3.0)
        up = smooth((t - 5.2) / 3.4)
        squat = lower * (1 - up)
        pitch = 0.55 * squat
        waist = np.array([0, 0, 0.49 * squat])
        com_goal = self.home + np.array([0.006, 0, 0])
        com_goal[2] = mix(self.com_start[2], 0.680, (t - 0.088) / 0.7) - 0.315 * squat
        hold = smooth((t - 4.05) / 0.8)
        opening = 0.070 * (1 - hold)
        extra = np.zeros((2, 3))
        hand_pitch = 0.67 * (1 - up) + 0.16 * up
        hand_rot = self.box_R0 @ ry(hand_pitch)
        hand_target = np.empty((2, 3))
        for i, sign in enumerate([1, -1]):
            offset = self.box_R0 @ np.array([-0.015, sign * (0.201 + opening), 0.032])
            nominal = self.box0 + offset
            nominal[0] -= 0.080 * up
            nominal[2] += 0.405 * up
            hand_target[i] = mix(self.hand0[i], nominal, (t - 1.05) / 2.95)
            hand_target[i, 1] += smooth((t - 5.1) / 1.5) * np.clip(
                0.5 * (self.box[1] - self.box0[1]), -0.035, 0.035
            )
            extra[i] = self.box_R0 @ np.array([0, -sign * 16 * hold, 4.8 * up])
        hand_rotations = []
        for i in range(2):
            angle = error_rotation(hand_rot, self.hand_R0[i])
            hand_rotations.append(
                Rotation.from_rotvec(smooth((t - 1.05) / 2.95) * angle).as_matrix()
                @ self.hand_R0[i]
            )
        torque = np.r_[
            self.stance(com_goal, ry(pitch), waist),
            self.arm_torque(hand_target, hand_rotations, extra),
        ]
        self.log_frame()
        return np.clip(torque, -LIMIT, LIMIT)

    def standing_torque(self, com_goal, waist_goal):
        """Gravity compensation and center-of-pressure feedback for a planted stance."""
        d = self.data
        com_jac = np.empty((3, self.nv))
        mj.mj_jacSubtreeCom(self.model, d, com_jac, 1)
        com_v = com_jac @ self.v
        feet = d.site_xpos[self.foot]
        center = feet.mean(axis=0)
        height = np.clip(self.com[2] - center[2], 0.33, 0.73)
        mass = self.mass + (0.9 if self.box[2] > 0.22 and self.release_time is None else 0.0)
        fz = mass * 9.81
        accel = np.clip(13 * (com_goal[:2] - self.com[:2]) - 6.7 * com_v[:2], -2.2, 2.2)
        cop = self.com[:2] - height / 9.81 * accel
        # Keep the requested support point inside the footprint of the two shoes.
        span = feet[0, :2] - feet[1, :2]
        fraction = np.clip(
            0.5 + np.dot(span, cop - center[:2]) / max(span @ span, 0.015), 0.10, 0.90
        )
        anchor = fraction * feet[0] + (1 - fraction) * feet[1]
        cop = anchor[:2] + np.clip(cop - anchor[:2], [-0.063, -0.022], [0.068, 0.022])
        force = np.r_[fz / height * (self.com[:2] - cop), fz]
        moments = fz * np.array([cop[1] - anchor[1], anchor[0] - cop[0], 0.0])
        result = d.qfrc_bias.copy()
        for weight, foot in zip([fraction, 1 - fraction], self.foot):
            result -= self.jac(foot).T @ (weight * np.r_[force, moments])
        result[18:21] += (
            np.array([115, 125, 175]) * (waist_goal - self.q[12:15])
            - np.array([5, 6, 9]) * self.v[18:21]
        )
        return result[6:21]

    def standing_angles(self, com_goal, pelvis_goal, waist_goal, iterations=4):
        """Solve the standing joint targets with both feet fixed on the floor."""
        model, data = self.model, self.future
        if self.ik_pose is None:
            self.ik_pose = self.data.qpos.copy()
        data.qpos[:] = self.ik_pose
        data.qpos[19:22] = waist_goal
        data.qpos[22:] = self.data.qpos[22:]
        ranges = model.jnt_range[1:13]
        for _ in range(iterations):
            mj.mj_kinematics(model, data)
            mj.mj_comPos(model, data)
            jacobians = []
            errors = []
            for i, foot in enumerate(self.foot):
                joint_jac = np.empty((6, self.nv))
                mj.mj_jacSite(model, data, joint_jac[:3], joint_jac[3:], foot)
                target = self.world_feet[i].copy()
                target[2] = -0.001
                errors.append(
                    np.r_[
                        target - data.site_xpos[foot],
                        error_rotation(self.foot_rot[i], data.site_xmat[foot].reshape(3, 3)) * 0.30,
                    ]
                )
                joint_jac[3:] *= 0.30
                jacobians.append(joint_jac[:, :18])
            com_jac = np.empty((3, self.nv))
            mj.mj_jacSubtreeCom(model, data, com_jac, 1)
            jacobians.append(com_jac[:, :18])
            errors.append(com_goal - data.subtree_com[1])
            rot_jac = np.zeros((3, 18))
            pelvis_matrix = data.xmat[1].reshape(3, 3)
            rot_jac[:, 3:6] = pelvis_matrix * 0.22
            jacobians.append(rot_jac)
            errors.append(0.22 * error_rotation(pelvis_goal, pelvis_matrix))
            jacobian = np.vstack(jacobians)
            residual = np.concatenate(errors)
            step = np.linalg.solve(
                jacobian.T @ jacobian + 0.00020 * np.eye(18), jacobian.T @ residual
            )
            tangent = np.zeros(self.nv)
            tangent[:18] = np.clip(step, -0.18, 0.18)
            mj.mj_integratePos(model, data.qpos, tangent, 0.8)
            data.qpos[7:19] = np.clip(data.qpos[7:19], ranges[:, 0] + 0.018, ranges[:, 1] - 0.018)
        self.ik_pose = data.qpos.copy()
        return self.ik_pose[7:19].copy()

    def carry_and_place(self, t):
        if self.walk_start is None:
            self.walk_start = t
            self.hand_carry_start = self.prev_hand_target.copy()
            self.carry_start_com = self.com.copy()
        walk_elapsed = t - self.walk_start
        lower = 0.0
        arms_out = 0.0
        grip = 24.0
        opening = 0.0
        # Each palm tracks the load as the base moves. Slow down early enough
        # to switch to the placement controller with both feet planted.
        box_spot = self.root_pos + np.array([0.349, 0, 0])
        box_spot[2] = 0.634
        walk_x = TARGET[0] - 0.330
        lead_x = self.root_pos[0] + 0.55 * self.v[0]
        walk_vx = np.clip(1.23 * (walk_x - lead_x), -0.21, 0.285)
        walk_vy = np.clip(1.55 * (TARGET[1] + 0.021 - self.root_pos[1]), -0.17, 0.17)
        yaw = np.arctan2(self.root_rotation[1, 0], self.root_rotation[0, 0])
        command = np.array(
            [
                np.clip(3.25 * (walk_vx - self.v[0]) - 0.11, -1.04, 0.70),
                np.clip(walk_vy - 0.12 * self.v[1], -0.24, 0.24),
                np.clip(-2.2 * yaw, -0.65, 0.65),
            ]
        )
        feet = self.data.site_xpos[self.foot]
        if self.stop_walk is None and walk_elapsed > 4.0:
            foot_center = feet.mean(axis=0)
            near_x = abs(foot_center[0] - (TARGET[0] - 0.345)) < 0.071
            slow = np.linalg.norm(self.v[:2]) < 0.175 and np.linalg.norm(self.v[3:6]) < 1.05
            foot_vel = np.array([(self.jac(i) @ self.v)[:3] for i in self.foot])
            planted = (
                np.max(feet[:, 2]) < 0.011
                and np.max(np.linalg.norm(foot_vel, axis=1)) < 0.40
                and np.max(np.abs(self.root_rotation[2, :2])) < 0.24
                and abs(feet[0, 0] - feet[1, 0]) < 0.155
            )
            if near_x and slow and planted:
                self.stop_walk = t
                self.feet_reset()
                self.end_center = self.home + np.array([0.005, 0, 0])
                self.end_center[2] = 0.659
                self.end_com = self.com.copy()
                self.end_pelvis = self.root_rotation.copy()
                self.placed_start = self.box.copy()
                self.placed_start[2] = 0.646
                self.end_hand_target = self.prev_hand_target.copy()
                self.landing_joints = self.q[:12].copy()
                self.ik_pose = None
                self.quiet_joints = self.standing_angles(
                    self.end_center, IDENTITY, np.zeros(3), iterations=28
                )
                print(
                    "Walking complete",
                    t,
                    "feet",
                    feet.tolist(),
                    "box",
                    self.box.tolist(),
                    file=sys.stderr,
                )

        if self.stop_walk is None:
            leg_tau = self.walk_policy.torque(
                walk_elapsed, self.root_rotation, self.q, self.v, command
            )
            blend = smooth(walk_elapsed / 0.23)
            if blend < 1:
                leg_tau = mix(
                    self.stance(self.carry_start_com, IDENTITY, np.zeros(3))[:12],
                    leg_tau,
                    walk_elapsed / 0.23,
                )
            waist_goal = np.array([0, 0, -0.205 * blend])
            waist_tau = (
                self.data.qfrc_bias[18:21]
                + np.array([60, 60, 70]) * (waist_goal - self.q[12:15])
                - 3 * self.v[18:21]
            )
            lower_body = np.r_[leg_tau, waist_tau]
            self.last_walk_tau = lower_body.copy()
        else:
            settling = t - self.stop_walk
            setdown_start = self.stop_walk + 1.65
            place_elapsed = t - setdown_start
            lower = smooth(place_elapsed / 4.25)
            advance = smooth(place_elapsed / 3.08)
            com_goal = mix(self.end_com, self.end_center, settling / 1.12)
            com_goal[2] -= 0.287 * lower
            com_goal[0] += 0.028 * lower
            pitch = 0.571 * lower
            waist_goal = np.array([0, 0, mix(-0.205, 0.0, settling / 0.85) + 0.49 * lower])
            box_spot = mix(self.placed_start, TARGET + np.array([0.011, 0, 0.147]), lower)
            box_spot[:2] = mix(self.placed_start[:2], TARGET[:2] + [0.048, 0], advance)
            box_bottom = self.box[2] - np.abs(self.box_rotation[2]) @ HALF_BOX
            if (
                self.floor_contact_time is None
                and place_elapsed > 2.7
                and box_bottom < 0.007
                and self.box[2] < 0.28
            ):
                self.floor_contact_time = t
                self.contact_hands = self.data.site_xpos[self.hand].mean(axis=0) - self.box
                hand_rotations = [self.data.site_xmat[h].reshape(3, 3) for h in self.hand]
                hand_pitch_at_contact = np.mean(
                    [np.arctan2(-r[2, 0], r[2, 2]) for r in hand_rotations]
                )
                box_pitch_at_contact = np.arctan2(-self.box_rotation[2, 0], self.box_rotation[2, 2])
                self.contact_pitch_offset = np.clip(
                    hand_pitch_at_contact - box_pitch_at_contact, -0.7, 0.7
                )
                print("Box touches ground", t, self.box.tolist(), file=sys.stderr)
            if self.floor_contact_time is not None and self.release_time is None:
                # Preserve light contact while allowing the box to level on the floor.
                unload = smooth((t - self.floor_contact_time) / 0.63)
                grip = mix(24.0, 2.5, unload)
                opening = 0.021 * unload
                box_pitch_now = np.arctan2(-self.box_rotation[2, 0], self.box_rotation[2, 2])
                follow = (
                    self.box
                    + self.contact_hands
                    - np.array([0.036 * np.tanh(6 * box_pitch_now), 0, 0.067])
                )
                box_spot = mix(box_spot, follow, unload)
                flat = self.box_rotation[2, 2] > 0.988
                centered = np.linalg.norm(self.box[:2] - TARGET[:2]) < TARGET_RADIUS - 0.003
                resting = self.box[2] < 0.180 and np.linalg.norm(self.box_vel) < 0.016
                self.grounded_time = (
                    self.grounded_time + DT if flat and centered and resting else 0.0
                )
                if self.grounded_time > 0.46:
                    self.release_time = t
                    self.release_box = self.box.copy()
                    print("Box settled", t, self.box.tolist(), file=sys.stderr)
            if self.release_time is not None:
                release = t - self.release_time
                grip = 2.5 * (1 - smooth(release / 0.63))
                opening = 0.021 + 0.115 * smooth(release / 0.85)
                box_spot[:2] = self.release_box[:2]
                arms_out = smooth((release - 1.0) / 2.7)
                pitch *= 1 - arms_out
                waist_goal *= 1 - arms_out
                com_goal[2] += 0.287 * arms_out
                if release >= 4.8:
                    self.done = True
                    distance = np.linalg.norm(self.box[:2] - TARGET[:2])
                    print(
                        f"Hands clear at {t:.3f} s. Final box {self.box.tolist()}, "
                        f"{distance:.4f} m from the target center.",
                        file=sys.stderr,
                    )
            pelvis_settle = Rotation.from_rotvec(
                (1 - smooth(settling / 1.2)) * Rotation.from_matrix(self.end_pelvis).as_rotvec()
            ).as_matrix()
            if self.nsteps % 8 == 0:
                self.quiet_joints = self.standing_angles(
                    com_goal, pelvis_settle @ ry(pitch), waist_goal
                )
            pose_ref = mix(self.landing_joints, self.quiet_joints, settling / 0.59)
            kp = np.array([165, 175, 115, 195, 92, 92] * 2)
            kd = np.array([7.5, 8.3, 5.2, 8.6, 4.7, 4.7] * 2)
            lower_body = self.standing_torque(com_goal, waist_goal)
            lower_body[:12] += kp * (pose_ref - self.q[:12]) - kd * self.v[6:18]
            if settling < 0.045:
                lower_body = mix(self.last_walk_tau, lower_body, settling / 0.045)

        box_yaw = np.clip(np.arctan2(self.box_rotation[1, 0], self.box_rotation[0, 0]), -0.35, 0.35)
        box_pitch = np.arctan2(-self.box_rotation[2, 0], self.box_rotation[2, 2])
        aim = rz(0.55 * box_yaw)
        hand_pitch = (0.075 + 0.48 * lower) - 1.22 * np.clip(box_pitch, -0.5, 0.5) * min(
            1.0, grip / 15
        )
        if self.floor_contact_time is not None and self.release_time is None:
            contact_pitch = box_pitch + self.contact_pitch_offset - 0.22 * np.tanh(6 * box_pitch)
            hand_pitch = mix(hand_pitch, contact_pitch, (t - self.floor_contact_time) / 0.63)
        hand_target = []
        extra = []
        for i, sign in enumerate([1, -1]):
            point = box_spot + aim @ np.array([-0.008, sign * (0.201 + opening), 0.057])
            if self.release_time is None:
                point[1] += np.clip(0.22 * (self.box[1] - box_spot[1]), -0.03, 0.03)
            point[0] -= 0.25 * arms_out
            point[2] += 0.43 * arms_out
            hand_target.append(point)
            extra.append(aim @ np.array([0, -sign * grip, 5.4 * grip / 24 * (1 - lower)]))
        hand_target = mix(self.hand_carry_start, np.array(hand_target), walk_elapsed / 0.65)
        if self.stop_walk is not None:
            hand_target = mix(self.end_hand_target, hand_target, (t - self.stop_walk) / 0.65)
        hand_rot = aim @ ry(hand_pitch)
        torque = np.r_[lower_body, self.arm_torque(hand_target, [hand_rot, hand_rot], extra)]
        self.log_frame()
        return np.clip(torque, -LIMIT, LIMIT)

    def log_frame(self):
        if self.nsteps % 250 == 1:

            def rounded(a):
                return np.round(a, 3).tolist()

            print(
                round(self.t, 2),
                "root",
                rounded(self.root_pos),
                "ori",
                rounded(Rotation.from_matrix(self.root_rotation).as_euler("xyz")),
                "com",
                rounded(self.com),
                "feet",
                rounded(self.data.site_xpos[self.foot]),
                "hand",
                rounded(self.data.site_xpos[self.hand]),
                "box",
                rounded(self.box),
                "box_rot",
                rounded(Rotation.from_matrix(self.box_rotation).as_euler("xyz")),
                file=sys.stderr,
            )


def main():
    controller = Controller()
    for s in states():
        if controller.done or s[0] > 43.0:
            return
        send(controller.tick(s))


if __name__ == "__main__":
    main()
