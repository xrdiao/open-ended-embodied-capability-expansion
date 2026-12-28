import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"

import json
import sys
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.linalg import cho_factor, cho_solve
from scipy.spatial.transform import Rotation

from g1 import send, states


ROOT = Path(__file__).resolve().parent
TARGET = json.loads((ROOT / "target.json").read_text())
MARKER = np.array(TARGET["center_m"])
TARGET_RADIUS = TARGET["radius_m"]
HALF_BOX = np.array(TARGET["box_dimensions_m"]) / 2
MASS_BOX = TARGET["box_mass_kg"]
LIMIT = np.array([88, 139, 88, 139, 50, 50] * 2 + [88, 50, 50] + [25] * 5 + [5] * 2 + [25] * 5 + [5] * 2)
DT = 0.004
NV = 35
STRIDE = 2
EYE = np.eye(3)
SIGNS = np.array([1., -1.])
SHIFT = float(os.getenv("G1_SHIFT", "1.57"))
SWING = float(os.getenv("G1_SWING", ".65"))
LAND = .22
STEP = SHIFT + SWING + LAND
ROCK_ANGLE = float(os.getenv("G1_ROCK", ".37"))
BODY_ROLL = float(os.getenv("G1_ROLL", ".10"))
STEP_WIDTH = float(os.getenv("G1_WIDTH", ".116"))
FOOT_SCALE = np.array([100., 100., 100., 10., 10., 10.])
NEUTRAL = np.array([-.32, 0., 0., .73, -.4, 0.] * 2 + [0., 0., .1] +
                   [-.2, .12, 0., .95, 0., 0., 0., -.2, -.12, 0., .95, 0., 0., 0.])


def pitch(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, 0., s], [0., 1., 0.], [-s, 0., c]])


def roll(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[1., 0., 0.], [0., c, -s], [0., s, c]])


def rot_error(goal, actual):
    delta = goal @ actual.T
    return 0.5 * np.array([delta[2, 1] - delta[1, 2], delta[0, 2] - delta[2, 0], delta[1, 0] - delta[0, 1]])


def box_rotation(state):
    q = state[82:86]
    return Rotation.from_quat(q[[1, 2, 3, 0]]).as_matrix() if np.dot(q, q) > .5 else EYE


def curve(t, duration):
    u = np.clip(t / duration, 0., 1.)
    return (u**3 * (10. + u * (-15. + 6. * u)),
            30. * u**2 * (1. - u)**2 / duration,
            60. * u * (1. - u) * (1. - 2. * u) / duration**2)


def wrench_limits():
    rows = []
    for index, coefficient, signs in [(0, .65, (-1, 1)), (1, .65, (-1, 1)),
                                       (3, .022, (-1, 1)), (4, .075, (-1, 1)),
                                       (5, .024, (-1, 1))]:
        for sign in signs:
            row = np.zeros(6)
            row[2] = -coefficient
            row[index] = sign
            rows.append(row * FOOT_SCALE)
    rows.append([0., 0., -100., 0., 0., 0.])
    return np.array(rows)


WRENCH_LIMITS = wrench_limits()


def constrained_fit(hessian, linear, equality, rhs, inequalities, warm):
    # First enforce floating-base dynamics, then fit the contact wrench limits
    # in the nullspace of those equalities.
    factor = cho_factor(hessian, check_finite=False)
    solution = cho_solve(factor, linear, check_finite=False)
    inverse_e = cho_solve(factor, equality.T, check_finite=False)
    e_factor = cho_factor(equality @ inverse_e, check_finite=False)
    solution += inverse_e @ cho_solve(e_factor, rhs - equality @ solution, check_finite=False)
    g = inequalities @ solution
    if np.max(g) <= .02:
        return solution, []
    inverse_g = cho_solve(factor, inequalities.T, check_finite=False)
    inverse_g -= inverse_e @ cho_solve(e_factor, equality @ inverse_g, check_finite=False)
    dual_h = inequalities @ inverse_g
    dual_h.flat[::len(g)+1] += 1.e-8
    active = list(warm)
    multipliers = np.zeros(len(g))
    for _ in range(27):
        if active:
            sub_h = dual_h[np.ix_(active, active)]
            sub_g = g[active]
            candidate = cho_solve(cho_factor(sub_h, check_finite=False), sub_g, check_finite=False)
            if np.min(candidate) <= 0.:
                bad = np.flatnonzero(candidate <= 0.)
                previous = multipliers[active]
                alpha = previous[bad] / np.maximum(previous[bad] - candidate[bad], 1.e-15)
                index = bad[np.argmin(alpha)]
                multipliers[active] = previous + np.min(alpha) * (candidate - previous)
                multipliers[active[index]] = 0.
                active.pop(index)
                continue
            multipliers[active] = candidate
        violation = g - dual_h @ multipliers
        index = int(np.argmax(violation))
        if violation[index] < .02 or index in active:
            break
        active.append(index)
    return solution - inverse_g @ multipliers, active


class Robot:
    def __init__(self):
        self.model = mj.MjModel.from_xml_path(str(ROOT / "g1_model.xml"))
        self.data = mj.MjData(self.model)
        self.mass = self.model.body_subtreemass[1]
        self.soles = [self.data.site(side + "_sole").id for side in ("left", "right")]
        self.palms = [self.data.site(side + "_palm").id for side in ("left", "right")]
        self.torso = self.data.body("torso_link").id
        self.inertia = np.empty((NV, NV))
        self.warm = []
        self.old_support = ()
        self.tau = np.zeros(29)
        self.joint_low, self.joint_high = self.model.jnt_range[1:].T

    def observe(self, s):
        self.data.qpos[:] = s[1:37]
        self.data.qvel[:] = s[37:72]
        mj.mj_fwdPosition(self.model, self.data)
        mj.mj_fwdVelocity(self.model, self.data)
        mj.mj_fullM(self.model, self.inertia, self.data.qM)
        self.q = self.data.qpos[7:]
        self.v = self.data.qvel
        self.com = self.data.subtree_com[1]
        self.feet = self.data.site_xpos[self.soles]
        self.hands = self.data.site_xpos[self.palms]
        self.hand_rot = self.data.site_xmat[self.palms].reshape(2, 3, 3)

    def jacobian(self, point, body):
        jac = np.empty((6, NV))
        jac_dot = np.empty((6, NV))
        mj.mj_jac(self.model, self.data, jac[:3], jac[3:], point, body)
        mj.mj_jacDot(self.model, self.data, jac_dot[:3], jac_dot[3:], point, body)
        return jac, jac_dot @ self.v

    def site_jacobian(self, site):
        return self.jacobian(self.data.site_xpos[site], self.model.site_bodyid[site])

    def control(self, cmd):
        support = tuple(np.flatnonzero(cmd.support))
        n = NV + 6 * len(support)
        jac_rows = []
        targets = []

        def task(jac, accel, weight):
            weights = np.broadcast_to(weight, (len(jac),))
            jac_rows.append(jac * weights[:, None])
            targets.append(accel * weights)

        bias = self.data.qfrc_bias - self.data.qfrc_passive
        com_jac = self.inertia[:3] / self.mass
        com_bias = self.data.qfrc_bias[:3] / self.mass + self.model.opt.gravity
        com_acc = cmd.com_a + 60. * (cmd.com - self.com[:2]) + 15. * (cmd.com_v - com_jac[:2] @ self.v)
        task(com_jac[:2], np.clip(com_acc, -4., 4.) - com_bias[:2], 9.)

        base_jac = np.eye(NV)[:6]
        height_a = cmd.height_a + 125. * (cmd.height - self.data.qpos[2]) + 23. * (cmd.height_v - self.v[2])
        task(base_jac[2:3], np.array([np.clip(height_a, -20., 20.)]), 6.)
        base_rot = self.data.xmat[1].reshape(3, 3)
        pelvis_a = 90. * rot_error(roll(cmd.body_roll * .65) @ pitch(cmd.pelvis_pitch), base_rot) - 18. * (base_rot @ self.v[3:6])
        task(base_rot @ base_jac[3:6], pelvis_a, [2.7, 2.5, 3.])

        torso_jac, torso_bias = self.jacobian(self.data.xpos[self.torso], self.torso)
        torso_rot = self.data.xmat[self.torso].reshape(3, 3)
        torso_a = 120. * rot_error(roll(cmd.body_roll) @ pitch(cmd.torso_pitch), torso_rot) - 20. * (torso_jac[3:] @ self.v)
        task(torso_jac[3:], torso_a - torso_bias[3:], [3., 3.5, 3.])

        qrest = NEUTRAL.copy()
        qrest[14] = np.clip(cmd.torso_pitch-cmd.pelvis_pitch, -.48, .48)
        if cmd.hands is not None:
            qrest[[16, 23]] = [.4, -.4]
            qrest[[17, 24]] = [.35, -.35]
        post_acc = 22. * (qrest - self.q) - 8. * self.v[6:]
        lower = self.joint_low + .045
        upper = self.joint_high - .045
        near_low = self.q < lower
        near_high = self.q > upper
        post_acc += 650. * (np.maximum(lower-self.q, 0.) - np.maximum(self.q-upper, 0.))
        post_acc -= 15. * (near_low | near_high) * self.v[6:]
        post_weights = np.array([.26, .4, .55, .3, .25, .75] * 2 + [.6, .55, .55] + [.5] * 14)
        post_weights[near_low | near_high] *= 3.
        task(np.eye(NV)[6:], post_acc, post_weights)

        foot_jacs = []
        for i, site in enumerate(self.soles):
            jac, jd = self.site_jacobian(site)
            foot_jacs.append(jac)
            error = cmd.feet[i] - self.feet[i]
            velocity = jac @ self.v
            foot_rot = self.data.site_xmat[site].reshape(3, 3)
            ang_error = rot_error(cmd.foot_rot[i], foot_rot)
            if i in support:
                # A stance foot tracks its planted pose with limited corrective speed.
                lin = np.clip(error, -.018, .018) * 100. - 16. * velocity[:3]
                ang = 165. * ang_error - 19. * velocity[3:]
                task(jac, np.r_[lin, ang] - jd, [22., 22., 22., 9., 9., 8.])
            else:
                lin = cmd.foot_a[i] + 180. * error + 26. * (cmd.foot_v[i] - velocity[:3])
                ang = 145. * ang_error - 20. * velocity[3:]
                task(jac, np.r_[lin, ang] - jd, [12., 12., 12., 4.5, 4.5, 4.])

        external = np.zeros(NV)
        if cmd.hands is not None:
            for i, site in enumerate(self.palms):
                jac, jd = self.site_jacobian(site)
                vel = jac @ self.v
                error = cmd.hands[i] - self.hands[i]
                lin = cmd.hand_a[i] + 155. * error + 22. * (cmd.hand_v[i] - vel[:3])
                ang = 110. * rot_error(cmd.hand_rot[i], self.hand_rot[i]) - 18. * vel[3:]
                task(jac, np.r_[np.clip(lin, -30., 30.), ang] - jd,
                     [4., 4.5 if cmd.clamp == 0. else 2.5, 4.3, 1.3, 1.5, 1.6])
                reaction = cmd.clamp * SIGNS[i] * cmd.grip_axis
                reaction[2] -= cmd.load * MASS_BOX * 9.81 / 2
                external += jac[:3].T @ reaction

        mat = np.concatenate(jac_rows)
        goal = np.concatenate(targets)
        hessian = np.zeros((n, n))
        hessian[:NV, :NV] = mat.T @ mat
        hessian[np.arange(NV), np.arange(NV)] += .02
        linear = np.zeros(n)
        linear[:NV] = mat.T @ goal
        dynamics = np.zeros((NV, n))
        dynamics[:, :NV] = self.inertia
        inequalities = np.zeros((len(support) * len(WRENCH_LIMITS), n))
        load_share = cmd.load_share[support[0]] if len(support) == 2 else 1.
        for j, i in enumerate(support):
            jac = foot_jacs[i]
            columns = slice(NV + 6 * j, NV + 6 * (j + 1))
            dynamics[:, columns] = -jac.T * FOOT_SCALE
            weights = np.array([.17, .17, .23, .27, .26, .26])**2
            hessian[columns, columns] = np.diag(weights)
            desired = np.zeros(6)
            desired[2] = (load_share if j == 0 else 1. - load_share) * (self.mass + cmd.load) * 9.81 / 100.
            linear[columns] = desired * weights
            rows = slice(len(WRENCH_LIMITS) * j, len(WRENCH_LIMITS) * (j + 1))
            limits = WRENCH_LIMITS.copy()
            actual_roll = self.data.site_xmat[self.soles[i]][7]
            edge = np.clip((abs(actual_roll) - .045) / .11, 0., 1.)
            if actual_roll > 0.:
                limits[4, 2] += 3.9 * edge
                limits[5, 2] -= .5 * edge
            else:
                limits[5, 2] += 3.9 * edge
                limits[4, 2] -= .5 * edge
            inequalities[rows, columns] = limits

        if support != self.old_support:
            self.warm = []
        self.old_support = support
        solution, self.warm = constrained_fit(hessian, linear, dynamics[:6], (external-bias)[:6],
                                               inequalities, self.warm)
        self.forces = (solution[NV:].reshape(-1, 6) * FOOT_SCALE).copy()
        self.tau = np.clip((dynamics @ solution + bias - external)[6:], -LIMIT, LIMIT)
        return self.tau


class Command:
    def __init__(self, feet, com):
        self.feet = feet.copy()
        self.foot_rot = [EYE.copy(), EYE.copy()]
        self.foot_v = np.zeros((2, 3))
        self.foot_a = np.zeros((2, 3))
        self.support = [True, True]
        self.load_share = [.5, .5]
        self.com = com.copy()
        self.com_v = np.zeros(2)
        self.com_a = np.zeros(2)
        self.height = .74
        self.height_v = self.height_a = 0.
        self.pelvis_pitch = self.torso_pitch = self.body_roll = 0.
        self.hands = None
        self.hand_rot = [EYE.copy(), EYE.copy()]
        self.hand_v = np.zeros((2, 3))
        self.hand_a = np.zeros((2, 3))
        self.clamp = self.load = 0.
        self.grip_axis = np.array([0., 1., 0.])


class Motion:
    def __init__(self, robot, state):
        self.feet = robot.feet.copy()
        self.feet[:, 2] = 0.
        self.center = self.feet[:, :2].mean(axis=0)
        self.base_z = state[3]
        self.start_com = robot.com[:2].copy()
        self.start_hands = robot.hands.copy()
        self.box_start = state[79:82].copy()
        self.box_frame = box_rotation(state)
        self.box_yaw = np.arctan2(self.box_frame[1, 0], self.box_frame[0, 0])
        self.box_frame = Rotation.from_euler("z", self.box_yaw).as_matrix()
        self.mode = "settle"
        self.clamp_force = 16.
        self.pick_height = .43
        self.pick_pelvis = .48
        self.pick_torso = .92
        self.pick_pitch = .40
        self.carry_height = float(os.getenv("G1_HEIGHT", ".65"))
        self.carry_z = .64
        self.carry_x = .34
        self.grip_gap = .023
        self.pick_z = .195
        self.walk_start = 7.6
        self.plan = None
        self.initial_center = self.center.copy()
        self.track_center = self.center.copy()
        self.done = False
        self.last_box_position = self.box_start.copy()
        self.last_box_quat = state[82:86].copy()
        self.box_speed = 0.
        self.box_angular_speed = 0.
        self.touch_time = None
        self.stable_time = None
        self.release_time = None

    def grip(self, center, gap, angle, yaw=None):
        frame = self.box_frame if yaw is None else Rotation.from_euler("z", yaw).as_matrix()
        return (np.array([center + frame @ np.array([-.015, side * (HALF_BOX[1] + gap), 0.])
                          for side in SIGNS]), [frame @ pitch(angle)] * 2)

    def build_walk(self, start, goal):
        count = max(1, int(np.ceil(abs(goal[0] - start[0]) / .174)))
        step = (goal[0] - start[0]) / count
        feet = self.feet.copy()
        com = self.walk_initial_com.copy()
        plan = []
        for k in range(count + 1):
            swing = k % 2
            stance = 1 - swing
            target = feet[swing].copy()
            target[0] = start[0] + min(k + 1, count) * step
            beta = min(1., (k + 1) / count)
            target[1] = start[1] + beta * (goal[1] - start[1]) + SIGNS[swing] * STEP_WIDTH
            support_com = feet[stance, :2].copy()
            support_com[0] += .016
            support_com[1] -= SIGNS[stance] * .003
            plan.append((feet.copy(), com.copy(), support_com, swing, target))
            feet[swing] = target
            com = support_com
        self.final_feet = feet
        self.final_com = feet[:, :2].mean(axis=0)
        # Use a bounded ZMP reference at the stance sole and preview the body transfer.
        sample_t = np.arange(0., len(plan) * STEP + 2.4, DT)
        zmp = np.empty((len(sample_t), 2))
        for i, ti in enumerate(sample_t):
            k = int(ti / STEP)
            if k < len(plan):
                start = plan[k][1]
                end = plan[k][2]
                u = ti - k * STEP
                s = curve(u-.14, SHIFT-.27)[0]
            else:
                start, end = plan[-1][2], self.final_com
                s = curve(ti-len(plan)*STEP, 1.)[0]
            zmp[i] = start + s * (end-start)
        omega = np.sqrt(9.81/(self.carry_height-.045))
        decay = np.exp(-omega * DT)
        dcm = np.empty_like(zmp)
        dcm[-1] = zmp[-1]
        for i in range(len(zmp)-2, -1, -1):
            dcm[i] = zmp[i] + decay * (dcm[i+1]-zmp[i])
        preview_com = np.empty_like(zmp)
        preview_com[0] = self.walk_initial_com
        for i in range(len(zmp)-1):
            preview_com[i+1] = dcm[i] + decay * (preview_com[i]-dcm[i])
        self.preview_com = preview_com
        self.preview_v = omega * (dcm - preview_com)
        self.preview_a = omega**2 * (preview_com - zmp)
        return plan

    def walk(self, cmd, t):
        shift, swing_time = SHIFT, SWING
        step_time = STEP
        sample = min(round(t / DT), len(self.preview_com)-1)
        cmd.com = self.preview_com[sample].copy()
        cmd.com_v = self.preview_v[sample]
        cmd.com_a = self.preview_a[sample]
        k = int(t / step_time)
        u = t - k * step_time
        if k >= len(self.plan):
            cmd.feet = self.final_feet.copy()
            self.track_center = self.final_com.copy()
            cmd.body_roll = SIGNS[self.plan[-1][3]] * BODY_ROLL * (1. - curve(t-len(self.plan)*step_time, 1.1)[0])
            return t-len(self.plan)*step_time-1.65

        feet, _, _, swing, target = self.plan[k]
        stance = 1 - swing
        cmd.feet = feet.copy()
        s, sd, sdd = curve(u, shift)
        cmd.load_share[stance] = .5 + s * .48
        cmd.load_share[swing] = .5 - s * .48
        # Roll the departing foot onto its inner edge to clear the ankle
        # joint limit as the body moves over the supporting foot.
        rock, _, _ = curve(u-.13, shift-.28)
        unrock, _, _ = curve(u-shift, .42)
        rock_angle = SIGNS[swing] * ROCK_ANGLE * rock * (1. - unrock)
        cmd.foot_rot[swing] = roll(rock_angle)
        cmd.feet[swing, 2] += .029 * np.sin(abs(rock_angle))
        old_roll = -SIGNS[swing] * BODY_ROLL if k else 0.
        cmd.body_roll = old_roll + s * (SIGNS[swing] * BODY_ROLL - old_roll)
        s, sd, sdd = curve(u-shift, swing_time)
        delta = target - feet[swing]
        cmd.feet[swing] += s * delta
        cmd.foot_v[swing] = sd * delta
        cmd.foot_a[swing] = sdd * delta
        if shift <= u < shift + swing_time:
            cmd.support[swing] = False
            swing_u = (u - shift) / swing_time
            h = .055
            cmd.feet[swing, 2] += h * np.sin(np.pi * swing_u)**2
            cmd.foot_v[swing, 2] += h * np.pi * np.sin(2. * np.pi * swing_u) / swing_time
            cmd.foot_a[swing, 2] += 2. * h * (np.pi / swing_time)**2 * np.cos(2. * np.pi * swing_u)
        a, _, _ = curve(u, step_time)
        self.track_center = feet[:, :2].mean(axis=0) + .5 * a * delta[:2]
        return -1.

    def command(self, t, robot, state):
        cmd = Command(self.feet, self.center)
        cmd.grip_axis = self.box_frame[:, 1]
        box = state[79:82]
        self.box_speed += .07 * (np.linalg.norm(box - self.last_box_position) / DT - self.box_speed)
        self.last_box_position = box.copy()
        quat = state[82:86]
        sign = 1. if quat @ self.last_box_quat >= 0. else -1.
        angular_speed = 2. * np.linalg.norm(quat - sign * self.last_box_quat) / DT
        self.box_angular_speed += .07 * (angular_speed - self.box_angular_speed)
        self.last_box_quat = quat.copy()
        pick_center = self.box_start.copy()
        pick_center[2] = self.pick_z
        open_pose, pick_rot = self.grip(pick_center, .075, self.pick_pitch)
        grip_pose, _ = self.grip(pick_center, self.grip_gap, self.pick_pitch)
        carry_center = np.r_[self.initial_center + [self.carry_x, self.box_start[1]], self.carry_z]
        carry_pose, carry_rot = self.grip(carry_center, self.grip_gap, .12, 0.)

        if t < 1.05:
            self.mode = "settle"
            s, sd, sdd = curve(t, .8)
            cmd.height = self.base_z + s * (.74 - self.base_z)
            cmd.height_v = sd * (.74 - self.base_z)
            cmd.height_a = sdd * (.74 - self.base_z)
            cmd.com = self.start_com + s * (self.center - self.start_com)
        elif t < 3.55:
            self.mode = "reach"
            s, sd, sdd = curve(t-1.05, 2.5)
            cmd.height = .74 + s * (self.pick_height - .74)
            cmd.height_v = sd * (self.pick_height - .74)
            cmd.height_a = sdd * (self.pick_height - .74)
            cmd.pelvis_pitch = s * self.pick_pelvis
            cmd.torso_pitch = s * self.pick_torso
            cmd.com[0] += s * .035
            cmd.hands = self.start_hands + s * (open_pose - self.start_hands)
            cmd.hand_v = sd * (open_pose - self.start_hands)
            cmd.hand_a = sdd * (open_pose - self.start_hands)
            cmd.hand_rot = [self.box_frame @ pitch(.95 + s * (self.pick_pitch - .95))] * 2
        elif t < 4.8:
            self.mode = "grip"
            s, sd, sdd = curve(t-3.55, .95)
            cmd.height = self.pick_height
            cmd.pelvis_pitch, cmd.torso_pitch = self.pick_pelvis, self.pick_torso
            cmd.com[0] += .035
            cmd.hands = open_pose + s * (grip_pose - open_pose)
            cmd.hand_v = sd * (grip_pose - open_pose)
            cmd.hand_a = sdd * (grip_pose - open_pose)
            cmd.hand_rot = pick_rot
            cmd.clamp = self.clamp_force * curve(t-4.1, .65)[0]
        elif t < self.walk_start:
            self.mode = "lift"
            s, sd, sdd = curve(t-4.8, 2.55)
            cmd.height = self.pick_height + s * (self.carry_height - self.pick_height)
            cmd.height_v = sd * (self.carry_height - self.pick_height)
            cmd.height_a = sdd * (self.carry_height - self.pick_height)
            cmd.pelvis_pitch = (1. - s) * self.pick_pelvis + s * .035
            cmd.torso_pitch = (1. - s) * self.pick_torso + s * .13
            cmd.com[0] += (1. - s) * .035
            cmd.hands = grip_pose + s * (carry_pose - grip_pose)
            cmd.hand_v = sd * (carry_pose - grip_pose)
            cmd.hand_a = sdd * (carry_pose - grip_pose)
            cmd.hand_rot = self.grip(carry_center, self.grip_gap,
                                     self.pick_pitch + s * (.12 - self.pick_pitch), (1. - s) * self.box_yaw)[1]
            cmd.clamp = self.clamp_force
            cmd.load = curve(t-4.8, .6)[0]
        else:
            self.mode = "walk"
            if self.plan is None:
                self.feet = robot.feet.copy()
                self.feet[:, 2] = 0.
                self.center = self.feet[:, :2].mean(axis=0)
                self.walk_initial_com = robot.com[:2].copy()
                self.carry_x -= self.center[0] - self.initial_center[0]
                goal = self.center + MARKER[:2] - box[:2]
                if box[2] < .27:
                    goal = self.center + MARKER[:2] - carry_center[:2]
                self.plan = self.build_walk(self.center, goal)
            elapsed = self.walk(cmd, t - self.walk_start)
            cmd.height = self.carry_height
            cmd.pelvis_pitch, cmd.torso_pitch = .035, .13
            hand_center = np.r_[self.track_center + [self.carry_x, self.box_start[1]] + .68 * (cmd.com-self.track_center),
                                self.carry_z]
            cmd.hands, cmd.hand_rot = self.grip(hand_center, self.grip_gap, .12, 0.)
            cmd.hand_v[:] = np.r_[.68 * cmd.com_v, 0.]
            cmd.hand_a[:] = np.r_[.68 * cmd.com_a, 0.]
            cmd.clamp = self.clamp_force
            cmd.load = 1.
            if elapsed >= 0.:
                self.set_down(cmd, box, state, elapsed, hand_center)
        return cmd

    def set_down(self, cmd, box, state, elapsed, hand_center):
        self.mode = "lower"
        if not hasattr(self, "lower_shift"):
            self.lower_shift = np.clip(MARKER[:2] - box[:2], -.085, .085)
        s, sd, sdd = curve(elapsed, 2.65)
        cmd.height = self.carry_height + s * (self.pick_height - self.carry_height)
        cmd.height_v = sd * (self.pick_height - self.carry_height)
        cmd.height_a = sdd * (self.pick_height - self.carry_height)
        cmd.pelvis_pitch = (1. - s) * .035 + s * self.pick_pelvis
        cmd.torso_pitch = (1. - s) * .13 + s * self.pick_torso
        cmd.com[0] += s * .035
        landing = np.r_[hand_center[:2] + self.lower_shift, self.pick_z - .012]
        center = hand_center + s * (landing - hand_center)
        cmd.hand_v[:] = sd * (landing - hand_center)
        cmd.hand_a[:] = sdd * (landing - hand_center)

        rotation = box_rotation(state)
        bottom = box[2] - np.abs(rotation[2]) @ HALF_BOX
        upright = rotation[2, 2]
        if elapsed > 1.6 and bottom < .008 and box[2] < .23 and self.touch_time is None:
            self.touch_time = elapsed
        unload = curve(elapsed - self.touch_time, 1.05)[0] if self.touch_time is not None else 0.
        # Let the floor take the load while the palms stay beside the carton.
        gap = self.grip_gap + .021 * unload
        cmd.clamp = self.clamp_force * (1. - unload) + 2.5 * unload
        cmd.load = 1. - unload
        tilt = np.arctan2(-rotation[2, 0], upright)
        angle = .12 + s * (self.pick_pitch - .12) - .55 * unload * np.clip(tilt, -.4, .4)
        cmd.hands, cmd.hand_rot = self.grip(center, gap, angle, 0.)

        if self.release_time is None and elapsed >= 2.7:
            steady = (abs(box[2] - HALF_BOX[2]) < .009 and upright > .9975
                      and self.box_speed < .014 and self.box_angular_speed < .065
                      and abs(bottom) < .004 and np.linalg.norm(box[:2] - MARKER[:2]) < TARGET_RADIUS)
            if steady and self.stable_time is None:
                self.stable_time = elapsed
            if not steady:
                self.stable_time = None
            if self.stable_time is not None and elapsed - self.stable_time >= .34:
                self.release_time = elapsed
                self.release_angle = angle
                print(f"{state[0]:.2f} box settled at {np.round(box, 4).tolist()}, "
                      f"tilt={np.degrees(np.arccos(np.clip(upright, -1., 1.))):.1f} deg",
                      file=sys.stderr, flush=True)

        if self.release_time is None:
            return

        released_for = elapsed - self.release_time
        if released_for < .9:
            self.mode = "release"
            r, _, _ = curve(released_for, .8)
            cmd.clamp *= 1. - r
            cmd.hands, cmd.hand_rot = self.grip(landing, gap + .085 * r, self.release_angle, 0.)
        else:
            self.mode = "withdraw"
            r, rd, rdd = curve(released_for-.9, 1.85)
            cmd.clamp = cmd.load = 0.
            cmd.height = self.pick_height + r * (.74 - self.pick_height)
            cmd.height_v = rd * (.74 - self.pick_height)
            cmd.height_a = rdd * (.74 - self.pick_height)
            cmd.pelvis_pitch = (1. - r) * self.pick_pelvis
            cmd.torso_pitch = (1. - r) * self.pick_torso
            cmd.com[0] = self.final_com[0] + (1. - r) * .035
            far = landing + r * np.array([-.18, 0., .46])
            cmd.hands, cmd.hand_rot = self.grip(far, gap + .085, self.release_angle + .38*r, 0.)
            self.done = (released_for > 3.5 and abs(box[2] - HALF_BOX[2]) < .006
                         and upright > .998 and self.box_speed < .008
                         and self.box_angular_speed < .04
                         and np.linalg.norm(box[:2] - MARKER[:2]) < TARGET_RADIUS)


def report(t, robot, motion, state):
    def rounded(a):
        return np.round(a, 3).tolist()
    print(f"{t:5.2f} {motion.mode} pelvis={rounded(state[1:4])} com={rounded(robot.com)} "
          f"box={rounded(state[79:82])} hands={rounded(robot.hands)} "
          f"feet={rounded(robot.feet)} zforce={rounded(robot.forces[:, 2])}",
          file=sys.stderr, flush=True)


def main():
    robot = Robot()
    initialized = False
    stop_time = float(os.getenv("G1_STOP_TIME", "44.9"))
    interval = max(1, int(float(os.getenv("G1_LOG_INTERVAL", "2.0")) / .002))
    previous_mode = None
    for i, state in enumerate(states()):
        t = state[0]
        if i % STRIDE == 0:
            robot.observe(state)
            if not initialized:
                motion = Motion(robot, state)
                initialized = True
            cmd = motion.command(t, robot, state)
            robot.control(cmd)
            if i % interval < STRIDE or motion.mode != previous_mode or motion.done:
                report(t, robot, motion, state)
                previous_mode = motion.mode
            if motion.done:
                distance = np.linalg.norm(state[79:81] - MARKER[:2])
                print(f"{t:.2f} complete, marker error {distance:.4f} m", file=sys.stderr, flush=True)
                return
            if t >= stop_time or state[3] < .23:
                print(f"{t:.2f} stopped during {motion.mode}", file=sys.stderr, flush=True)
                return
        send(robot.tau)


if __name__ == "__main__":
    main()
