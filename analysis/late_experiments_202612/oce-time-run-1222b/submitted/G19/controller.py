"""Torque-level whole-body control using the G1 inertial model."""
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.linalg import solve
from scipy.spatial.transform import Rotation

MODEL = Path(__file__).with_name("g1_dynamics.xml")
LIMIT = np.array([88, 139, 88, 139, 50, 50] * 2 + [88, 50, 50] +
                 [25, 25, 25, 25, 25, 5, 5] * 2)
SOLE = np.array([0.035, 0.0, -0.035])
PALM = np.array([[0.100, -0.012, 0.005], [0.100, 0.012, 0.005]])
WRENCH_SCALE = np.array([100., 100., 100., 10., 10., 10.])


def yaw_matrix(yaw):
    return Rotation.from_rotvec([0., 0., yaw]).as_matrix()


def pitch_matrix(pitch):
    return Rotation.from_rotvec([0., pitch, 0.]).as_matrix()


def angular_error(target, current):
    return Rotation.from_matrix(target @ current.T).as_rotvec()


def contact_bounds():
    """Friction pyramid and center-of-pressure bounds at a sole center."""
    return np.array([[1, 0, -.60, 0, 0, 0], [-1, 0, -.60, 0, 0, 0],
                     [0, 1, -.60, 0, 0, 0], [0, -1, -.60, 0, 0, 0],
                     [0, 0, -.024, 1, 0, 0], [0, 0, -.024, -1, 0, 0],
                     [0, 0, -.079, 0, 1, 0], [0, 0, -.079, 0, -1, 0],
                     [0, 0, -.032, 0, 0, 1], [0, 0, -.032, 0, 0, -1],
                     [0, 0, -1, 0, 0, 0]]) * WRENCH_SCALE


BOUNDS = contact_bounds()


def constrained_least_squares(A, b, equality, rhs, inequality):
    """Solve the small QP with floating-base dynamics as exact equalities."""
    n = A.shape[1]
    hessian = A.T @ A
    hessian.flat[::n + 1] += 1e-5
    kkt = np.zeros((n + 6, n + 6))
    kkt[:n, :n] = hessian
    kkt[:n, n:] = equality.T
    kkt[n:, :n] = equality
    primary_rhs = np.r_[A.T @ b, rhs]
    solution = solve(kkt, primary_rhs, assume_a="sym", check_finite=False)[:n]
    if not len(inequality):
        return solution
    violation = inequality @ solution
    if np.max(violation) < 1e-5:
        return solution
    extra_rhs = np.zeros((n + 6, len(inequality)))
    extra_rhs[:n] = inequality.T
    direction = solve(kkt, extra_rhs, assume_a="sym", check_finite=False)[:n]
    gram = inequality @ direction
    gram.flat[::len(gram) + 1] += 1e-7
    active = []
    best = solution
    for _ in range(35):
        idx = int(np.argmax(violation))
        if violation[idx] < 1e-4 or idx in active:
            break
        active.append(idx)
        while active:
            active_rows = inequality[active]
            weights = solve(gram[np.ix_(active, active)], active_rows @ solution,
                            assume_a="pos", check_finite=False)
            wrong = int(np.argmin(weights))
            if weights[wrong] >= 0:
                break
            del active[wrong]
        best = solution - direction[:, active] @ weights if active else solution
        violation = inequality @ best
    return best


class Kinematics:
    def __init__(self):
        self.model = mj.MjModel.from_xml_path(str(MODEL))
        self.data = mj.MjData(self.model)
        self.next = mj.MjData(self.model)
        self.pelvis_id = self.model.body("pelvis").id
        self.foot_ids = [self.model.body(side + "_ankle_roll_link").id
                         for side in ("left", "right")]
        self.hand_ids = [self.model.body(side + "_wrist_yaw_link").id
                         for side in ("left", "right")]
        self.m = float(self.model.body_subtreemass[self.pelvis_id])
        self.mass = np.empty((35, 35))
        self.com_j = np.empty((3, 35))
        self.com_j_next = np.empty_like(self.com_j)
        self.joint_low = self.model.jnt_range[1:, 0]
        self.joint_high = self.model.jnt_range[1:, 1]

    def set_state(self, state):
        data = self.data
        data.qpos[:] = state[1:37]
        data.qvel[:] = state[37:72]
        mj.mj_fwdPosition(self.model, data)
        mj.mj_fwdVelocity(self.model, data)

    def point(self, body, local):
        rotation = self.data.xmat[body].reshape(3, 3)
        return self.data.xpos[body] + rotation @ local, rotation

    def task(self, body, local):
        position, rotation = self.point(body, local)
        jac = np.empty((6, 35))
        jac_dot = np.empty_like(jac)
        mj.mj_jac(self.model, self.data, jac[:3], jac[3:], position, body)
        mj.mj_jacDot(self.model, self.data, jac_dot[:3], jac_dot[3:], position, body)
        return position, rotation, jac, jac_dot @ self.data.qvel

    def center_of_mass(self):
        q, v = self.data.qpos, self.data.qvel
        mj.mj_jacSubtreeCom(self.model, self.data, self.com_j, self.pelvis_id)
        self.next.qpos[:] = q
        dt = 0.0001
        mj.mj_integratePos(self.model, self.next.qpos, v, dt)
        mj.mj_kinematics(self.model, self.next)
        mj.mj_comPos(self.model, self.next)
        mj.mj_jacSubtreeCom(self.model, self.next, self.com_j_next, self.pelvis_id)
        return (self.data.subtree_com[self.pelvis_id], self.com_j,
                ((self.com_j_next - self.com_j) @ v) / dt)


class WholeBody:
    def __init__(self, robot, initial):
        self.robot = robot
        self.initial_q = initial[8:37].copy()

    def torques(self, frame, state):
        robot = self.robot
        t = state[0]
        data = robot.data
        v = data.qvel
        q = data.qpos[7:]
        mj.mj_fullM(robot.model, robot.mass, data.qM)
        mass = robot.mass
        bias = data.qfrc_bias.copy() - data.qfrc_passive
        if t < .076:
            gravity_free = bias[6:] - mass[6:, :6] @ solve(
                mass[:6, :6], bias[:6], assume_a="pos", check_finite=False)
            return np.clip(gravity_free + 45 * (self.initial_q - q) - 3 * v[6:],
                           -LIMIT, LIMIT)

        stance = [i for i in range(2) if frame.feet[i].support]
        n = 35 + 6 * len(stance)
        dynamic = np.zeros((35, n))
        dynamic[:, :35] = mass
        inequality = np.zeros((len(stance) * len(BOUNDS), n))
        row_blocks, goals = [], []

        def task(jac, command, weight):
            rows = np.zeros((len(jac), n))
            w = np.broadcast_to(weight, (len(jac),))
            rows[:, :35] = w[:, None] * jac
            row_blocks.append(rows)
            goals.append(w * command)

        com, jac, jdotv = robot.center_of_mass()
        com_acc = (frame.com_acc + np.array([42., 48.]) * (frame.com - com[:2]) +
                   np.array([13., 14.]) * (frame.com_vel - jac[:2] @ v))
        task(jac[:2], np.clip(com_acc, -4, 4) - jdotv[:2], [24., 26.])

        eye = np.eye(35)
        dz = frame.height - data.qpos[2]
        root_z_acc = frame.height_acc + 92 * dz + 17 * (frame.height_vel - v[2])
        task(eye[2:3], np.array([np.clip(root_z_acc, -13, 16)]), 24.)
        _, root_r, root_j, root_conv = robot.task(robot.pelvis_id, np.zeros(3))
        pelvis_goal = Rotation.from_euler("xy", [frame.roll, frame.pitch]).as_matrix()
        pelvis_acc = 95 * angular_error(pelvis_goal, root_r) - 17 * root_j[3:] @ v
        task(root_j[3:], pelvis_acc - root_conv[3:], [13., 15., 12.])

        rest = frame.rest.copy()
        posture = np.r_[np.full(12, .27), [2.5, 2.5, 3.7], np.full(14, .28)]
        if frame.hands is None:
            posture[15:] = 1.9
        safe_min = robot.joint_low + .045
        safe_max = robot.joint_high - .045
        rest = np.clip(rest, safe_min, safe_max)
        joint_acc = 25 * (rest - q) - 7 * v[6:]
        limit_error = (np.maximum(0, safe_min - q - .035 * v[6:]) -
                       np.maximum(0, q + .035 * v[6:] - safe_max))
        near_limit = np.abs(limit_error) > 0
        joint_acc[near_limit] = 650 * limit_error[near_limit] - 21 * v[6:][near_limit]
        posture[near_limit] += 5.
        task(eye[6:], joint_acc, posture)

        for i, foot in enumerate(frame.feet):
            pos, rot, J, jdotv = robot.task(robot.foot_ids[i], SOLE)
            vel = J @ v
            pos_error = np.clip(foot.position - pos, -.15, .15)
            kp = np.array([145, 145, 180]) if foot.support else np.array([195, 195, 245])
            kd = np.array([22, 22, 25]) if foot.support else np.array([25, 25, 30])
            motion = foot.acceleration + kp * pos_error + kd * (foot.velocity - vel[:3])
            arot = 145 * angular_error(foot.rotation, rot) - 21 * vel[3:]
            weights = [40, 40, 39, 14, 16, 15] if foot.support else [34, 34, 35, 12, 13, 12]
            # At touchdown the exact contact height depends on the compliance.
            task(J, np.r_[motion, arot] - jdotv, weights)
            if i not in stance:
                continue
            k = stance.index(i)
            cols = slice(35 + 6 * k, 41 + 6 * k)
            dynamic[:, cols] = -J.T * WRENCH_SCALE
            rows = slice(k * len(BOUNDS), (k + 1) * len(BOUNDS))
            inequality[rows, cols] = BOUNDS
            reg = np.zeros((6, n))
            wrench_weights = np.array([.75, .75, 1.8, 1.0, 1.0, 1.5])
            reg[:, cols] = np.diag(wrench_weights)
            nominal = np.r_[robot.m * com_acc, robot.m * (9.8 + root_z_acc * .20),
                            0., 0., 0.]
            nominal *= 1. if len(stance) == 1 else foot.load
            row_blocks.append(reg)
            goals.append(wrench_weights * nominal / WRENCH_SCALE)

        if frame.hands is not None:
            for i, hand in enumerate(frame.hands):
                pos, rot, J, jdotv = robot.task(robot.hand_ids[i], PALM[i])
                vel = J @ v
                error = np.clip(hand.position - pos, -.20, .20)
                a = hand.acceleration + 160 * error + 24 * (hand.velocity - vel[:3])
                a = np.clip(a, -25., 25.)
                ang = 85 * angular_error(hand.rotation, rot) - 15. * vel[3:]
                trans_weight = np.array([11., 11., 11.])
                if frame.grip > 0:
                    trans_weight[1] = 5.
                    normal = hand.rotation[:, 1] * (1 if i == 0 else -1)
                    # In the clamping direction the motor pushes against the box.
                    normal_error = normal @ error
                    squeeze = frame.grip * np.clip(18. - 180. * normal_error, 0., 32.)
                    force_on_robot = normal * squeeze - np.array([0., 0., 4.9 * frame.carry_load])
                    bias -= J[:3].T @ force_on_robot
                task(J, np.r_[a, ang] - jdotv, np.r_[trans_weight, [4., 3.8, 3.8]])

        solution = constrained_least_squares(
            np.vstack(row_blocks), np.concatenate(goals), dynamic[:6], -bias[:6],
            inequality)
        torque = (dynamic @ solution + bias)[6:]
        ramp = np.clip((t - .076) / .045, .25, 1.)
        return np.clip(torque * ramp, -LIMIT, LIMIT)
