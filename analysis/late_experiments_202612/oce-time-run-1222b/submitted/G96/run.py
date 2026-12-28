import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"

import json
from pathlib import Path
import sys

import mujoco as mj
import numpy as np
from scipy.linalg import lu_factor, lu_solve
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from g1 import states, send
from walk import WalkingPolicy


ROOT = Path(__file__).resolve().parent
SIDES = ("left", "right")
SIGNS = np.array([1.0, -1.0])
SOLE = np.array([0.034, 0, -0.034])
PALMS = np.array([[0.125, -0.035, 0], [0.125, 0.035, 0]])
LIMIT = np.array([88, 139, 88, 139, 50, 50] * 2 + [88, 50, 50] + [25, 25, 25, 25, 25, 5, 5] * 2)


def smooth(t):
    t = np.clip(t, 0, 1)
    return t**3 * (10 + t * (-15 + 6 * t))


def pitch(angle):
    return Rotation.from_rotvec([0, angle, 0]).as_matrix()


def orientation_error(target, current):
    return Rotation.from_matrix(target @ current.T).as_rotvec()


def diagnostic(*args):
    print(*args, file=sys.stderr, flush=True)


class Dynamics:
    def __init__(self):
        self.model = mj.MjModel.from_xml_path(str(ROOT / "g1_dynamics.xml"))
        self.data = mj.MjData(self.model)
        self.feet = [self.model.body(side + "_ankle_roll_link").id for side in SIDES]
        self.hands = [self.model.body(side + "_wrist_yaw_link").id for side in SIDES]
        self.torso = self.model.body("torso_link").id
        self.pelvis = self.model.body("pelvis").id
        self.joints = np.eye(self.model.nv)[6:]
        self.mass = np.zeros((self.model.nv, self.model.nv))
        self.jcom = np.zeros((3, self.model.nv))
        self.previous_jcom = None
        self.identity = np.eye(3)

    def observe(self, state, interval):
        d, m = self.data, self.model
        d.qpos[:] = state[1:37]
        d.qvel[:] = state[37:72]
        mj.mj_forward(m, d)
        mj.mj_fullM(m, self.mass, d.qM)
        mj.mj_jacSubtreeCom(m, d, self.jcom, self.pelvis)
        self.com = d.subtree_com[self.pelvis].copy()
        self.velocity = d.qvel.copy()
        self.com_drift = np.zeros(3)
        if self.previous_jcom is not None:
            self.com_drift = ((self.jcom - self.previous_jcom) / interval) @ self.velocity
        self.previous_jcom = self.jcom.copy()
        self.foot = [self.frame(i, SOLE) for i in self.feet]
        self.hand = [self.frame(i, loc) for i, loc in zip(self.hands, PALMS)]
        self.chest = self.frame(self.torso, np.zeros(3))
        self.hip = self.frame(self.pelvis, np.zeros(3))

    def frame(self, index, local):
        d, m = self.data, self.model
        rotation = d.xmat[index].reshape(3, 3)
        point = d.xpos[index] + rotation @ local
        jac = np.zeros((6, m.nv))
        derivative = np.zeros_like(jac)
        mj.mj_jac(m, d, jac[:3], jac[3:], point, index)
        mj.mj_jacDot(m, d, derivative[:3], derivative[3:], point, index)
        return point.copy(), rotation.copy(), jac, derivative @ self.velocity

    def task(self, frame, position, rotation, linear_gains, angular_gains):
        point, basis, jac, drift = frame
        speed = jac @ self.velocity
        linear = linear_gains[0] * np.clip(position - point, -.10, .10) - linear_gains[1] * speed[:3]
        angular = angular_gains[0] * orientation_error(rotation, basis) - angular_gains[1] * speed[3:]
        return jac, np.r_[linear, angular] - drift

    def control(self, reference, posture):
        m, d = self.model, self.data
        matrices, values = [], []

        def add(jac, target, weight):
            matrices.append(jac * np.asarray(weight).reshape(-1, 1))
            values.append(target * weight)

        # A weak joint posture selects a solution when Cartesian tasks leave freedom.
        joint_speed = self.velocity[6:]
        target = 22 * (posture - d.qpos[7:]) - 7 * joint_speed
        low = m.jnt_range[1:, 0] + .035
        high = m.jnt_range[1:, 1] - .035
        forecast = d.qpos[7:] + .09 * joint_speed
        correction = np.clip(forecast, low, high) - forecast
        target += 280 * correction
        weights = np.r_[np.full(12, .12), [.18, .2, .2], np.full(14, .07)]
        if reference.arm_pose is not None:
            target[15:] = 70 * (reference.arm_pose - d.qpos[22:]) - 13 * joint_speed[15:]
            target[15:] += 280 * correction[15:]
            weights[15:] = np.array([.45, .26, .30, .74, .19, .22, .20] * 2)
        weights += 2 * (np.abs(correction) > 0)
        add(self.joints, target, weights)

        com_speed = self.jcom @ self.velocity
        com_acc = np.array([45, 45, 95]) * (reference.com - self.com)
        com_acc -= np.array([10, 10, 18]) * com_speed
        add(self.jcom, np.clip(com_acc, -14, 14) - self.com_drift, np.array([20, 20, 11]))

        for frame, goal, weight in ((self.chest, reference.chest, 2.5), (self.hip, reference.hip, reference.hip_weight)):
            _, basis, jac, drift = frame
            angular = 85 * orientation_error(goal, basis) - 15 * (jac[3:] @ self.velocity)
            add(jac[3:], angular - drift[3:], weight)

        # Both soles support the robot during manipulation.
        constraints, contact_acc = [], []
        for foot, target_position in zip(self.foot, reference.feet):
            jac, acceleration = self.task(foot, target_position, self.identity, (35, 7), (38, 8))
            constraints.append(jac)
            contact_acc.append(acceleration)

        wrench_hands = np.zeros(m.nv)
        if reference.hands is not None:
            for i, hand in enumerate(self.hand):
                jac, acceleration = self.task(hand, reference.hands[i], reference.hand_rotation, (120, 18), (95, 14))
                add(jac, acceleration, np.array([5.5, 5.5, 6.5, .85, .85, .85]))
                wrench_hands += jac[:3].T @ reference.hand_forces[i]

        a, b = np.vstack(matrices), np.concatenate(values)
        j = np.vstack(constraints)
        hessian = a.T @ a + .009 * np.eye(m.nv)
        kkt = np.block([[hessian, j.T], [j, -.0002 * np.eye(len(j))]])
        factor = lu_factor(kkt)
        solution = lu_solve(factor, np.r_[a.T @ b, np.concatenate(contact_acc)])
        bias = d.qfrc_bias - d.qfrc_passive - wrench_hands
        boundaries = self.contact_bounds(reference.feet)
        inequalities = boundaries @ self.mass[:6]
        bounds = -boundaries @ bias[:6]
        bounds[-2:] += [-120, 530]
        acceleration = self.project_acceleration(factor, solution, inequalities, bounds)
        force = self.mass @ acceleration + bias
        ground = self.support_wrenches(force[:6])
        tau = force - sum(foot[2].T @ wrench for foot, wrench in zip(self.foot, ground))
        return np.clip(tau[6:], -LIMIT, LIMIT)

    def contact_bounds(self, feet):
        corners = feet[:, None, :2] + np.array([[-.065, -.019], [-.065, .019], [.070, -.019], [.070, .019]])
        hull = ConvexHull(corners.reshape(-1, 2))
        base = self.data.qpos[:3]
        center = feet.mean(axis=0)
        offset = base - center
        moment_to_center = np.column_stack((np.cross(offset, np.eye(3)).T, self.hip[1]))
        normals = hull.equations[:, :2]
        edges = hull.equations[:, 2] + normals @ center[:2]
        boundaries = normals @ np.vstack((-moment_to_center[1], moment_to_center[0]))
        boundaries[:, 2] += edges
        force_limits = np.array([[1, 0, -.5, 0, 0, 0], [-1, 0, -.5, 0, 0, 0],
                                 [0, 1, -.5, 0, 0, 0], [0, -1, -.5, 0, 0, 0],
                                 [0, 0, -1, 0, 0, 0], [0, 0, 1, 0, 0, 0]])
        return np.vstack((boundaries, force_limits))

    def project_acceleration(self, factor, solution, inequalities, bounds):
        # Enforce the support polygon and friction bounds in the acceleration solve.
        nv = self.model.nv
        violation = inequalities @ solution[:nv] - bounds
        if max(violation) < 1e-7:
            return solution[:nv]
        extended = np.zeros((len(solution), len(bounds)))
        extended[:nv, :] = inequalities.T
        directions = lu_solve(factor, extended)[:nv]
        coupling = inequalities @ directions
        active = []
        corrected = solution[:nv]
        for _ in range(16):
            excess = inequalities @ corrected - bounds
            excess[active] = -np.inf
            index = int(np.argmax(excess))
            if excess[index] < 1e-6:
                break
            active.append(index)
            while active:
                system = coupling[np.ix_(active, active)] + 1e-9 * np.eye(len(active))
                multipliers = np.linalg.solve(system, violation[active])
                if min(multipliers) >= -1e-8:
                    corrected = solution[:nv] - directions[:, active] @ multipliers
                    break
                del active[int(np.argmin(multipliers))]
            if not active:
                corrected = solution[:nv]
        return corrected

    def support_wrenches(self, floating_force):
        base = self.data.qpos[:3]
        rotation = self.hip[1]
        force = floating_force[:3]
        moment = rotation @ floating_force[3:]
        positions = np.array([foot[0] for foot in self.foot])
        center = positions.mean(axis=0)
        moment_at_center = moment + np.cross(base - center, force)
        offset = positions[0] - positions[1]
        cop = np.array([-moment_at_center[1], moment_at_center[0]]) / max(force[2], 60)
        fraction = np.clip(.5 + cop[1] / offset[1], .015, .985)
        weights = np.array([fraction, 1 - fraction])
        remaining = moment - np.cross(weights @ positions - base, force)
        return [weight * np.r_[force, remaining] for weight in weights]


class Reference:
    def __init__(self, feet, com):
        self.feet = feet.copy()
        self.com = com.copy()
        self.chest = np.eye(3)
        self.hip = np.eye(3)
        self.hip_weight = .75
        self.arm_pose = None
        self.hands = None
        self.hand_rotation = np.eye(3)
        self.hand_forces = np.zeros((2, 3))


class Carry:
    def __init__(self):
        self.robot = Dynamics()
        self.target = json.loads((ROOT / "target.json").read_text())
        self.posture = None
        self.prev_t = None
        self.hands_start = None
        self.walker = WalkingPolicy()
        self.walk_started = 11.8
        self.plant_time = None
        self.done = False
        self.plant_feet = None
        self.plant_com = None
        self.plant_hands = None
        self.upper_stand = None
        self.ground_hands = None
        self.ground_com = None
        self.landed_crouch = None
        self.last_box = None
        self.box_velocity = np.zeros(3)
        self.grounded_since = None
        self.release_time = None
        self.plant_orientation = None
        self.plant_torque = None
        self.pick_arms = None
        self.plant_arms = None

    def update(self, state):
        t = state[0]
        interval = .004 if self.prev_t is None else max(t - self.prev_t, .001)
        self.prev_t = t
        model = self.robot
        model.observe(state, interval)
        if self.last_box is not None:
            raw_velocity = (state[79:82] - self.last_box) / interval
            self.box_velocity += min(1, interval / .085) * (raw_velocity - self.box_velocity)
        self.last_box = state[79:82].copy()
        if self.posture is None:
            self.posture = state[8:37].copy()
            self.feet = np.array([foot[0] for foot in model.foot])
            self.feet[:, 2] = -.002
            self.hands_start = np.array([hand[0] for hand in model.hand])
            self.box_start = state[79:82].copy()
        if .13 <= t < .45:
            self.feet[:, :2] = [foot[0][:2] for foot in model.foot]
            self.hands_start = np.array([hand[0] for hand in model.hand])

        if 5.35 <= t < 5.55:
            self.pick_arms = state[23:37].copy()

        foot_center = self.feet.mean(axis=0)
        reference = Reference(self.feet, np.r_[foot_center[:2], .665])
        lower = smooth((t - 1.0) / 3.2)
        close = smooth((t - 4.4) / .95)
        raise_box = smooth((t - 5.5) / 3.0)
        crouch = lower * (1 - raise_box)
        reference.com[0] += .018 * crouch - .015 * raise_box
        reference.com[2] -= .240 * crouch + .045 * raise_box
        posture = self.posture.copy()
        posture[14] = .40 * crouch
        width = self.target["box_dimensions_m"][1] / 2
        grasp = self.box_start + [.005, 0, .035 + .295 * raise_box]
        grasp[0] -= .040 * raise_box
        spread = SIGNS * (.108 * smooth((t - 1) / .95))
        reference.hands = self.hands_start + lower * (grasp - self.hands_start)
        reference.hands[:, 1] += spread * (1 - lower) + lower * SIGNS * (width + .095 - .111 * close)
        reference.hand_forces[:, 1] = SIGNS * 19 * close
        reference.hand_forces[:, 2] = -4.9 * raise_box
        if t < 1.0:
            reference.hands = None

        prepare = smooth((t - 8.7) / 3.0)
        reference.com += prepare * np.array([.023, 0, .077])
        reference.chest = pitch(.76 * crouch + .12 * raise_box - .17 * prepare)
        reference.hip = pitch(.36 * crouch - .10 * prepare)
        reference.hip_weight = .75 + 7.0 * prepare
        if reference.hands is not None:
            reference.hands[:, 0] -= .105 * prepare
            reference.hands[:, 2] += .158 * prepare
            reference.hand_rotation = pitch(1.0 - .20 * lower - .68 * raise_box - .08 * prepare)

        if self.plant_time is not None:
            return self.place(state, posture, width)
        if t >= self.walk_started:
            return self.walk(state, reference, posture)


        if int(round(t * 500)) % 250 == 0:
            diagnostic(round(t, 2), "hip", state[1:4].round(3), "com", model.com.round(3),
                       "feet", np.array([x[0] for x in model.foot]).round(3).tolist(),
                       "palms", np.array([x[0] for x in model.hand]).round(3).tolist(),
                       "box", state[79:82].round(3))
        startup = self.posture.copy()
        startup[[5, 11]] = [-.10, .10]
        kp = np.array([130, 110, 90, 150, 45, 45] * 2 + [90, 85, 85] + [35, 32, 24, 32, 15, 10, 10] * 2)
        kd = np.array([5, 5, 4, 6, 3, 3] * 2 + [4, 4, 4] + [2, 2, 1.5, 2, 1, 1, 1] * 2)
        pd = kp * (startup - state[8:37]) - kd * state[43:72]
        mix = smooth((t - .16) / .34)
        if mix == 0:
            return pd
        return mix * model.control(reference, posture) + (1 - mix) * pd

    def walk(self, state, standing, posture):
        t = state[0]
        model = self.robot
        box = state[79:82]
        q = model.data.qpos
        v = model.velocity
        elapsed = t - self.walk_started
        yaw = Rotation.from_quat(q[[4, 5, 6, 3]]).as_euler("xyz")[2]
        heading = Rotation.from_rotvec([0, 0, yaw]).as_matrix()
        if self.upper_stand is None:
            self.upper_stand = q[19:].copy()
        hand_forces = SIGNS[:, None] * 19 * heading[:, 1]
        hand_forces[:, 2] = -4.9

        marker = self.target["center_m"]
        goal = np.array(marker[:2]) - [.418, 0]
        error = goal - q[:2]
        local_error = heading[:2, :2].T @ error
        local_velocity = heading[:2, :2].T @ v[:2]
        command = np.clip(1.9 * local_error - 1.40 * local_velocity, [-.44, -.22], [.29, .22])
        turn = np.clip(-2.6 * yaw + .04, -.45, .45)
        speed_scale = smooth((elapsed - .55) / .75)
        leg_torque = self.walker.torque(state, np.r_[speed_scale * command, turn], elapsed)
        kp = np.array([130, 130, 130] + [65, 60, 55, 65, 22, 20, 20] * 2)
        kd = np.array([5, 5, 5] + [3, 3, 3, 3, 1.4, 1.3, 1.3] * 2)
        upper_torque = kp * (self.upper_stand - q[19:]) - kd * v[18:] + model.data.qfrc_bias[18:]
        for i, hand in enumerate(model.hand):
            upper_torque -= hand[2][:3, 18:].T @ hand_forces[i]
        walking_torque = np.r_[leg_torque, upper_torque]
        lift_mix = smooth(elapsed / .35)
        if lift_mix < 1:
            walking_torque = lift_mix * walking_torque + (1 - lift_mix) * model.control(standing, posture)

        if int(round(t * 500)) % 250 == 0:
            diagnostic(round(t, 2), "walk", state[1:4].round(3), "yaw", round(yaw, 2),
                       "feet", np.array([f[0] for f in model.foot]).round(3).tolist(),
                       "palms", np.array([x[0] for x in model.hand]).round(3).tolist(),
                       "box", box.round(3), "command", command.round(3))
        feet = np.array([foot[0] for foot in model.foot])
        feet_speed = np.array([foot[2][:3] @ v for foot in model.foot])
        center = feet.mean(axis=0)
        distance = marker[0] - center[0]
        com_velocity = model.jcom @ v
        speed = np.linalg.norm(com_velocity[:2])
        hull = ConvexHull((feet[:, None, :2] + np.array(
            [[-.046, -.017], [-.046, .017], [.067, -.017], [.067, .017]])).reshape(-1, 2))
        capture = model.com[:2] + com_velocity[:2] * np.sqrt(model.com[2] / 9.81)
        captured = np.max(hull.equations[:, :2] @ capture + hull.equations[:, 2]) < -.009
        both_down = np.max(feet[:, 2]) < .017 and np.max(np.abs(feet_speed[:, 2])) < .26
        ready = .315 < distance < .50 and abs(center[1] - marker[1]) < .16
        ready &= abs(yaw) < .23 and speed < .23 and abs(v[2]) < .14 and captured
        if elapsed > 3.5 and ready and both_down and box[2] > .27:
            self.plant_time = t
            self.plant_feet = feet
            self.plant_feet[:, 2] = -.002
            self.plant_com = model.com.copy()
            self.plant_hands = np.array([x[0] for x in model.hand])
            self.plant_orientation = model.hand[0][1].copy()
            self.plant_arms = q[22:].copy()
            self.plant_torque = walking_torque.copy()
            diagnostic("plant", round(t, 3), "feet", self.plant_feet.round(3).tolist(),
                       "box", box.round(3), "speed", round(speed, 3))
        return walking_torque

    def place(self, state, posture, width):
        model = self.robot
        t = state[0]
        phase = t - self.plant_time
        box = state[79:82]
        dims = np.array(self.target["box_dimensions_m"])
        marker = np.array(self.target["center_m"])
        center = self.plant_feet.mean(axis=0)
        settle = smooth(phase / .70)
        lower = smooth((phase - .65) / 3.6)
        box_basis = Rotation.from_quat(state[[83, 84, 85, 82]]).as_matrix()
        bottom = box[2] - np.abs(box_basis[2, :]) @ (dims / 2)
        error = np.linalg.norm(box[:2] - marker[:2])
        if self.ground_hands is None and phase > 2.5 and bottom < .012 and error < self.target["radius_m"] - .025:
            self.ground_hands = np.array([hand[0] for hand in model.hand])
            self.ground_com = max(model.com[2], .405)
            self.landed_crouch = lower
            diagnostic("grounded", round(t, 3), "box", box.round(4))
        if self.ground_hands is not None:
            lower = self.landed_crouch
        opened = 0.0
        retreat = 0.0
        if self.release_time is not None:
            opened = smooth((t - self.release_time) / 1.05)
            retreat = smooth((t - self.release_time - 1.1) / 2.1)

        reference = Reference(self.plant_feet, self.plant_com)
        reference.com += (np.r_[center[:2] + [-.015, 0], .660] - self.plant_com) * np.array([1, 1, settle])
        reference.com += lower * np.array([.019, 0, -.248])
        reference.com[0] -= .007 * retreat
        reference.chest = pitch(.74 * lower - .16 * retreat)
        reference.hip = pitch(.72 * lower - .11 * retreat)
        reference.hip_weight = .75 + 2 * lower
        reference.arm_pose = self.plant_arms + lower * (self.pick_arms - self.plant_arms)

        posture[14] = .40 * lower - .08 * retreat

        feedback = np.clip(.7 * (marker[:2] - box[:2]), -.055, .055)
        preferred = np.tile(np.r_[marker[:2] + feedback, dims[2]/2 + .007], (2, 1))
        preferred[:, 0] -= .020
        preferred[:, 1] += SIGNS * (width - .016)
        reference.hands = self.plant_hands + lower * (preferred - self.plant_hands)
        start_pitch = Rotation.from_matrix(self.plant_orientation).as_euler("xyz")[1]
        reference.hand_rotation = pitch(start_pitch + lower * (.79 - start_pitch) - .36 * retreat)
        reference.hand_forces[:, 1] = SIGNS * 19
        reference.hand_forces[:, 2] = -4.9 * (1 - smooth((phase - 3.2) / 1.3))
        if self.ground_hands is not None:
            # The floor takes the load before the palms move away from the box.
            reference.com[2] = self.ground_com + .03 * retreat
            reference.hands = self.ground_hands.copy()
            reference.hands[:, 1] += SIGNS * .13 * opened
            reference.hands[:, 0] += (center[0] + .19 - self.ground_hands[:, 0]) * retreat
            reference.hands[:, 2] += (.385 - self.ground_hands[:, 2]) * retreat
            reference.hand_forces[:, 1] = SIGNS * 8 * (1 - opened)
            reference.hand_forces[:, 2] = 0
            reference.arm_pose = None

        stable = bottom < .009 and np.linalg.norm(self.box_velocity) < .055
        if self.release_time is None and self.ground_hands is not None and stable and error < self.target["radius_m"] - .025:
            if self.grounded_since is None:
                self.grounded_since = t
            if t - self.grounded_since > .28:
                self.release_time = t
                diagnostic("release", round(t, 3), "box", box.round(4), "bottom", round(bottom, 4))
        elif self.release_time is None:
            self.grounded_since = None

        if int(round(t * 500)) % 250 == 0:
            diagnostic(round(t, 2), "place", state[1:4].round(3), "com", model.com.round(3),
                       "palms", np.array([x[0] for x in model.hand]).round(3).tolist(),
                       "box", box.round(3), "ground", round(bottom, 3), "error", round(error, 3))
        box_at_rest = abs(bottom) < .010 and np.linalg.norm(self.box_velocity) < .020
        box_in_zone = error < self.target["radius_m"]
        ready_to_finish = self.release_time is not None and t - self.release_time > 3.7
        if not self.done and ready_to_finish and box_at_rest and box_in_zone:
            palm_gaps = [
                np.linalg.norm(np.maximum(np.abs(box_basis.T @ (hand[0] - box)) - dims / 2, 0))
                for hand in model.hand
            ]
            self.done = min(palm_gaps) > .025
            if self.done:
                diagnostic("final", round(t, 3), "box", box.round(4),
                           "offset", round(error, 4), "box speed", round(np.linalg.norm(self.box_velocity), 4),
                           "upright", round(float(box_basis[2, 2]), 4),
                           "palm gaps", np.round(palm_gaps, 3).tolist())
        torque = model.control(reference, posture)
        blend = smooth(phase / .026)
        return blend * torque + (1 - blend) * self.plant_torque


def main():
    controller = Carry()
    torque = np.zeros(29)
    for step, state in enumerate(states()):
        if step % 2 == 0:
            torque = controller.update(state)
        send(np.clip(torque, -LIMIT, LIMIT))
        if controller.done:
            break
        if state[0] >= 44.8:
            diagnostic("time limit reached before verifying placement and release")
            break


if __name__ == "__main__":
    main()
