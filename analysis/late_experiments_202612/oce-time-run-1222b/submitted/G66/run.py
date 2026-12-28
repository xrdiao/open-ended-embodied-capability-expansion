"""Torque controller for the G1 ground-to-ground box transport task."""
import json
import sys
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.linalg import solve
from scipy.spatial.transform import Rotation

from g1 import send, states
from locomotion import Locomotion


ROOT = Path(__file__).resolve().parent
DT = 0.002
NV = 35
MOTOR_LIMIT = np.array(
    [88, 139, 88, 139, 50, 50] * 2 + [88, 50, 50] + [25, 25, 25, 25, 25, 5, 5] * 2
)
STARTUP_KP = np.array(
    [110, 130, 120, 150, 45, 45] * 2 + [95, 100, 90] + [45, 45, 35, 45, 20, 20, 20] * 2
)
STARTUP_KD = np.array(
    [6, 7, 6, 7, 4, 4] * 2 + [5, 5, 5] + [3, 3, 2, 3, 1, 1, 1] * 2
)
IDENTITY = np.eye(NV)
SOLE_POINT = np.array([0.035, 0.0, -0.035])
PALM_POINT = np.array([0.120, 0.0, 0.0])


def ramp(t, start, end):
    u = np.clip((t - start) / (end - start), 0.0, 1.0)
    return u ** 3 * (10 + u * (-15 + 6 * u))


def rot_y(pitch):
    c, s = np.cos(pitch), np.sin(pitch)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rotation_error(goal, current):
    return Rotation.from_matrix(goal @ current.T).as_rotvec()


def read_rotation(wxyz):
    return Rotation.from_quat(wxyz[[1, 2, 3, 0]]).as_matrix()


class Robot:
    def __init__(self):
        self.model = mj.MjModel.from_xml_path(str(ROOT / "g1_dynamics.xml"))
        self.data = mj.MjData(self.model)
        self.pelvis = self.model.body("pelvis").id
        self.torso = self.model.body("torso_link").id
        self.feet = [self.model.body(side + "_ankle_roll_link").id
                     for side in ("left", "right")]
        self.hands = [self.model.body(side + "_wrist_yaw_link").id
                      for side in ("left", "right")]
        self.inertia = np.empty((NV, NV))
        self.bounds = self.model.jnt_range[1:].copy()

    def update(self, state):
        self.data.qpos[:] = state[1:37]
        self.data.qvel[:] = state[37:72]
        mj.mj_forward(self.model, self.data)
        mj.mj_fullM(self.model, self.inertia, self.data.qM)

    def frame(self, body, local_point=None):
        rotation = self.data.xmat[body].reshape(3, 3)
        position = self.data.xpos[body].copy()
        if local_point is not None:
            position += rotation @ local_point
        jac = np.zeros((6, NV))
        jac_dot = np.zeros_like(jac)
        mj.mj_jac(self.model, self.data, jac[:3], jac[3:], position, body)
        mj.mj_jacDot(self.model, self.data, jac_dot[:3], jac_dot[3:], position, body)
        return position, rotation, jac, jac_dot @ self.data.qvel


class Controller:
    def __init__(self, initial):
        self.robot = Robot()
        self.robot.update(initial)
        self.nominal = initial[8:37].copy()
        self.foot_origins = np.array([self.robot.frame(i, SOLE_POINT)[0]
                                     for i in self.robot.feet])
        self.foot_origins[:, 2] = 0
        self.hand_origins = np.array([self.robot.frame(i, PALM_POINT)[0]
                                      for i in self.robot.hands])
        self.initial_box = initial[79:82].copy()
        self.last_box = self.initial_box.copy()
        self.box_velocity = np.zeros(3)
        self.box_height = self.initial_box[2]
        target = json.loads((ROOT / "target.json").read_text())
        self.half_dimensions = np.array(target["box_dimensions_m"]) / 2
        self.half_width = self.half_dimensions[1]
        self.mark = np.array(target["center_m"][:2])
        self.mark_radius = target["radius_m"]
        self.robot_xy = self.foot_origins.mean(axis=0)[:2]
        self.prev_com_jac = None
        self.last_tau = np.zeros(29)
        self.diag = {}
        self.locomotion = Locomotion()
        self.motion_start = 8.70
        self.carry_nominal = None
        self.carry_offset = None
        self.goal_base = None
        self.nav_command = np.zeros(3)
        self.arrival = None
        self.placement_start = None
        self.release_time = None
        self.still_time = 0.
        self.ground_time = None
        self.final_still = 0.
        self.finished = False
        self.last_heading = 0.
        self.max_box_z = self.initial_box[2]

    def control(self, state):
        time = state[0]
        self.robot.update(state)
        model, data = self.robot.model, self.robot.data
        velocity = data.qvel
        box = state[79:82]
        self.box_velocity += .04 * ((box - self.last_box) / DT - self.box_velocity)
        self.last_box = box.copy()
        feet = [self.robot.frame(i, SOLE_POINT) for i in self.robot.feet]
        hands = [self.robot.frame(i, PALM_POINT) for i in self.robot.hands]
        torso = self.robot.frame(self.robot.torso)
        pelvis = self.robot.frame(self.robot.pelvis)

        # Move the hands around the sides of the box before closing the grip.
        down = ramp(time, 1.20, 4.10)
        lift = ramp(time, 5.55, 8.15)
        close = ramp(time, 4.25, 5.45)
        reach = ramp(time, .85, 2.0)
        lower_start = self.placement_start + .75 if self.placement_start is not None else 100.
        lower = ramp(time, lower_start, lower_start + 3.10)
        open_hands = 0.
        retreated = 0.
        if self.release_time is not None:
            open_hands = ramp(time, self.release_time, self.release_time + 1.10)
            retreated = ramp(time, self.release_time + 1.15, self.release_time + 3.70)
        close *= 1 - open_hands
        crouch = down - lift + lower - retreated

        foot_goals = self.foot_origins
        balance_goal = self.robot_xy + np.array([.002, 0.])
        pelvis_height = .734 - .315 * crouch
        pelvis_pitch = .48 * crouch
        torso_pitch = .96 * crouch
        desired_center = self.initial_box.copy()
        desired_center[2] += (lift - lower) * (.67 - self.box_height)
        desired_center[2] -= .032 * lower
        box_rotation = read_rotation(state[82:86])
        yaw = np.clip(np.arctan2(box_rotation[1, 0], box_rotation[0, 0]), -.45, .45)
        cy, sy = np.cos(yaw), np.sin(yaw)
        box_yaw = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
        bottom = box[2] - np.abs(box_rotation[2]) @ self.half_dimensions
        box_pitch = np.arcsin(np.clip(-box_rotation[2, 0], -1., 1.))
        box_tilt = np.arccos(np.clip(box_rotation[2, 2], -1., 1.))
        self.max_box_z = max(self.max_box_z, box[2])
        unloaded = 0.

        rl_blend = ramp(time, self.motion_start - .43, self.motion_start + .22)
        nav_torque = None
        if time >= self.motion_start - .62:
            nav_torque = self.carry_walk(state, pelvis, hands)
        if self.placement_start is not None:
            rl_blend *= 1 - ramp(time, self.placement_start, self.placement_start + .65)
            desired_center[:2] = self.place_center[:2] * (1 - lower) + self.mark * lower
            contact = bottom < .007 and np.linalg.norm(self.box_velocity) < .05
            if self.ground_time is None and time > lower_start + 2.15 and contact:
                self.ground_time = time
                print(f"{time:.2f} ground box={box.round(4)} "
                      f"pitch={np.degrees(box_pitch):.2f}", file=sys.stderr, flush=True)
            if self.ground_time is not None:
                # Ease the squeeze so the bottom can settle flat while the hands
                # remain alongside the box.
                unloaded = ramp(time, self.ground_time + .1, self.ground_time + 1.35)
            in_mark = np.linalg.norm(box[:2] - self.mark) <= self.mark_radius
            level = contact and box_tilt < np.deg2rad(4.5)
            if self.release_time is None and self.ground_time is not None:
                settled = level and in_mark
                self.still_time = self.still_time + DT if settled else 0.
                if self.still_time >= .42:
                    self.release_time = time
                    print(f"{time:.2f} release box={box.round(4)} bottom={bottom:.4f} "
                          f"tilt={np.degrees(box_tilt):.2f}", file=sys.stderr, flush=True)
            if self.release_time is not None and time >= self.release_time + 3.85:
                palms_in_box_frame = np.array([hand[0] - box for hand in hands]) @ box_rotation
                separation = np.maximum(np.abs(palms_in_box_frame) - self.half_dimensions, 0.)
                hands_clear = np.all(np.linalg.norm(separation, axis=1) > .10)
                settled = (level and in_mark and hands_clear
                           and np.linalg.norm(self.box_velocity) < .015)
                self.final_still = self.final_still + DT if settled else 0.
                self.finished = self.final_still > 1.2
        closing_force = 19.0 * close * (1 - .94 * unloaded)
        box_reaction = np.zeros(NV)

        matrices = []
        values = []

        def task(jac, target, weight):
            matrices.append(jac * np.asarray(weight)[..., None])
            values.append(target * weight)

        for i, (position, rotation, jac, bias) in enumerate(feet):
            linear = 275 * (foot_goals[i] - position) - 30 * (jac[:3] @ velocity)
            angular = 140 * rotation_error(np.eye(3), rotation) - 23 * (jac[3:] @ velocity)
            task(jac, np.r_[linear, angular] - bias, 5.0)

        com_jac = np.zeros((3, NV))
        mj.mj_jacSubtreeCom(model, data, com_jac, self.robot.pelvis)
        com = data.subtree_com[self.robot.pelvis]
        com_bias = np.zeros(3)
        if self.prev_com_jac is not None:
            com_bias = (com_jac - self.prev_com_jac) @ velocity / DT
        self.prev_com_jac = com_jac
        com_velocity = com_jac @ velocity
        com_acc = 65 * (balance_goal - com[:2]) - 16 * com_velocity[:2]
        task(com_jac[:2], np.clip(com_acc, -5., 5.) - com_bias[:2], 4.5)
        task(pelvis[2][2:3],
             np.array([105 * (pelvis_height - state[3]) - 21 * velocity[2] - pelvis[3][2]]),
             2.3)
        task(pelvis[2][3:],
             90 * rotation_error(rot_y(pelvis_pitch), pelvis[1])
             - 18 * (pelvis[2][3:] @ velocity) - pelvis[3][3:], 1.7)
        task(torso[2][3:],
             100 * rotation_error(rot_y(torso_pitch), torso[1])
             - 18 * (torso[2][3:] @ velocity) - torso[3][3:], 2.1)

        for i, (position, rotation, jac, bias) in enumerate(hands):
            side = 1 if i == 0 else -1
            grasp = desired_center + box_yaw @ np.array(
                [-.012 - .13 * (1 - down + retreated),
                 side * (self.half_width + .155 - .144 * close + .023 * unloaded * close),
                 .045 + .435 * (1 - down + retreated)])
            grasp[1] += .63 * (box[1] - desired_center[1])
            grasp[0] += .65 * (1 - lift) * np.clip(box[0] - self.initial_box[0], -.1, .1)
            target = (1 - reach) * self.hand_origins[i] + reach * grasp
            pitch = .66 * crouch * (1 - .58 * lower) + .44 * (1 - down)
            pitch -= .70 * lower * box_pitch
            desired_rotation = box_yaw @ rot_y(pitch)
            linear = 155 * (target - position) - 24 * (jac[:3] @ velocity)
            angular = 100 * rotation_error(desired_rotation, rotation) - 19 * (jac[3:] @ velocity)
            task(jac[:3], np.clip(linear, -52, 52) - bias[:3], 2.8 * reach)
            task(jac[3:], np.clip(angular, -70, 70) - bias[3:], (.32 + .26 * close) * reach)
            if closing_force:
                outward = side * closing_force * box_yaw[:, 1]
                outward[2] -= 4.9 * lift * (1 - lower) * close
                box_reaction += jac[:3].T @ outward

        angles = data.qpos[7:]
        joint_velocity = velocity[6:]
        posture = self.nominal.copy()
        posture[1] = .14
        posture[7] = -.14
        posture[15:] = np.r_[[-.35, .23, 0, .75, 0, -.2, 0],
                              [-.35, -.23, 0, .75, 0, -.2, 0]]
        rest = 19 * (posture - angles) - 4.8 * joint_velocity
        joint_min, joint_max = self.robot.bounds.T
        rest += 500 * (np.maximum(joint_min + .07 - angles, 0)
                       + np.minimum(joint_max - .07 - angles, 0))
        weights = np.r_[np.full(12, .23), np.full(3, .28),
                        np.full(14, .55 - .39 * reach)]
        task(IDENTITY[6:], rest, weights)

        A = np.vstack(matrices)
        b = np.concatenate(values)
        qacc = solve(A.T @ A + .055 * IDENTITY, A.T @ b, assume_a="pos")
        generalized = self.robot.inertia @ qacc + data.qfrc_bias - data.qfrc_passive
        generalized -= box_reaction

        # Resolve the two support wrenches from the floating-base equations.
        # Start from equal vertical loads and penalize large ankle moments.
        contact = np.vstack([foot[2] for foot in feet])
        mapping = contact[:, :6].T
        wrench = np.zeros(12)
        wrench[2::6] = generalized[2] / 2
        scales = np.tile([1, 1, 2, .15, .19, .12], 2)
        momentum = mapping * scales
        wrench += scales * (momentum.T @ solve(
            momentum @ momentum.T, generalized[:6] - mapping @ wrench, assume_a="pos"))
        tau = generalized[6:] - contact[:, 6:].T @ wrench
        self.diag = {"hands": np.array([hand[0] for hand in hands])}
        startup = STARTUP_KP * (self.nominal - angles) - STARTUP_KD * joint_velocity
        blend = ramp(time, .21, .70)
        tau = (1 - blend) * startup + blend * tau
        if nav_torque is not None:
            tau = (1 - rl_blend) * tau + rl_blend * nav_torque
        tau = np.clip(tau, self.last_tau - 5, self.last_tau + 5)
        self.last_tau = np.clip(tau, -MOTOR_LIMIT, MOTOR_LIMIT)
        return self.last_tau

    def carry_walk(self, state, pelvis, hands):
        """Use the velocity policy for the legs and compliant palm forces for the arms."""
        time = state[0]
        box = state[79:82]
        robot = self.robot
        heading = np.arctan2(pelvis[1][1, 0], pelvis[1][0, 0])
        cy, sy = np.cos(heading), np.sin(heading)
        yaw = np.array([[cy, -sy, 0.], [sy, cy, 0.], [0., 0., 1.]])
        if self.carry_nominal is None:
            self.carry_nominal = np.array([yaw.T @ (hand[0] - state[1:4])
                                           for hand in hands])
            self.carry_offset = yaw.T @ (box - state[1:4])
            self.carry_height = box[2]
            self.goal_base = self.mark - self.carry_offset[:2]
            self.carry_joints = state[23:37].copy()
            self.last_heading = heading

        nav_start = self.motion_start + .72
        if time >= nav_start and self.arrival is None:
            error = yaw.T @ np.r_[self.goal_base - state[1:3], 0.]
            forward = np.clip(1.7 * error[0], -.23, .39)
            lateral = np.clip(1.2 * error[1], -.13, .13)
            turn = np.clip(-1.65 * heading, -.32, .32)
            if (np.linalg.norm(error[:2]) < .045 and np.linalg.norm(state[37:39]) < .18
                    and abs(heading) < .13) or time >= nav_start + 15:
                self.arrival = time
                print(f"{time:.2f} arrival base={state[1:4].round(4)} box={box.round(4)}",
                      file=sys.stderr, flush=True)
            else:
                self.nav_command += .012 * (np.array([forward, lateral, turn]) - self.nav_command)
        if self.arrival is not None:
            self.nav_command *= .976
            if time > self.arrival + 1.1 and self.placement_start is None:
                self.placement_start = time
                local_feet = [self.robot.frame(idx, SOLE_POINT)[0] for idx in self.robot.feet]
                self.foot_origins = np.array(local_feet)
                self.foot_origins[:, 2] = 0.
                self.robot_xy = self.foot_origins.mean(axis=0)[:2]
                self.place_center = box.copy()
                print(f"{time:.2f} standing base={state[1:4].round(4)} box={box.round(4)}",
                      file=sys.stderr, flush=True)

        tau = np.zeros(29)
        tau[:15] = self.locomotion.torque(state, pelvis[1], self.nav_command)
        arm_bias = robot.data.qfrc_bias[21:35] - robot.data.qfrc_passive[21:35]
        tau[15:] = arm_bias - .55 * state[58:72]
        box_rotation = read_rotation(state[82:86])
        box_yaw = np.arctan2(box_rotation[1, 0], box_rotation[0, 0])
        relative_yaw = np.clip(box_yaw - heading, -.25, .25)
        forearm_yaw = heading + .52 * relative_yaw
        c, s = np.cos(forearm_yaw), np.sin(forearm_yaw)
        span = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
        expected_box = state[1:4] + yaw @ self.carry_offset
        expected_box[2] = self.carry_height
        error_box = np.clip(box - expected_box, -.09, .09)
        turn_rate = float(np.clip((heading - self.last_heading) / DT, -2., 2.))
        self.last_heading = heading
        for i, (pos, rotation, jac, _) in enumerate(hands):
            side = 1 if i == 0 else -1
            arm = slice(7 * i, 7 * (i + 1))
            p = state[1:4] + yaw @ self.carry_nominal[i]
            p[2] = self.carry_height + self.carry_nominal[i, 2] - self.carry_offset[2]
            p[:2] += .34 * error_box[:2]
            relative_vel = state[37:40].copy()
            relative_vel[2] = 0
            relative_vel += turn_rate * np.cross([0., 0., 1.], p - state[1:4])
            v = jac[:3] @ robot.data.qvel
            force = np.array([270., 230., 330.]) * (p - pos)
            force += np.array([12., 12., 13.]) * (relative_vel - v)
            force = np.clip(force, -38., 38.)
            force -= side * 22. * span[:, 1]
            force[2] += 4.9
            wrist_pitch = -.13 * np.clip(box_rotation[0, 2], -.3, .3)
            moment = 5.2 * rotation_error(span @ rot_y(wrist_pitch), rotation)
            moment -= .38 * (jac[3:] @ robot.data.qvel)
            arm_jac = jac[:, 21 + arm.start:21 + arm.stop]
            arm_torque = tau[15 + arm.start:15 + arm.stop]
            arm_torque += arm_jac.T @ np.r_[force, moment]
            arm_torque += 1.2 * (self.carry_joints[arm] - state[23:37][arm])
        return np.clip(tau, -MOTOR_LIMIT, MOTOR_LIMIT)


def main():
    controller = None
    for i, state in enumerate(states()):
        if controller is None:
            controller = Controller(state)
        tau = controller.control(state)
        if i % 750 == 0:
            print(f"{state[0]:.2f} base={state[1:4].round(3)} box={state[79:82].round(3)} "
                  f"hands={controller.diag['hands'].round(3).tolist()}",
                  file=sys.stderr, flush=True)
        if controller.finished or state[0] > 44.8 or state[3] < .15:
            box = state[79:82]
            rot = read_rotation(state[82:86])
            distance = np.linalg.norm(box[:2] - controller.mark)
            tilt = np.degrees(np.arccos(np.clip(rot[2, 2], -1., 1.)))
            print(f"final t={state[0]:.2f} box={box.round(5)} "
                  f"error={distance:.4f} tilt={tilt:.2f} "
                  f"peak_z={controller.max_box_z:.4f} stable={controller.finished}",
                  file=sys.stderr, flush=True)
            break
        send(tau)


if __name__ == "__main__":
    main()
