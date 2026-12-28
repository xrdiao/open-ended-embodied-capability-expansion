"""Pick up the box with both palms, carry it to the marker, and place it."""
import json
from dataclasses import dataclass
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from controller import Kinematics, WholeBody, PALM, SOLE, angular_error, pitch_matrix, yaw_matrix
from g1 import states, send

GOAL = json.loads(Path(__file__).with_name("target.json").read_text())
TARGET = np.array(GOAL["center_m"])
HALF_BOX = np.array(GOAL["box_dimensions_m"]) * .5
GROUND_BOX_Z = HALF_BOX[2]
HAND_Z_OFFSET = .078
OPEN_CLEARANCE = .077
GRIP_CLEARANCE = .020
WALK_Z = .627
STEP_TRANSFER = .56
STEP_SWING = .44
STEP_TIME = STEP_TRANSFER + STEP_SWING + .08
UPRIGHT_Z = .704
LOW_Z = .445
LOW_PITCH = .51
LOW_WAIST = .482
LOW_HAND_PITCH = .90
PICKUP_END = 7.9


@dataclass
class Pose:
    position: np.ndarray
    rotation: np.ndarray
    velocity: np.ndarray
    acceleration: np.ndarray
    support: bool = True
    load: float = .5


@dataclass
class Frame:
    feet: list
    com: np.ndarray
    com_vel: np.ndarray
    com_acc: np.ndarray
    height: float
    height_vel: float
    height_acc: float
    pitch: float
    rest: np.ndarray
    hands: list | None
    grip: float
    carry_load: float
    stage: str
    roll: float = 0.


def smooth(t, start, end):
    duration = end - start
    u = np.clip((t - start) / duration, 0., 1.)
    p = u**3 * (10. + u * (-15. + 6. * u))
    v = 30. * u**2 * (1. - u)**2 / duration
    a = 60. * u * (1. - u) * (1. - 2. * u) / duration**2
    return np.array([p, v, a])


def blend(A, B, ramp):
    return A + (B - A) * ramp[0]


def trajectory(A, B, ramp):
    return blend(A, B, ramp), (B - A) * ramp[1], (B - A) * ramp[2]


class MoveBox:
    def __init__(self, robot, state):
        self.robot = robot
        self.initial_feet = np.array([robot.point(i, SOLE)[0] for i in robot.foot_ids])
        self.initial_feet[:, 2] = -.001
        self.feet_yaw = np.array([np.arctan2(robot.data.xmat[i, 3], robot.data.xmat[i, 0])
                                  for i in robot.foot_ids])
        self.start_center = np.mean(self.initial_feet[:, :2], axis=0)
        self.initial_box = state[79:82].copy()
        start_rotation = Rotation.from_quat(state[82:86], scalar_first=True).as_matrix()
        self.initial_box_yaw = np.arctan2(start_rotation[1, 0], start_rotation[0, 0])
        self.initial_palms = [robot.point(i, PALM[j]) for j, i in enumerate(robot.hand_ids)]
        self.initial_rest = state[8:37].copy()
        self.low_com = self.start_center + np.array([.049, .30 * self.initial_box[1]])
        self.end_x = TARGET[0] - .424
        self.walk_segments, self.final_feet, self.walk_end = self.make_walk()
        self.make_com_reference()
        self.prev_box = self.initial_box.copy()
        self.prev_box_quat = state[82:86].copy()
        self.box_vel = np.zeros(3)
        self.box_angular_speed = 0.
        self.box_yaw = self.initial_box_yaw
        self.floor_gap = 0.
        self.box_upright = 1. 
        self.ground_time = None
        self.release_palms = None
        self.max_box_height = self.initial_box[2]
        self.steady = 0.
        self.release_time = None
        self.done = False
        self.stage = None

    def make_walk(self):
        feet = self.initial_feet.copy()
        start_x = self.start_center[0]
        targets = np.linspace(start_x, self.end_x, 13)[1:].tolist() + [self.end_x]
        last_zmp = self.start_center.copy()
        segments = []
        t = PICKUP_END
        for idx, x in enumerate(targets):
            swing = idx % 2
            stance = 1 - swing
            goal = np.array([x, (.105 if swing == 0 else -.105) + TARGET[1], -.001])
            stance_zmp = feet[stance, :2].copy() + np.array([.006, 0.])
            segments.append((t, last_zmp, stance_zmp, feet.copy(), swing, goal))
            feet[swing] = goal
            last_zmp = stance_zmp
            t += STEP_TIME
        return segments, feet, t

    def make_com_reference(self):
        dt = .002
        self.reference_start = PICKUP_END - 1.2
        timeline = np.arange(self.reference_start, self.walk_end + 3., dt)
        zmp = np.repeat(self.start_center[None, :], len(timeline), axis=0)
        for start, previous, stance, _, _, _ in self.walk_segments:
            u = np.clip((timeline - start) / STEP_TRANSFER, 0., 1.)
            w = u**3 * (10. + u * (-15. + 6. * u))
            zmp += w[:, None] * (stance - previous)
        end_center = np.mean(self.final_feet[:, :2], axis=0) + [.011, 0.]
        change = end_center - self.walk_segments[-1][2]
        u = np.clip((timeline - self.walk_end) / .58, 0., 1.)
        zmp += (u**3 * (10. + u * (-15. + 6. * u)))[:, None] * change
        omega = np.sqrt(9.8 / (WALK_Z - .06))
        decay = np.exp(-omega * dt)
        future, past = np.empty_like(zmp), np.empty_like(zmp)
        future[-1] = zmp[-1]
        past[0] = zmp[0]
        for i in range(1, len(zmp)):
            past[i] = decay * past[i-1] + (1. - decay) * zmp[i-1]
        for i in range(len(zmp)-2, -1, -1):
            future[i] = decay * future[i+1] + (1. - decay) * zmp[i]
        self.com_track = .5 * (future + past)
        self.com_velocity = .5 * omega * (future - past)
        self.com_acceleration = omega**2 * (self.com_track - zmp)
        self.zmp = zmp

    def balance_reference(self, t):
        i = int(np.clip(round((t - self.reference_start) / .002), 0, len(self.zmp)-1))
        return self.com_track[i], self.com_velocity[i], self.com_acceleration[i], self.zmp[i]

    def stationary_feet(self, positions, yaw, com):
        span = positions[0, 1] - positions[1, 1]
        left_load = np.clip((com[1] - positions[1, 1]) / span, .01, .99)
        return [Pose(pos, yaw_matrix(angle), np.zeros(3), np.zeros(3),
                     load=(left_load if i == 0 else 1. - left_load))
                for i, (pos, angle) in enumerate(zip(positions, yaw))]

    def walk(self, t):
        idx = min(len(self.walk_segments) - 1, int((t - PICKUP_END) / STEP_TIME))
        start, _, _, positions, swing, landing = self.walk_segments[idx]
        com, cv, ca, zmp = self.balance_reference(t)
        yaw = self.feet_yaw.copy() if idx < 2 else np.zeros(2)
        if idx == 1:
            yaw[0] = 0.
        feet = self.stationary_feet(positions, yaw, zmp)
        lift = start + STEP_TRANSFER
        land = lift + STEP_SWING
        if t >= lift:
            ramp = smooth(t, lift, land)
            pos, vel, acc = trajectory(positions[swing], landing, ramp)
            u = np.clip((t - lift) / (land - lift), 0., 1.)
            # A twice-differentiable lift with zero speed at both contacts.
            bump = 64. * .054 * u**3 * (1. - u)**3
            bump_v = 192. * .054 * u**2 * (1. - u)**2 * (1. - 2. * u) / (land - lift)
            bump_a = (384. * .054 * u * (1. - u) *
                      ((1. - 2. * u)**2 - u * (1. - u)) / (land - lift)**2)
            pos[2] += bump
            vel[2] += bump_v
            acc[2] += bump_a
            feet[swing] = Pose(pos, yaw_matrix(yaw[swing] * (1. - ramp[0])),
                               vel, acc, support=t >= land)
        return feet, com, cv, ca, zmp

    def hands(self, center, cv, ca, yaw, pitch, gap):
        rotation = yaw_matrix(yaw) @ pitch_matrix(pitch)
        return [Pose(center + yaw_matrix(yaw) @ [0., sign * (HALF_BOX[1] + gap), HAND_Z_OFFSET],
                     rotation, cv.copy(), ca.copy()) for sign in (1., -1.)]

    def frame(self, state):
        t = state[0]
        self.box_vel = .93 * self.box_vel + .07 * (state[79:82] - self.prev_box) / .002
        self.prev_box[:] = state[79:82]
        box_quat = state[82:86]
        quaternion_dot = abs(np.dot(self.prev_box_quat, box_quat))
        angular_speed = 2. * np.arccos(min(1., quaternion_dot)) / .002
        self.box_angular_speed = .93 * self.box_angular_speed + .07 * angular_speed
        self.prev_box_quat[:] = box_quat
        box_rotation = Rotation.from_quat(box_quat, scalar_first=True).as_matrix()
        self.floor_gap = state[81] - np.abs(box_rotation[2]) @ HALF_BOX
        self.box_upright = box_rotation[2, 2]
        self.box_yaw = np.arctan2(box_rotation[1, 0], box_rotation[0, 0])
        self.max_box_height = max(self.max_box_height, state[81])
        initial = self.start_center
        height = UPRIGHT_Z
        hv = ha = roll = pitch = waist = grip = carry_load = 0.
        com = initial.copy()
        cv = np.zeros(2)
        ca = np.zeros(2)
        hands = None
        rest = self.initial_rest.copy()
        rest[:12] = [-.35, .13, 0, .71, -.36, -.12, -.35, -.13, 0, .71, -.36, .12]
        feet = self.stationary_feet(self.initial_feet, self.feet_yaw, com)
        carry = np.array([initial[0] + .335, initial[1], .520])
        if t < 1.10:
            stage = "settle"
            height, hv, ha = trajectory(.752, UPRIGHT_Z, smooth(t, .075, .80))
        elif t < 4.00:
            stage = "reach"
            move = smooth(t, 1.10, 3.88)
            height, hv, ha = trajectory(UPRIGHT_Z, LOW_Z, move)
            com, cv, ca = trajectory(initial, self.low_com, move)
            pitch = LOW_PITCH * move[0]
            waist = LOW_WAIST * move[0]
            targets = self.hands(self.initial_box, np.zeros(3), np.zeros(3),
                                 self.initial_box_yaw, LOW_HAND_PITCH, OPEN_CLEARANCE)
            hands = []
            for (p0, r0), goal in zip(self.initial_palms, targets):
                pos, vel, acc = trajectory(p0, goal.position, move)
                # Bring the hands around the sides of the box before closing them.
                rot = Rotation.from_rotvec(
                    Rotation.from_matrix(goal.rotation @ r0.T).as_rotvec() * move[0]
                ).as_matrix() @ r0
                hands.append(Pose(pos, rot, vel, acc))
        elif t < 4.95:
            stage = "clamp"
            height = LOW_Z
            com = self.low_com.copy()
            pitch, waist = LOW_PITCH, LOW_WAIST
            close = smooth(t, 4.00, 4.69)[0]
            grip = smooth(t, 4.21, 4.87)[0]
            gap = blend(OPEN_CLEARANCE, GRIP_CLEARANCE, np.array([close]))
            hands = self.hands(self.initial_box, np.zeros(3), np.zeros(3),
                               self.initial_box_yaw, LOW_HAND_PITCH, gap)
        elif t < PICKUP_END:
            stage = "lift"
            rise = smooth(t, 4.95, 7.60)
            height, hv, ha = trajectory(LOW_Z, WALK_Z, rise)
            com, cv, ca = trajectory(self.low_com, initial, rise)
            if t > self.reference_start:
                walking_com, walking_cv, walking_ca, _ = self.balance_reference(t)
                com = com + walking_com - initial
                cv = cv + walking_cv
                ca = ca + walking_ca
            pitch = blend(LOW_PITCH, .10, rise)
            waist = blend(LOW_WAIST, .11, rise)
            center, speed, accel = trajectory(self.initial_box, carry, rise)
            yaw = blend(self.initial_box_yaw, 0., rise)
            hand_pitch = blend(LOW_HAND_PITCH, .25, rise)
            hands = self.hands(center, speed, accel, yaw, hand_pitch, GRIP_CLEARANCE)
            grip = 1.
            carry_load = smooth(t, 4.95, 5.70)[0]
        elif t < self.walk_end:
            stage = "carry"
            feet, com, cv, ca, zmp = self.walk(t)
            roll = -.55 * (zmp[1] + com[1])
            height, pitch, waist = WALK_Z, .10, .11
            center = np.r_[com[0] + .335, .47 * com[1] + .53 * TARGET[1], carry[2]]
            hands = self.hands(center, np.r_[cv[0], .47*cv[1], 0.],
                               np.r_[ca[0], .47*ca[1], 0.], 0., .25, GRIP_CLEARANCE)
            grip = carry_load = 1.
        else:
            end = self.walk_end
            final_center = np.mean(self.final_feet[:, :2], axis=0)
            centered_com = final_center + [.011, 0.]
            place_com = final_center + [.050, 0.]
            target_center = np.array([TARGET[0], TARGET[1], GROUND_BOX_Z - .008])
            if t < end + 1.40:
                stage = "stop"
                com, cv, ca, _ = self.balance_reference(t)
                height, pitch, waist = WALK_Z, .10, .11
                center = np.r_[com[0] + .335, .47*com[1] + .53*TARGET[1], carry[2]]
                hands = self.hands(center, np.r_[cv[0], .47*cv[1], 0.],
                                   np.r_[ca[0], .47*ca[1], 0.], 0., .25, GRIP_CLEARANCE)
                grip = carry_load = 1.
            elif self.release_time is None:
                stage = "lower"
                lower = smooth(t, end + 1.40, end + 4.65)
                com, cv, ca = trajectory(centered_com, place_com, lower)
                height, hv, ha = trajectory(WALK_Z, LOW_Z, lower)
                pitch, waist = blend(.10, LOW_PITCH, lower), blend(.11, LOW_WAIST, lower)
                center_from = np.r_[centered_com[0] + .335, TARGET[1], carry[2]]
                center, speed, accel = trajectory(center_from, target_center, lower)
                hands = self.hands(center, speed, accel, 0.,
                                   blend(.25, LOW_HAND_PITCH, lower), GRIP_CLEARANCE)
                grip = 1.
                carry_load = 1. - smooth(t, end + 4.1, end + 4.8)[0]
                near_marker = np.linalg.norm(state[79:81] - TARGET[:2]) < GOAL["radius_m"]
                on_floor = abs(self.floor_gap) < .006
                if t > end + 3.8 and on_floor and near_marker and self.ground_time is None:
                    self.ground_time = t
                if self.ground_time is not None:
                    # Let the floor take the weight while the palms still flank the box.
                    grip = blend(1., .37, smooth(t, self.ground_time + .28, self.ground_time + 1.3))
                at_rest = (near_marker and on_floor and self.box_upright > .995
                           and abs(state[81] - GROUND_BOX_Z) < .011
                           and np.linalg.norm(self.box_vel) < .022
                           and self.box_angular_speed < .10)
                if t > end + 4.35 and at_rest and self.max_box_height > .30:
                    self.steady += .002
                else:
                    self.steady = 0.
                if self.steady > .38:
                    self.release_time = t
                    self.release_palms = [self.robot.point(body, PALM[i])
                                          for i, body in enumerate(self.robot.hand_ids)]
                    self.release_yaw = self.box_yaw
                    self.release_grip = grip
            else:
                elapsed = t - self.release_time
                stage = "release" if elapsed < 1.0 else "recover"
                opening = smooth(elapsed, 0., .88)
                recovery = smooth(elapsed, 1.0, 3.45)
                com, cv, ca = trajectory(place_com, final_center, recovery)
                height, hv, ha = trajectory(LOW_Z, UPRIGHT_Z, recovery)
                pitch = blend(LOW_PITCH, 0., recovery)
                waist = blend(LOW_WAIST, 0., recovery)
                hand_side = yaw_matrix(self.release_yaw)[:, 1]
                hands = []
                for i, (position, rotation) in enumerate(self.release_palms):
                    sign = 1. if i == 0 else -1.
                    open_position = position + sign * .118 * hand_side
                    retreat = np.array([final_center[0] + .21, TARGET[1] + sign*.265, .64])
                    if elapsed < 1.0:
                        p, v, a = trajectory(position, open_position, opening)
                    else:
                        p, v, a = trajectory(open_position, retreat, recovery)
                    final_rotation = pitch_matrix(.48)
                    r = Rotation.from_rotvec(
                        angular_error(final_rotation, rotation) * recovery[0]
                    ).as_matrix() @ rotation
                    hands.append(Pose(p, r, v, a))
                grip = self.release_grip * (1. - smooth(elapsed, 0., .51)[0])
                clear = all(self.robot.point(body, PALM[i])[0][2] > state[81] + .25
                            for i, body in enumerate(self.robot.hand_ids))
                self.done = (elapsed > 4.15 and clear and abs(self.floor_gap) < .006
                             and np.linalg.norm(self.box_vel) < .012
                             and np.linalg.norm(state[79:81] - TARGET[:2]) < GOAL["radius_m"])
            feet = self.stationary_feet(self.final_feet, np.zeros(2), com)

        rest[14] = waist
        if hands is not None:
            weight = np.clip((UPRIGHT_Z - height) / (UPRIGHT_Z - LOW_Z), 0., 1.)
            rest[15:22] = blend(np.array([-.83, .34, .25, 1.35, 0., -.37, -.12]),
                                np.array([-1.48, .44, .36, 1.34, .04, .08, -.18]),
                                np.array([weight]))
            rest[22:29] = rest[15:22] * [1, -1, -1, 1, -1, 1, -1]
        return Frame(feet, com, cv, ca, height, hv, ha, pitch, rest, hands,
                     grip, carry_load, stage, roll)


def main():
    robot = Kinematics()
    motion = control = None
    for state in states():
        robot.set_state(state)
        if motion is None:
            motion = MoveBox(robot, state)
            control = WholeBody(robot, state)
        frame = motion.frame(state)
        torque = control.torques(frame, state)
        send(torque)
        if motion.stage != frame.stage:
            motion.stage = frame.stage
            print(f"{state[0]:.2f} {frame.stage} box={state[79:82].round(4)} "
                  f"floor_gap={motion.floor_gap:.4f} upright={motion.box_upright:.4f}",
                  file=sys.stderr)
        if motion.done:
            dist = np.linalg.norm(state[79:81] - TARGET[:2])
            print(f"{state[0]:.2f} finished box={state[79:82].round(4)} "
                  f"target_error={dist:.4f} max_box_z={motion.max_box_height:.4f} "
                  f"upright={motion.box_upright:.4f} both_palms_clear=yes",
                  file=sys.stderr)
            return


if __name__ == "__main__":
    main()
