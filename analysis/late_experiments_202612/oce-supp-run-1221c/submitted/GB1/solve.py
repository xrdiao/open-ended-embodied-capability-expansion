"""Climb the reported G1 staircase using line-delimited device commands."""

import json
import math
import sys
from collections import deque

import numpy as np


DT = 0.02
GRAVITY = 9.81
BODY_MASS = 22.6
BODY_COM = np.array([0.0, 0.0, 0.16])
LEG_MASS = np.array([1.35, 1.35, 1.65, 1.68, 0.08, 0.62])
MASS = BODY_MASS + 2.0 * LEG_MASS.sum()
AXIS = (1, 0, 2, 1, 1, 0)
SWING_KP = np.array([44., 45., 20., 55., 10., 10.])
SWING_KD = np.array([1.35, 1.25, 0.55, 1.3, 0.22, 0.20])
JOINT_LOW = np.array([-2.0, -0.65, -0.7, 0.06, -0.80, -0.30])
JOINT_HIGH = np.array([1.0, 0.65, 0.7, 2.30, 0.53, 0.30])
FOOT_X = 0.035
HEIGHT = 0.715
SWING_TIME = 1.90
SHIFT_TIME = 1.55
HOLD_TIME = 1.18
LEG_JOINTS = ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")
ARM_JOINTS = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
              "wrist_roll", "wrist_pitch", "wrist_yaw")
MODEL_JOINTS = (
    tuple(f"{side}_{joint}_joint" for side in ("left", "right") for joint in LEG_JOINTS)
    + ("waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint")
    + tuple(f"{side}_{joint}_joint" for side in ("left", "right") for joint in ARM_JOINTS)
)


def axis_rotation(axis, angle):
    s, c = math.sin(angle), math.cos(angle)
    if axis == 0:
        return np.array([[1., 0., 0.], [0., c, -s], [0., s, c]])
    if axis == 1:
        return np.array([[c, 0., s], [0., 1., 0.], [-s, 0., c]])
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


HIP_TILT = axis_rotation(1, -0.17488)
KNEE_TILT = HIP_TILT.T


def cross(a, b):
    x, y, z = np.moveaxis(a, -1, 0)
    u, v, w = np.moveaxis(b, -1, 0)
    return np.stack((y*w-z*v, z*u-x*w, x*v-y*u), axis=-1)


def rotation(q):
    w, x, y, z = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
        [2*(y*x+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
        [2*(z*x-w*y), 2*(z*y+w*x), 1-2*(x*x+y*y)],
    ])


def angular_error(matrix):
    return 0.5 * np.array([matrix[2, 1] - matrix[1, 2],
                           matrix[0, 2] - matrix[2, 0],
                           matrix[1, 0] - matrix[0, 1]])


def smooth(u):
    u = max(0.0, min(u, 1.0))
    return u*u*u*(10 + u*(-15 + 6*u))


class Leg:
    def __init__(self, side):
        self.offsets = np.array([
            [0.0, side * 0.064452, -0.1027],
            [0.0, side * 0.052, -0.030465],
            [0.025001, 0.0, -0.12412],
            [-0.078273, side * 0.0021489, -0.17734],
            [0.0, 0.0, -0.30001],
            [0.0, 0.0, -0.017558],
        ])
        self.com_offsets = np.array([
            [0.002, side * 0.023, -0.019],
            [0.015, 0.0, -0.036],
            [-0.039, 0.0, -0.087],
            [0.005, 0.0, -0.120],
            [0.0, 0.0, -0.006],
            [0.031, 0.0, -0.015],
        ])
        self.sole = np.array([FOOT_X, 0.0, -0.035])
        self.ik = None

    def kinematics(self, angles, with_com=False):
        p = np.zeros(3)
        r = np.eye(3)
        points = np.empty((6, 3))
        axes = np.empty((6, 3))
        centers = np.empty((6, 3)) if with_com else None
        for i, axis in enumerate(AXIS):
            p = p + r @ self.offsets[i]
            if i == 1:
                r = r @ HIP_TILT
            if i == 3:
                r = r @ KNEE_TILT
            points[i] = p
            axes[i] = r[:, axis]
            r = r @ axis_rotation(axis, angles[i])
            if with_com:
                centers[i] = p + r @ self.com_offsets[i]
        foot = p + r @ self.sole
        return foot, r, points, axes, centers

    def inverse(self, endpoint, orientation, guess):
        angles = guess.copy() if self.ik is None else self.ik.copy()
        for _ in range(5):
            foot, r, points, axes, _ = self.kinematics(angles)
            error = np.r_[endpoint - foot, 0.30 * angular_error(orientation @ r.T)]
            if np.linalg.norm(error) < 0.00035:
                break
            jac = np.vstack((cross(axes, foot - points).T, 0.30 * axes.T))
            delta = jac.T @ np.linalg.solve(jac @ jac.T + 0.00008 * np.eye(6), error)
            angles = np.clip(angles + np.clip(delta, -0.24, 0.24), JOINT_LOW, JOINT_HIGH)
        self.ik = angles
        return angles


def checkpoints(terrain, start):
    # Leave room for the soles on both sides of a riser. Advance in shorter
    # steps within the tread and across the final platform.
    first_x = terrain[0][0]
    flat_end = first_x - 0.127
    count = max(1, math.ceil((flat_end - start) / .24))
    plan = [(start + (flat_end - start) * i / count, 0.0)
            for i in range(1, count + 1)]
    for (edge, height), (next_edge, _) in zip(terrain, terrain[1:]):
        if next_edge - edge < .32:
            plan.append(((edge + next_edge) / 2, height))
        else:
            plan.extend(((edge + .146, height), (next_edge - .127, height)))
    edge, height = terrain[-1]
    plan.append((edge + .146, height))
    finish = max(3.65, edge + 0.35)
    count = max(1, math.ceil((finish - plan[-1][0]) / .183))
    start = plan[-1][0]
    plan.extend((start + (finish - start) * i / count, height) for i in range(1, count + 1))
    return plan


class Controller:
    def __init__(self, state):
        self.legs = [Leg(1), Leg(-1)]
        joint_index = {name: index for index, name in enumerate(state["joints"])}
        self.joint_indices = np.array([joint_index[name] for name in MODEL_JOINTS])
        self.original_joints = np.asarray(state["q"][7:])[self.joint_indices]
        self.limits = np.array(state["bounds"])
        self.terrain = sorted(state["terrain"])
        pos = np.array(state["q"][:3])
        r = rotation(state["q"][3:7])
        self.feet = []
        for i, leg in enumerate(self.legs):
            angles = self.original_joints[6*i:6*i+6]
            sole, _, _, _, _ = leg.kinematics(angles)
            leg.sole[2] -= np.clip((pos + r @ sole)[2], -.010, .010)
            sole, _, _, _, _ = leg.kinematics(angles)
            contact = pos + r @ sole
            contact[2] = 0.0
            self.feet.append(contact)
        self.plan = checkpoints(self.terrain, sum(f[0] for f in self.feet) / 2)
        self.center_y = float(np.clip(sum(f[1] for f in self.feet) / 2, -.12, .12))
        self.by_checkpoint = 0
        self.swing_side = 0
        self.phase = "crouch"
        self.phase_time = float(state["t"])
        self.reference = pos.copy()
        self.move_from = pos.copy()
        self.move_to = pos.copy()
        self.move_to[2] = HEIGHT
        self.swing_from = None
        self.swing_start_rotation = None
        self.swing_start_height = None
        self.swing_duration = SWING_TIME
        self.shift_duration = SHIFT_TIME
        self.catch_up = False
        self.catch_up_rise = 0.0
        self.swing_to = None
        self.failure = None
        self.hold_started = None
        self.base_velocity = np.zeros(6)
        self.previous_com = None
        self.com_velocity = np.zeros(2)
        self.telemetry = deque(maxlen=9)

    def start_shift(self, t):
        self.phase = "shift"
        self.phase_time = t
        self.move_from = self.reference.copy()
        stance = self.feet[1 - self.swing_side]
        self.catch_up_rise = stance[2] - self.feet[self.swing_side][2]
        self.catch_up = self.catch_up_rise > .025
        self.shift_duration = 2.15 if self.catch_up else SHIFT_TIME
        self.swing_duration = 1.18 if self.catch_up else SWING_TIME
        self.move_to = stance.copy()
        self.move_to[1] += -0.004 if self.swing_side == 0 else 0.004
        self.move_to[2] += HEIGHT
        x, z = self.plan[self.by_checkpoint]
        self.swing_from = self.feet[self.swing_side].copy()
        self.swing_to = np.array([x, self.center_y + (0.090 if self.swing_side == 0 else -0.090), z])

    def timeline(self, t, com_position, com_speed, measured_feet, foot_rotations, base_speed):
        if self.phase in ("shift", "swing"):
            self.move_to = self.feet[1 - self.swing_side].copy()
            lean = .009 if self.catch_up else .004
            self.move_to[1] += -lean if self.swing_side == 0 else lean
            self.move_to[2] += HEIGHT
            trailing_foot = self.feet[self.swing_side]
            # Keep the lower, trailing leg within reach until its toe lifts.
            if self.phase == "shift" and self.move_to[2] - HEIGHT > trailing_foot[2] + .021:
                spread = self.move_to[:2] - trailing_foot[:2]
                spread[1] = max(0.0, abs(spread[1]) - .065)
                reachable = trailing_foot[2] + .136 + math.sqrt(max(.44**2, .645**2 - spread @ spread))
                self.move_to[2] = max(self.move_to[2] - .139, min(self.move_to[2], reachable))
        # Require the predicted center of mass to settle over the support foot.
        center = com_position[:2] + 0.26 * com_speed
        elapsed = t - self.phase_time
        if self.phase == "crouch" and elapsed >= 1.1:
            self.reference = self.move_to.copy()
            self.start_shift(t)
        elif (self.phase == "shift" and elapsed >= self.shift_duration + 0.36 and
              abs(center[0] - self.move_to[0]) < .026 and
              abs(center[1] - self.move_to[1]) < .010 and
              abs(com_speed[1]) < .028 and abs(com_speed[0]) < .10 and (not self.catch_up or base_speed < .097)):
            self.swing_from = measured_feet[self.swing_side].copy()
            self.swing_start_height = self.move_to[2]
            self.swing_start_rotation = foot_rotations[self.swing_side]
            self.reference = self.move_to.copy()
            self.phase = "swing"
            self.phase_time = t
            self.legs[self.swing_side].ik = None
        elif self.phase == "swing" and elapsed >= (.69 if self.catch_up else .79) * self.swing_duration:
            measured = measured_feet[self.swing_side]
            landing_error = measured - self.swing_to
            low_x, high_x = -math.inf, math.inf
            for edge, _ in self.terrain:
                if edge <= self.swing_to[0]:
                    low_x = edge
                else:
                    high_x = edge
                    break
            # The first contact can be a corner of the sole. Check the
            # tread and use the measured landing point for load transfer.
            foot_rotation = foot_rotations[self.swing_side]
            sole_tilt = .085 * abs(foot_rotation[2, 0]) + .025 * abs(foot_rotation[2, 1])
            separated = (1 if self.swing_side == 0 else -1) * (measured[1] - measured_feet[1 - self.swing_side, 1])
            x_tolerance = .167 if self.catch_up and self.catch_up_rise <= .071 else .118
            landed = (low_x + .079 < measured[0] < high_x - .086
                      and abs(landing_error[0]) < x_tolerance and abs(landing_error[1]) < .095
                      and separated > .077 and landing_error[2] - sole_tilt < .003
                      and landing_error[2] < .020)
            if elapsed >= self.swing_duration + .65 and not landed:
                self.failure = "touchdown"
            if landed:
                self.feet[self.swing_side] = np.array([*measured[:2], self.swing_to[2]])
                self.swing_side = 1 - self.swing_side
                if self.swing_side == 0:
                    self.by_checkpoint += 1
                if self.by_checkpoint < len(self.plan):
                    self.start_shift(t)
                else:
                    self.phase = "center"
                    self.phase_time = t
                    self.move_from = self.reference.copy()
                    self.move_to = (self.feet[0] + self.feet[1]) * 0.5
                    self.move_to[2] += HEIGHT

        elapsed = t - self.phase_time
        if self.phase == "crouch":
            u = smooth(elapsed / 1.0)
        elif self.phase == "shift":
            u = smooth(elapsed / self.shift_duration)
        elif self.phase == "center":
            u = smooth(elapsed / SHIFT_TIME)
        else:
            u = 1.0
        self.reference = self.move_from + u * (self.move_to - self.move_from)

        if self.phase != "swing":
            return None
        fraction = elapsed / self.swing_duration
        direction = 1 if self.swing_side == 0 else -1
        if not self.catch_up:
            self.reference[1] += direction * .012 * smooth((fraction - .64) / .26)
        distance = self.swing_to[0] - self.feet[1 - self.swing_side][0]
        reach = np.clip((distance - .24) * .37, 0.0, .056)
        self.reference[0] += reach * smooth((fraction - .24) / .48)
        self.reference[2] = self.swing_start_height
        self.reference[2] -= .42 * reach * smooth((fraction - .18) / .43)
        travel = smooth((fraction - (.12 if self.catch_up else .23)) / (.56 if self.catch_up else .49))
        swing_goal = self.swing_from + travel * (self.swing_to - self.swing_from)
        crest = max(self.swing_from[2], self.swing_to[2]) + (.054 if self.catch_up else .076)
        if fraction < .25:
            swing_goal[2] = self.swing_from[2] + smooth(fraction / .25) * (crest - self.swing_from[2])
        else:
            lower = smooth((fraction - (.60 if self.catch_up else .70)) / (.31 if self.catch_up else .27))
            swing_goal[2] = crest + lower * (self.swing_to[2] - .009 - crest)
        return swing_goal

    def command(self, state, n):
        t = float(state["t"])
        q = np.array(state["q"])
        v = np.array(state["v"])
        p, r = q[:3], rotation(q[3:7])
        joint_positions = q[7:][self.joint_indices]
        joint_speeds = v[6:][self.joint_indices]
        angles = joint_positions[:12].reshape(2, 6)
        speeds = joint_speeds[:12].reshape(2, 6)
        geometry = [leg.kinematics(ang, True) for leg, ang in zip(self.legs, angles)]
        measured_feet = np.array([p + r @ item[0] for item in geometry])
        for i in range(2):
            if ((self.phase == "swing" and i == self.swing_side)
                    or measured_feet[i, 2] > self.feet[i][2] + .021):
                continue
            difference = measured_feet[i, :2] - self.feet[i][:2]
            self.feet[i][:2] += .28 * np.clip(difference, -.023, .023)
        waist_yaw, waist_roll, waist_pitch = joint_positions[12:15]
        waist_rotation = (axis_rotation(2, waist_yaw) @ axis_rotation(0, waist_roll)
                          @ axis_rotation(1, waist_pitch))
        com = BODY_MASS * (waist_rotation @ BODY_COM)
        for _, _, _, _, centers in geometry:
            com += LEG_MASS @ centers
        com = r @ (com / MASS)
        if self.previous_com is None:
            self.reference[:2] += com[:2]
            self.move_from[:2] += com[:2]
            self.move_to[:2] += com[:2]
            self.previous_com = com.copy()
        self.com_velocity += .19 * ((com[:2] - self.previous_com[:2]) / DT - self.com_velocity)
        self.previous_com = com.copy()
        foot_rotations = [r @ item[1] for item in geometry]
        self.base_velocity += 0.19 * (v[:6] - self.base_velocity)
        swing_goal = self.timeline(t, p + com, self.base_velocity[:2] + self.com_velocity,
                                   measured_feet, foot_rotations, np.linalg.norm(v[:2]))
        root_reference = self.reference.copy()
        root_reference[:2] -= com[:2]
        tracking_velocity = self.base_velocity[:3].copy()
        tracking_velocity[:2] += self.com_velocity
        support = [0, 1] if swing_goal is None else [1 - self.swing_side]

        acceleration = np.clip(np.array([22., 35., 55.]) * (root_reference - p)
                               - np.array([5.5, 6.5, 8.0]) * tracking_velocity,
                               [-2.0, -2.0, -4.], [2.0, 2.0, 5.])
        force = MASS * (acceleration + [0.0, 0.0, GRAVITY])
        attitude = angular_error(r)
        world_angular_speed = r @ self.base_velocity[3:6]
        moment = (-np.array([62., 70., 34.]) * attitude
                  - np.array([5., 5., 3.]) * (r @ self.base_velocity[3:6]))
        moment += cross(com, force)

        # Distribute the requested ground wrench between the planted feet.
        contact_points = np.array(self.feet)
        contact_points[:, :2] += np.clip(measured_feet[:, :2] - contact_points[:, :2], -.050, .050)
        if len(support) == 2:
            a, b = contact_points
            delta = b[:2] - a[:2]
            h = ((a[2] + b[2]) * 0.5 - p[2])
            cop = p[:2] + (h * force[:2] + np.array([-moment[1], moment[0]])) / force[2]
            weight = float(np.clip((cop - a[:2]) @ delta / (delta @ delta), 0.025, 0.975))
            weights = {0: 1.0-weight, 1: weight}
        else:
            weights = {support[0]: 1.0}
        arm = sum(weights[i] * (contact_points[i] - p) for i in support)
        sole_moment = moment - cross(arm, force)
        sole_clipped = np.clip(sole_moment,
                               -force[2] * np.array([0.024, 0.074, 0.044]),
                               force[2] * np.array([0.024, 0.074, 0.044]))
        force[0] += 0.32 * (sole_moment[1] - sole_clipped[1]) / min(-0.35, arm[2])

        force[1] -= .31 * (sole_moment[0] - sole_clipped[0]) / min(-.35, arm[2])
        force[:2] = np.clip(force[:2], -0.28 * force[2], 0.28 * force[2])

        torque = np.zeros(len(self.original_joints))
        for i, (leg, data) in enumerate(zip(self.legs, geometry)):
            foot, _, points, axes, centers = data
            g = np.zeros(6)
            for k in range(6):
                local = cross(axes[k], centers[k:] - points[k])
                g[k] = GRAVITY * (LEG_MASS[k:] @ (local @ r[2]))
            if i in weights:
                jac = cross(axes, foot - points)
                f = weights[i] * (r.T @ force)
                m = weights[i] * (r.T @ sole_clipped)
                target = leg.inverse(self.feet[i] - root_reference, np.eye(3), angles[i])
                effort = (g - jac @ f - axes @ m
                          + np.array([18., 25., 12., 22., 8., 8.]) * (target - angles[i])
                          - np.array([0.4, 0.5, 0.24, 0.50, 0.13, 0.12]) * speeds[i])
                effort[1] += weights[i] * np.clip(42.0 * attitude[0] + 4.0 * world_angular_speed[0], -17., 17.)
            else:
                alignment = smooth((t - self.phase_time) / (.46 * self.swing_duration))
                swing_orientation = (1 - alignment) * self.swing_start_rotation + alignment * np.eye(3)
                target = leg.inverse(r.T @ (swing_goal - p), r.T @ swing_orientation, angles[i])
                effort = g + SWING_KP * (target - angles[i]) - SWING_KD * speeds[i]
            torque[6*i:6*i+6] = effort
        upper_target = self.original_joints[12:].copy()
        upper_target[1] -= np.clip(.80 * attitude[0], -.22, .22)
        torque[12:] = (np.array([28, 42, 32] + [19, 19, 14, 14, 6, 2, 2] * 2) *
                       (upper_target - joint_positions[12:]) -
                       np.array([0.7, 0.7, 0.7] + [.45, .45, .35, .35, .1, .04, .04] * 2) *
                       joint_speeds[12:])

        if n % 15 == 0 or t == self.phase_time:
            trace = (f"{t:.2f} {self.phase} target={self.by_checkpoint + 1} "
                     f"position={p[0]:.3f},{p[1]:.3f},{p[2]:.3f}")
            self.telemetry.append(trace)
            if t == self.phase_time:
                print(trace, file=sys.stderr)
        top_x, top_z = self.terrain[-1]
        stable = (self.phase == "center" and t >= self.phase_time + SHIFT_TIME and
                  p[0] >= max(3.4, top_x + 0.20) and abs(p[1]) <= 0.75 and
                  p[2] > top_z + 0.59 and r[2, 2] > .97 and
                  np.linalg.norm(v[:3]) < 0.09 and np.linalg.norm(v[3:6]) < .30)
        if stable:
            if self.hold_started is None:
                self.hold_started = t
        else:
            self.hold_started = None
        duration = 0.0 if self.hold_started is None else t - self.hold_started
        if r[2, 2] < .76 or p[2] < .45:
            self.failure = self.failure or "balance"
        elif t >= 176.0:
            self.failure = self.failure or "time_limit"
        elif self.phase == "shift" and t - self.phase_time > 6.0:
            self.failure = self.failure or "weight_transfer"

        if duration >= HOLD_TIME or self.failure is not None:
            report = {"success": duration >= HOLD_TIME,
                      "x": float(p[0]), "y": float(p[1]), "z": float(p[2]),
                      "stable_seconds": duration, "simulation_seconds": t}
            if self.failure is not None:
                report["reason"] = self.failure
                print("\n".join(self.telemetry), file=sys.stderr)
            print(json.dumps(report), file=sys.stderr)
            return {"done": report}

        actuator_torque = np.empty_like(torque)
        actuator_torque[self.joint_indices] = torque
        return {"torque": np.clip(actuator_torque, self.limits[:, 0], self.limits[:, 1]).tolist()}


def approach(state, target_x, stopped_at):
    t = state["t"]
    x, y = state["q"][:2]
    w, a, b, c = state["q"][3:7]
    yaw = math.atan2(2 * (w*c + a*b), 1 - 2 * (b*b + c*c))
    if x >= target_x and stopped_at is None:
        stopped_at = t
    if stopped_at is not None:
        return [0.0, 0.0, 0.0], stopped_at
    forward = min(.50, max(.19, 1.8 * (target_x + .05 - x)))
    sideways = max(-.22, min(.22, -.9*y))
    cosine, sine = math.cos(yaw), math.sin(yaw)
    return [cosine*forward + sine*sideways,
            -sine*forward + cosine*sideways, max(-.45, min(.45, -1.5*yaw))], stopped_at


def main():
    controller = None
    metadata = None
    stopped_at = None
    for n, line in enumerate(sys.stdin):
        state = json.loads(line)
        if metadata is None:
            metadata = {key: state[key] for key in ("terrain", "bounds", "joints")}
            approach_x = min(step[0] for step in metadata["terrain"]) - .43
            if approach_x <= state["q"][0] + .12:
                stopped_at = state["t"] - 2.0
        if controller is None:
            velocity, stopped_at = approach(state, approach_x, stopped_at)
            ready = (stopped_at is not None and state["t"] - stopped_at >= 1.25
                     and (np.linalg.norm(state["v"][:6]) < .15 or state["t"] - stopped_at > 2.6))
            if not ready and state["t"] < 9.0:
                print(json.dumps({"velocity": velocity}, separators=(",", ":")), flush=True)
                continue
            controller = Controller({**metadata, **state})
            print(f"torque control at t={state['t']:.2f}, x={state['q'][0]:.3f}", file=sys.stderr)
        command = controller.command(state, n)
        print(json.dumps(command, separators=(",", ":")), flush=True)
        if "done" in command:
            break


if __name__ == "__main__":
    main()
