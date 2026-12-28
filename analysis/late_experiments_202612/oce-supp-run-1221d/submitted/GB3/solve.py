import json
import math
import sys

import numpy as np


DT = 0.02
GRAVITY = 9.81
MASS = 35.0
SOLE = 0.035
HOME_HEIGHT = 0.714
ROLL_HALF_WIDTH = 0.028
TOE_LIMIT = 0.108
HEEL_LIMIT = -0.047

AXES = np.eye(3)[[1, 0, 2, 1, 1, 0]]
MOTOR_DAMPING = np.array([0.18, 0.18, 0.12, 0.20, 0.05, 0.04])
SWING_KP = np.array([34, 38, 21, 46, 11, 10])
SWING_KD = np.array([2.55, 1.95, 0.85, 2.3, 0.23, 0.20])
LINK_MASS = np.array([1.35, 1.52, 1.70, 1.93, 0.075, 0.60])
LINK_COM = np.array([
    [0.0, 0.035, -0.025],
    [0.015, 0.001, -0.069],
    [-0.034, 0.000, -0.087],
    [0.003, 0.002, -0.121],
    [0.000, 0.000, -0.008],
    [0.034, 0.000, -0.017],
])
UPPER_COM = np.array([0.005, 0.0, 0.095])
OFFSETS = np.array([
    [0.0, 0.064452, -0.1027],
    [0.0, 0.052, -0.030465],
    [0.025001, 0.0, -0.12412],
    [-0.078273, 0.0021489, -0.17734],
    [0.0, -0.000094445, -0.30001],
    [0.0, 0.0, -0.017558],
])


def rotate(axis, angle):
    c, s = math.cos(angle), math.sin(angle)
    if axis == 0:
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    if axis == 1:
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def skewvec(matrix):
    return 0.5 * np.array([
        matrix[2, 1] - matrix[1, 2],
        matrix[0, 2] - matrix[2, 0],
        matrix[1, 0] - matrix[0, 1],
    ])


def quaternion_rotation(quaternion):
    w, x, y, z = quaternion
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
        [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
        [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)],
    ])


class Leg:
    def __init__(self, side):
        self.offsets = OFFSETS.copy()
        self.offsets[:, 1] *= side
        self.link_com = LINK_COM.copy()
        self.link_com[:, 1] *= side
        self.ik = np.array([-0.25, 0, 0, 0.6, -0.35, 0])
        self.filtered_velocity = np.zeros(6)
        self.stance_ik = self.ik.copy()

    def forward(self, angles):
        pos = np.zeros(3)
        rot = np.eye(3)
        pivots = np.empty((6, 3))
        axes = np.empty((6, 3))
        centers = np.empty((6, 3))
        for index, axis in enumerate((1, 0, 2, 1, 1, 0)):
            pos = pos + rot @ self.offsets[index]
            if index == 1:
                rot = rot @ rotate(1, -0.175)
            if index == 3:
                rot = rot @ rotate(1, 0.175)
            pivots[index] = pos
            axes[index] = rot @ AXES[index]
            rot = rot @ rotate(axis, angles[index])
            centers[index] = pos + rot @ self.link_com[index]
        return pos, rot, pivots, axes, centers

    def update(self, angles, velocity, base, base_rotation):
        self.angles = angles
        self.velocity = velocity
        self.filtered_velocity = 0.55 * self.filtered_velocity + 0.45 * velocity
        self.base = base
        self.base_rotation = base_rotation
        pos, rot, pivots, axes, centers = self.forward(angles)
        self.pos = base + base_rotation @ pos
        self.rot = base_rotation @ rot
        self.axes = axes @ base_rotation.T
        self.pivots = base + pivots @ base_rotation.T
        self.centers = base + centers @ base_rotation.T
        self.linear_jacobian = np.cross(self.axes, self.pos - self.pivots)
        self.gravity = np.zeros(6)
        for joint in range(6):
            arm = self.centers[joint:] - self.pivots[joint]
            moment = np.cross(arm, np.array([0, 0, GRAVITY]))
            self.gravity[joint] = LINK_MASS[joint:] @ (moment @ self.axes[joint])

    def stance(self, force, moment):
        return (self.gravity - self.linear_jacobian @ force
                - self.axes @ moment - MOTOR_DAMPING * self.velocity)

    def inverse(self, angles, goal, goal_rotation, iterations):
        angles = angles.copy()
        for _ in range(iterations):
            pos, rot, pivots, axes, _ = self.forward(angles)
            jac = np.concatenate((np.cross(axes, pos - pivots), 0.26 * axes), axis=1).T
            error = np.r_[goal - pos, 0.26 * skewvec(goal_rotation @ rot.T)]
            increment = np.linalg.solve(jac.T @ jac + 0.0006 * np.eye(6), jac.T @ error)
            angles += np.clip(increment, -0.27, 0.27)
            angles[3] = np.clip(angles[3], 0.10, 2.35)
        return angles

    def support_posture(self, position, base_target):
        self.stance_ik = self.inverse(self.stance_ik, position - base_target, np.eye(3), 3)
        kp = np.array([30, 30, 14, 34, 8, 9])
        kd = np.array([0.95, 0.95, 0.36, 0.85, 0.16, 0.16])
        return np.clip(kp * (self.stance_ik - self.angles) - kd * self.filtered_velocity,
                       [-13, -20, -10, -19, -7, -9], [13, 20, 10, 19, 7, 9])

    def swing(self, position):
        goal = self.base_rotation.T @ (position - self.base)
        angles = self.inverse(self.ik, goal, self.base_rotation.T, 5)
        target_speed = np.clip((angles - self.ik) / DT, -5, 5)
        self.ik = angles
        return (self.gravity + SWING_KP * (angles - self.angles)
                + SWING_KD * (0.3 * target_speed - self.filtered_velocity))


def ramp(phase):
    u = np.clip(phase, 0.0, 1.0)
    return u * u * (3.0 - 2.0 * u)


def blend(start, end, phase):
    return start + ramp(phase) * (end - start)


def contacts(legs, load, com, acceleration, angular_moment, feet_on_ground, previous_load):
    force = MASS * (acceleration + np.array([0, 0, GRAVITY]))
    force[2] = max(force[2], 75)
    force[:2] = np.clip(force[:2], -0.40 * force[2], 0.40 * force[2])
    floor_z = sum(leg.pos[2] * weight for leg, weight in zip(legs, load)) - SOLE
    target_cop = com[:2] + (floor_z - com[2]) * force[:2] / force[2]
    target_cop += np.array([-angular_moment[1], angular_moment[0]]) / force[2]
    reference = np.array([leg.pos[:2] + np.array([0.026, 0]) for leg in legs])
    if all(feet_on_ground):
        separation = reference[0] - reference[1]
        fraction = (target_cop[1] - reference[1, 1]) / separation[1]
        fraction = np.clip(fraction, 0.015, 0.985)
        fraction = previous_load + np.clip(0.23 * (fraction - previous_load), -0.054, 0.054)
        load = np.array([fraction, 1.0 - fraction])
    actual_cop = load @ reference
    shift = target_cop - actual_cop
    if not all(feet_on_ground):
        cop = actual_cop + np.clip(shift, [HEEL_LIMIT - 0.026, -ROLL_HALF_WIDTH],
                                  [TOE_LIMIT - 0.026, ROLL_HALF_WIDTH])
        if floor_z - com[2] < -0.40:
            force[:2] += 0.15 * force[2] * (cop - target_cop) / (floor_z - com[2])
            force[:2] = np.clip(force[:2], -0.37 * force[2], 0.37 * force[2])
    torques = []
    yaw = angular_moment[2]
    for index, (leg, weight) in enumerate(zip(legs, load)):
        if not feet_on_ground[index]:
            torques.append(None)
            continue
        foot_force = weight * force
        cop_offset = np.array([
            np.clip(0.026 + shift[0], HEEL_LIMIT, TOE_LIMIT),
            np.clip(shift[1], -ROLL_HALF_WIDTH, ROLL_HALF_WIDTH),
            -SOLE,
        ])
        foot_moment = np.cross(cop_offset, foot_force) + np.array([0, 0, weight * yaw])
        torques.append(leg.stance(foot_force, foot_moment))
    return torques, load


def plan_steps(terrain, feet):
    steps = []
    next_side = 0
    ground_end = terrain[0][0] - 0.160
    start = max(foot[0] for foot in feet)
    count = max(0, math.ceil((ground_end - start) / 0.175))
    for index in range(1, count + 1):
        x = start + (ground_end - start) * index / count
        steps.append((next_side, x, 0.0))
        next_side = 1 - next_side
    for index, (edge, height) in enumerate(terrain):
        if index + 1 < len(terrain):
            width = terrain[index+1][0] - edge
            rear_offset = min(max(0.246, width - 0.157), width - 0.143)
            lead_offset = 0.096
        else:
            lead_offset, rear_offset = 0.091, 0.246
        steps.append((next_side, edge + lead_offset, height))
        steps.append((1 - next_side, edge + rear_offset, height))
    top_x, top_z = steps[-1][1:]
    count = max(1, math.ceil((3.63 - top_x) / 0.20))
    for index in range(1, count + 1):
        x = top_x + (max(top_x + 0.13, 3.63) - top_x) * index / count
        steps.append((next_side, x, top_z))
        next_side = 1 - next_side
    steps.append((next_side, steps[-1][1], top_z))
    return steps


class Controller:
    def __init__(self, state):
        self.legs = [Leg(1), Leg(-1)]
        self.terrain = state["terrain"]
        self.bounds = np.array(state["bounds"])
        self.home = np.array(state["q"])[19:]
        self.start_base = np.array(state["q"][:3])
        self.steps = None
        self.step_index = 0
        self.phase = "ready"
        self.since = 0.0
        self.last_log = -1
        self.stable_since = None
        self.filtered_base_velocity = np.zeros(6)
        self.target_height = self.start_base[2]
        self.landing_side = None
        self.landed_at = -1.0
        self.previous_torque = None
        self.left_load = 0.5

    def transition(self, phase, t):
        self.phase = phase
        self.since = t
        print(f"{t:.2f} step {self.step_index} {phase}", file=sys.stderr, flush=True)

    def gait(self, t, base, com):
        """Return the body target, supporting feet, and the active swing target."""
        if self.steps is None:
            self.anchors = [leg.pos.copy() for leg in self.legs]
            for anchor in self.anchors:
                anchor[2] = SOLE
            self.steps = plan_steps(self.terrain, self.anchors)
            self.last_target = self.start_base.copy()
            self.last_target[0] += 0.020

        phase_time = t - self.since
        if self.phase == "ready":
            self.last_target[2] = blend(self.start_base[2], HOME_HEIGHT, phase_time / 1.25)
            if phase_time >= 1.70:
                self.transition("shift", t)
            return self.last_target.copy(), [True, True], None

        if self.phase == "final":
            middle = np.mean([leg.pos for leg in self.legs], axis=0)
            height = self.terrain[-1][1] + 0.745
            centered = np.array([middle[0] + 0.025, middle[1], height])
            target = blend(self.last_target, centered, phase_time / 1.30)
            return target, [True, True], None

        swing, goal_x, goal_ground = self.steps[self.step_index]
        support = 1 - swing
        stance_foot = self.anchors[support]
        support_ground = stance_foot[2] - SOLE
        trailing_ground = self.anchors[swing][2] - SOLE
        ascending = support_ground > trailing_ground + 0.025
        swing_foot = self.legs[swing].pos
        margin = -0.012 if ascending else 0.008
        inward = margin if support == 1 else -margin
        swing_progress = phase_time if self.phase == "swing" else 0.0
        forward_offset = blend(0.012, 0.035, (swing_progress - 0.95) / 1.2) if ascending else 0.026
        com_target = stance_foot[:2] + np.array([forward_offset, inward])
        height_target = support_ground + HOME_HEIGHT
        if ascending:
            lift_progress = ramp((swing_progress - 0.72) / 1.40)
            height_target = blend(trailing_ground + 0.716, height_target, lift_progress)
        target = np.r_[com_target - (com - base)[:2], height_target]
        on_ground = [True, True]
        foot_target = None

        if self.phase == "shift":
            duration = 1.90 if ascending else (1.89 if support_ground > 0.025 else 1.28)
            target = blend(self.last_target, target, phase_time / duration)
            settled = (np.linalg.norm(self.filtered_base_velocity[:2]) < 0.058
                       and np.linalg.norm((target - base)[:2]) < 0.047
                       and abs(skewvec(self.legs[support].base_rotation)[0]) < 0.085
                       and np.linalg.norm(self.filtered_base_velocity[3:6]) < 0.40)
            if phase_time >= duration + 0.95 and (settled or phase_time > duration + 2.20):
                self.swing_start = swing_foot.copy()
                self.swing_goal = np.array([goal_x + 0.014, self.start_base[1] + (0.079 if swing == 0 else -0.079),
                                            goal_ground + SOLE - 0.002])
                self.clearance = max(self.swing_start[2], goal_ground + SOLE) + 0.077
                self.legs[swing].ik = self.legs[swing].angles.copy()
                self.transition("swing", t)
        elif self.phase == "swing":
            on_ground[swing] = False
            foot_target = self.swing_start.copy()
            lift_time = 0.94 if ascending else 0.69
            travel_end = lift_time + 1.37
            settle_end = travel_end + 0.80
            if phase_time < lift_time:
                foot_target[2] = blend(self.swing_start[2], self.clearance, phase_time / lift_time)
            elif phase_time < travel_end:
                foot_target = blend(self.swing_start, self.swing_goal, (phase_time - lift_time) / 1.37)
                foot_target[2] = self.clearance
            else:
                foot_target = self.swing_goal.copy()
                foot_target[2] = blend(self.clearance, self.swing_goal[2], (phase_time - travel_end) / 0.80)
            contact = phase_time > travel_end + 0.45 and swing_foot[2] < goal_ground + 0.039
            if contact or phase_time >= settle_end + 0.23:
                self.anchors[swing] = swing_foot.copy()
                self.anchors[swing][2] = goal_ground + SOLE
                self.landing_side = swing if goal_ground > 0.025 else None
                self.landed_at = t
                self.landing_position = self.anchors[swing].copy()
                self.landing_position[2] -= 0.003
                self.last_target = target.copy()
                self.step_index += 1
                phase = "final" if self.step_index == len(self.steps) else "shift"
                self.transition(phase, t)
                on_ground[swing] = True
                foot_target = None

        for index, leg in enumerate(self.legs):
            foot = (foot_target.copy() if index == swing and foot_target is not None else leg.pos.copy())
            foot[2] = min(foot[2], leg.pos[2] + 0.028)
            hip_y = target[1] + (0.117 if index == 0 else -0.117)
            radius = math.hypot(foot[0] - target[0], foot[1] - hip_y)
            reachable = foot[2] + 0.1027 + math.sqrt(max(0.18, 0.642**2 - radius**2))
            target[2] = min(target[2], reachable)
        return target, on_ground, foot_target

    def run(self, state):
        q, v = np.array(state["q"]), np.array(state["v"])
        t = state["t"]
        base, rotation = q[:3], quaternion_rotation(q[3:7])
        for side, leg in enumerate(self.legs):
            start = side * 6
            leg.update(q[start+7:start+13], v[start+6:start+12], base, rotation)

        leg_com_sum = sum(LINK_MASS @ leg.centers for leg in self.legs)
        com = (leg_com_sum + (MASS - 2 * sum(LINK_MASS)) * (base + rotation @ UPPER_COM)) / MASS
        com[0] -= 0.009
        target, grounded, foot_target = self.gait(t, base, com)
        self.target_height += float(np.clip(target[2] - self.target_height, -0.13 * DT, 0.095 * DT))
        target[2] = self.target_height
        for index, leg in enumerate(self.legs):
            if grounded[index]:
                anchor = self.anchors[index]
                error = leg.pos[:2] - anchor[:2]
                if np.linalg.norm(error) > 0.012:
                    anchor[:2] += 0.06 * error
        self.filtered_base_velocity = 0.50 * self.filtered_base_velocity + 0.50 * v[:6]
        acceleration = np.array([18, 20, 70]) * (target - base) - np.array([7.2, 8.5, 7]) * self.filtered_base_velocity[:3]
        acceleration[2] = np.clip(acceleration[2], -4, 5)
        rotation_error = skewvec(rotation)
        angular_moment = -np.array([82, 125, 24]) * rotation_error - np.array([4.8, 5.0, 2.5]) * self.filtered_base_velocity[3:6]
        load = np.array(grounded, dtype=float)
        load /= np.sum(load)
        leg_torque, load = contacts(self.legs, load, com, acceleration, angular_moment, grounded, self.left_load)
        self.left_load = load[0]
        if foot_target is not None:
            swing = grounded.index(False)
            leg_torque[swing] = self.legs[swing].swing(foot_target)
        for index, leg in enumerate(self.legs):
            if grounded[index]:
                influence = 1.0 if not all(grounded) else 0.44
                leg_torque[index] += influence * leg.support_posture(self.anchors[index], target)
        if self.landing_side is not None and all(grounded):
            index = self.landing_side
            amount = max(ramp((load[index] - 0.025) / 0.17), ramp((t - self.landed_at - 0.38) / 0.65))
            if amount < 1:
                held = self.legs[index].swing(self.landing_position)
                leg_torque[index] = (1.0 - amount) * held + amount * leg_torque[index]
            else:
                self.landing_side = None

        upper_kp = np.array([45, 45, 45] + [15, 15, 9, 15, 1, 1, 1] * 2)
        upper_kd = np.array([0.6, 0.6, 0.6] + [0.2, 0.2, 0.15, 0.2, 0.02, 0.02, 0.02] * 2)
        upper_torque = upper_kp * (self.home - q[19:]) - upper_kd * v[18:]
        torque = np.concatenate((*leg_torque, upper_torque))
        torque = np.clip(torque, self.bounds[:, 0], self.bounds[:, 1])
        if self.previous_torque is not None:
            slew = np.array([3.5, 3.5, 2.2, 4.4, 2.3, 2.0] * 2 + [2.0] * 17)
            torque = self.previous_torque + np.clip(0.85 * (torque - self.previous_torque), -slew, slew)
        self.previous_torque = torque
        if int(t * 3) > self.last_log or (np.linalg.norm(v[3:6]) > 1.7 and t > 5):
            self.last_log = int(t * 3)
            feet = np.array([leg.pos for leg in self.legs])
            compact = lambda array: ",".join(f"{a:.3f}" for a in array)
            print(f"{t:.2f} base={compact(base)} target={compact(target)} r={compact(rotation_error)} "
                  f"L={compact(feet[0])} R={compact(feet[1])} v={compact(v[:6])}"
                 , file=sys.stderr, flush=True)

        stable = (self.phase == "final" and base[0] >= 3.4 and abs(base[1]) <= 0.75
                  and np.linalg.norm(v[:3]) < 0.07 and np.linalg.norm(v[3:6]) < 0.20
                  and np.linalg.norm(rotation_error[:2]) < 0.17
                  and abs(base[2] - self.terrain[-1][1] - 0.745) < 0.10)
        if not stable:
            self.stable_since = None
        elif self.stable_since is None:
            self.stable_since = t
        elif t - self.stable_since >= 1.50:
            return {"done": {"x": round(float(base[0]), 3), "y": round(float(base[1]), 3),
                             "stationary_seconds": round(t - self.stable_since, 2)}}
        return {"torque": torque.tolist()}


def main():
    controller = None
    first = None
    brake_time = None
    for line in sys.stdin:
        state = json.loads(line)
        if first is None:
            first = state
        if controller is None:
            t = state["t"]
            x, y, _, w, i, j, k = state["q"][:7]
            yaw = math.atan2(2 * (w * k + i * j), 1 - 2 * (j * j + k * k))
            brake_x = first["terrain"][0][0] - 0.63
            if x < brake_x and brake_time is None:
                command = {"velocity": [0.55, float(np.clip(-y, -0.2, 0.2)),
                                         float(np.clip(-1.5 * yaw, -0.35, 0.35))]}
            else:
                if brake_time is None:
                    brake_time = t
                command = {"velocity": [0, 0, 0]}
                if t - brake_time >= 1.30 and (math.hypot(*state["v"][:3]) < 0.045 or t - brake_time >= 2.5):
                    controller = Controller({**first, "q": state["q"][:19] + first["q"][19:]})
                    controller.since = t
                    print(f"{t:.2f} torque handoff x={x:.3f} y={y:.3f}", file=sys.stderr, flush=True)
                    command = controller.run(state)
        else:
            command = controller.run(state)
        print(json.dumps(command, separators=(",", ":")), flush=True)
        if "done" in command:
            break


if __name__ == "__main__":
    main()
