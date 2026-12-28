"""Terrain-aware foot placement and whole-body torque control for the Unitree G1.

Link geometry and inertias come from the public unitree_ros G1 29-DoF MJCF.
This controller reads those parameters and uses the device state as feedback.
"""
import json
import math
import os
import sys
import xml.etree.ElementTree as ET

os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"
import numpy as np


MODEL_PATH = "/extra/g1_29dof_rev_1_0.xml"
IDENTITY = np.eye(3)
GRAVITY = np.array([0.0, 0.0, 9.81])
# Center of the rectangular footprint formed by the four sole spheres.
SOLE_CENTER = np.array([0.035, 0.0, -0.035])
SIDES = ("left", "right")


def skew(a):
    x, y, z = np.moveaxis(a, -1, 0)
    zero = np.zeros_like(x)
    return np.stack((zero, -z, y, z, zero, -x, -y, x, zero), axis=-1).reshape(a.shape[:-1] + (3, 3))


def quaternion_matrix(q):
    q = np.array(q, dtype=float)
    q /= np.linalg.norm(q)
    w, a = q[0], q[1:]
    k = skew(a)
    return IDENTITY + 2 * (w * k + k @ k)


def rotation_error(desired, actual):
    error = desired @ actual.swapaxes(-1, -2)
    return 0.5 * np.stack((
        error[..., 2, 1] - error[..., 1, 2],
        error[..., 0, 2] - error[..., 2, 0],
        error[..., 1, 0] - error[..., 0, 1],
    ), axis=-1)


def vec_attr(node, name, default="0 0 0"):
    return np.fromstring(node.get(name, default), sep=" ")


class G1:
    def __init__(self, names):
        body_ids = {}
        parents = []
        depths = []
        body_offsets = []
        body_axes = []
        body_rotation = []
        body_joint = []
        ancestors = []
        masses, centers, inertias = [], [], []
        dofs = {name: i for i, name in enumerate(names)}

        def load(body, parent, depth):
            i = len(parents)
            body_ids[body.get("name")] = i
            parents.append(parent)
            depths.append(depth)
            body_offsets.append(vec_attr(body, "pos"))
            body_rotation.append(quaternion_matrix(vec_attr(body, "quat", "1 0 0 0")))
            joint = body.find("joint")
            joint_index = -1 if i == 0 else dofs[joint.get("name")]
            body_joint.append(joint_index)
            body_axes.append(np.zeros(3) if i == 0 else vec_attr(joint, "axis"))
            mask = np.zeros(len(names), dtype=bool) if i == 0 else ancestors[parent].copy()
            if i:
                mask[joint_index] = True
            ancestors.append(mask)

            inertial = body.find("inertial")
            masses.append(float(inertial.get("mass")))
            centers.append(vec_attr(inertial, "pos"))
            ir = quaternion_matrix(vec_attr(inertial, "quat", "1 0 0 0"))
            inertias.append((ir * vec_attr(inertial, "diaginertia")) @ ir.T)
            for child in body.findall("body"):
                load(child, i, depth + 1)

        load(ET.parse(MODEL_PATH).find("worldbody/body"), -1, 0)
        self.parents = np.array(parents)
        self.depths = [np.flatnonzero(np.array(depths) == d) for d in range(1, max(depths) + 1)]
        self.offsets = np.array(body_offsets)
        self.local_axes = np.array(body_axes)
        self.static_rotation = np.array(body_rotation)
        self.joint_index = np.array(body_joint)
        self.axis_cross = skew(self.local_axes)
        self.axis_squared = self.axis_cross @ self.axis_cross
        self.actuated_bodies = np.argsort(self.joint_index)[1:]
        self.mass = np.array(masses)
        self.weights = self.mass / self.mass.sum()
        self.local_com = np.array(centers)
        self.local_inertia = np.array(inertias)
        self.feet = np.array([body_ids[side + "_ankle_roll_link"] for side in SIDES])
        self.leg_dofs = np.array([dofs[side + "_" + joint + "_joint"] for side in SIDES
                                  for joint in ("hip_pitch", "hip_roll", "hip_yaw", "knee",
                                                "ankle_pitch", "ankle_roll")])
        self.upper_dofs = np.array([i for i in range(len(names)) if i not in self.leg_dofs])
        self.base_leg = np.r_[np.arange(6), 6 + self.leg_dofs]
        ancestor_mask = np.column_stack((np.ones((len(parents), 3), dtype=bool), ancestors))
        point_ids = np.r_[np.arange(len(parents)), self.feet]
        self.point_mask = ancestor_mask[point_ids, :, None]
        self.linear_base = np.broadcast_to(IDENTITY, (len(point_ids), 3, 3))
        self.zero_linear = np.zeros_like(self.linear_base)
        self.armature = np.array([
            0.014 if ("hip" in name or "knee" in name) else
            0.008 if ("ankle" in name or "waist" in name) else 0.004
            for name in names
        ])

    def kinematics(self, p, r, angles):
        positions = np.empty_like(self.offsets)
        rotations = np.empty_like(self.static_rotation)
        axes = np.empty_like(self.local_axes)
        positions[0] = p
        rotations[0] = r
        angle = angles[self.joint_index, None, None]
        local_rotations = self.static_rotation @ (
            IDENTITY + np.sin(angle) * self.axis_cross + (1 - np.cos(angle)) * self.axis_squared
        )
        for level in self.depths:
            parents = self.parents[level]
            frame = rotations[parents]
            positions[level] = positions[parents] + (frame @ self.offsets[level, :, None])[..., 0]
            rotations[level] = frame @ local_rotations[level]
            axes[level] = (rotations[level] @ self.local_axes[level, :, None])[..., 0]

        body_centers = positions + (rotations @ self.local_com[..., None])[..., 0]
        soles = positions[self.feet] + (rotations[self.feet] @ SOLE_CENTER)
        points = np.vstack((body_centers, soles))
        pivots = np.vstack((np.broadcast_to(p, (3, 3)), positions[self.actuated_bodies]))
        all_axes = np.vstack((IDENTITY, axes[self.actuated_bodies]))
        affected_axes = all_axes * self.point_mask
        linear = np.cross(affected_axes, points[:, None, :] - pivots).swapaxes(1, 2)
        angular = affected_axes.swapaxes(1, 2)
        jac_linear = np.concatenate((self.linear_base, linear), axis=2)
        jac_angular = np.concatenate((self.zero_linear, angular), axis=2)
        return points, rotations, jac_linear, jac_angular

    def sense(self, q, v):
        r = quaternion_matrix(q[3:7])
        # The floating-base angular velocity is given in its body frame.
        world_velocity = v.copy()
        world_velocity[3:6] = r @ v[3:6]
        step = 0.0002
        k = skew(step * world_velocity[3:6])
        next_rotation = (IDENTITY + k + 0.5 * k @ k) @ r
        points, rotations, j_linear, j_angular = self.kinematics(q[:3], r, q[7:])
        _, _, next_linear, next_angular = self.kinematics(
            q[:3] + step * v[:3], next_rotation, q[7:] + step * v[6:]
        )
        self.r, self.velocity = r, world_velocity
        self.base_position = q[:3]
        self.points, self.rotations = points, rotations
        self.j_linear, self.j_angular = j_linear, j_angular
        self.vel_linear = j_linear @ world_velocity
        self.vel_angular = j_angular @ world_velocity
        # Evaluate the kinematic acceleration from the changing Jacobian.
        self.bias_linear = ((next_linear - j_linear) @ world_velocity) / step
        self.bias_angular = ((next_angular - j_angular) @ world_velocity) / step
        self.com = self.weights @ points[:-2]
        self.com_velocity = self.weights @ self.vel_linear[:-2]
        self.com_jacobian = np.einsum("i,ijk->jk", self.weights, self.j_linear[:-2])
        self.com_bias = self.weights @ self.bias_linear[:-2]

    def inverse_dynamics(self, desired_accel, support):
        linear_accel = self.j_linear[:-2] @ desired_accel + self.bias_linear[:-2]
        angular_accel = self.j_angular[:-2] @ desired_accel + self.bias_angular[:-2]
        world_inertia = self.rotations @ self.local_inertia @ self.rotations.swapaxes(-1, -2)
        angular_velocity = self.vel_angular[:-2]
        angular_momentum = (world_inertia @ angular_velocity[..., None])[..., 0]
        forces = self.mass[:, None] * (linear_accel + GRAVITY)
        moments = (world_inertia @ angular_accel[..., None])[..., 0] + np.cross(
            angular_velocity, angular_momentum
        )
        generalized = (
            np.einsum("ijk,ij->k", self.j_linear[:-2], forces)
            + np.einsum("ijk,ij->k", self.j_angular[:-2], moments)
        )
        net_force, net_moment = generalized[:3], generalized[3:6]
        arms = self.points[-2:] - self.base_position
        from_load = np.cross(arms, net_force)
        if support is None:
            # Split the force to place the resultant near the two sole centers.
            moment_delta = (from_load[1] - from_load[0])[:2]
            right = np.clip(
                np.dot(moment_delta, (net_moment - from_load[0])[:2])
                / max(np.dot(moment_delta, moment_delta), 0.01), 0.0, 1.0
            )
            weights = np.array([1 - right, right])
        else:
            weights = np.array([support == 0, support == 1], dtype=float)
        contact_moment = net_moment - weights @ from_load
        ground_reaction = (
            np.einsum("i,ijk,j->k", weights, self.j_linear[-2:], net_force)
            + np.einsum("i,ijk,j->k", weights, self.j_angular[-2:], contact_moment)
        )
        torques = generalized[6:] - ground_reaction[6:] + self.armature * desired_accel[6:]
        self.support_weights = weights
        return torques


class Plan:
    """Plan paired footsteps and continuous references for the two support modes."""

    def __init__(self, feet, center, terrain):
        self.segments = []
        self.pitch = 0.0
        self.foot_pitch = 0.0
        self.center = center.copy()
        self.feet = feet.copy()
        self.nominal_z = float(feet[:, 2].mean())
        ground_height = center[2] - self.nominal_z
        walk_height = ground_height - 0.120
        self.add("settle", 0.32)
        initial = feet.mean(axis=0)
        path = []

        def append_flat(a, b, elevation, max_step=0.30):
            count = max(1, math.ceil((b-a) / max_step))
            path.extend((x, elevation) for x in np.linspace(a, b, count+1)[1:])

        approach = terrain[0][0] - 0.16
        append_flat(initial[0], approach, 0.0)
        # Use separate entry and exit placements on treads with room for both.
        for (edge, height), (next_edge, _) in zip(terrain, terrain[1:]):
            if next_edge - edge >= 0.33:
                path.append((edge + 0.125, height))
                path.append((next_edge - 0.13, height))
            else:
                path.append((0.5 * (edge + next_edge), height))
        edge, height = terrain[-1]
        platform = edge + 0.13
        path.append((platform, height))
        append_flat(platform, max(3.62, platform + 0.12), height)
        self.add("crouch", 1.4, np.r_[self.center[:2], self.nominal_z + walk_height], pitch=0.075)
        for target_x, target_z in path:
            for swing in (0, 1):
                stance = 1 - swing
                start = self.feet[swing].copy()
                target = np.array([target_x, start[1], target_z + self.nominal_z])
                support = self.feet[stance]
                direction = np.sign(target_x - support[0] + start[0] - support[0])
                rise = max(0.0, support[2] - start[2])
                fore_aft = 0.027 * direction - 0.008 * (rise > 0.01)
                center_goal = np.array([support[0] + fore_aft, support[1],
                                        min(start[2], support[2]) + walk_height + 0.37 * rise])
                self.add("transfer", 2.02, center_goal, pitch=0.15 if rise > 0.01 else 0.075,
                         hump=0.013 + 0.19 * rise)
                self.add("balance", 0.36)
                above = max(start[2], target[2]) + 0.065
                foot_up = np.array([start[0], start[1], above])
                foot_forward = np.array([target[0], target[1], above])
                lift_center = center_goal.copy()
                # Delay most of the rise until the lower foot begins to lift.
                lift_center[2] += 0.63 * rise
                self.add("lift", 0.66, center_goal=lift_center, swing=swing, foot_goal=foot_up,
                         foot_pitch=0.23 if rise > 0.01 else 0.11)
                self.add("advance", 1.06, swing=swing, foot_goal=foot_forward,
                         pitch=0.075, foot_pitch=0.0)
                self.add("lower", 0.66, swing=swing, foot_goal=target)
                self.add("touchdown", 0.24)
        finish = self.feet.mean(axis=0)
        finish[2] += ground_height - 0.035
        self.add("stand", 1.7, finish, pitch=0.0)
        self.add("hold", 5.0)
        self.index = 0

    def add(self, name, duration, center_goal=None, swing=None, foot_goal=None, pitch=None,
            foot_pitch=None, hump=0.0):
        start_time = self.segments[-1][1] if self.segments else 0.0
        old_center = self.center.copy()
        old_feet = self.feet.copy()
        if center_goal is not None:
            self.center = center_goal.copy()
        if foot_goal is not None:
            self.feet[swing] = foot_goal.copy()
        old_pitch = self.pitch
        old_foot_pitch = self.foot_pitch
        if pitch is not None:
            self.pitch = pitch
        if foot_pitch is not None:
            self.foot_pitch = foot_pitch
        self.segments.append((start_time, start_time+duration, name, swing, old_center,
                              self.center-old_center, old_feet, self.feet-old_feet,
                              old_pitch, self.pitch-old_pitch, old_foot_pitch,
                              self.foot_pitch-old_foot_pitch, hump))

    def sample(self, t):
        while self.index+1 < len(self.segments) and t >= self.segments[self.index][1]:
            self.index += 1
        start, end, name, swing, center, dp, feet, df, pitch, d_pitch, foot_pitch, d_foot_pitch, hump = (
            self.segments[self.index]
        )
        duration = end - start
        s = np.clip((t-start) / duration, 0, 1)
        pos = s**3 * (10 + s * (-15 + 6 * s))
        vel = 30 * s*s * (1-s)**2 / duration
        acc = 60 * s * (1-s) * (1-2*s) / duration**2
        crown = np.array([0.0, 0.0, hump])
        p_hump = 64 * s**3 * (1-s)**3
        v_hump = 192 * s*s * (1-s)**2 * (1-2*s) / duration
        a_hump = 384 * s * (1-s) * (1-5*s+5*s*s) / duration**2
        com_motion = (center + pos*dp + p_hump*crown, vel*dp + v_hump*crown,
                      acc*dp + a_hump*crown)
        foot_motion = (feet + pos*df, vel*df, acc*df)
        pitch_motion = (pitch + pos*d_pitch, vel*d_pitch, acc*d_pitch)
        foot_pitch_motion = (foot_pitch + pos*d_foot_pitch, vel*d_foot_pitch, acc*d_foot_pitch)
        return name, swing, com_motion, foot_motion, pitch_motion, foot_pitch_motion


class Controller:
    def __init__(self, state):
        self.model = G1(state["joints"])
        self.limits = np.array(state["bounds"])
        self.q0 = np.array(state["q"], dtype=float)
        self.waist_roll = state["joints"].index("waist_roll_joint")
        self.model.sense(self.q0, np.array(state["v"], dtype=float))
        self.foot_rotations = self.model.rotations[self.model.feet].copy()
        self.plan = Plan(self.model.points[-2:], self.model.com, state["terrain"])
        self.top_edge, self.top_height = state["terrain"][-1]
        self.stable_since = None
        print(f"Planning for {len(state['terrain'])} risers, "
              f"top starts at x={self.top_edge:.3f} m", file=sys.stderr)

    def command(self, state):
        t = state["t"]
        q, v = np.array(state["q"], dtype=float), np.array(state["v"], dtype=float)
        m = self.model
        m.sense(q, v)
        mode, swing, center_goal, foot_goal, pitch_motion, foot_pitch_motion = self.plan.sample(t)
        p_des, v_des, a_des = center_goal
        foot_p, foot_v, foot_a = foot_goal
        a_com = a_des + np.array([42, 50, 105]) * (p_des - m.com) + np.array(
            [13, 14, 19]
        ) * (v_des - m.com_velocity)
        lean_factor = -1.55
        root_roll = lean_factor * p_des[1]
        pitch, pitch_v, pitch_a = pitch_motion
        roll_matrix = quaternion_matrix([math.cos(root_roll/2), math.sin(root_roll/2), 0, 0])
        root_target = roll_matrix @ quaternion_matrix([math.cos(pitch/2), 0, math.sin(pitch/2), 0])
        roll_v = lean_factor * v_des[1]
        angular_v = np.array([roll_v, 0, 0]) + pitch_v * roll_matrix[:, 1]
        angular_a = np.array([lean_factor * a_des[1], 0, 0]) + pitch_a * roll_matrix[:, 1]
        angular_a += roll_v * pitch_v * roll_matrix[:, 2]
        a_root_rotation = angular_a + np.array([115, 115, 75]) * rotation_error(
            root_target, m.r
        ) + np.array([19, 19, 15]) * (angular_v - m.velocity[3:6])
        a_foot_linear = (
            np.array([36, 45, 45]) * (foot_p - m.points[-2:])
            - np.array([8, 9, 9]) * m.vel_linear[-2:]
        )
        a_foot_angular = 36 * rotation_error(
            self.foot_rotations, m.rotations[m.feet]
        ) - 8 * m.vel_angular[-2:]
        if swing is not None:
            a_foot_linear[swing] = (
                foot_a[swing] + np.array([115, 120, 140]) * (foot_p[swing] - m.points[-2+swing])
                + np.array([20, 20, 22]) * (foot_v[swing] - m.vel_linear[-2+swing])
            )
            theta, theta_v, theta_a = foot_pitch_motion
            foot_rotate = quaternion_matrix([math.cos(theta/2), 0, math.sin(theta/2), 0])
            a_foot_angular[swing] = np.array([0, theta_a + 15*theta_v, 0]) + 90 * rotation_error(
                foot_rotate @ self.foot_rotations[swing], m.rotations[m.feet[swing]]
            ) - 15 * m.vel_angular[-2+swing]
        upper = m.upper_dofs
        qdd = np.zeros(len(v))
        upper_target = self.q0[7:].copy()
        upper_target[self.waist_roll] += -0.85 * p_des[1]
        qdd[6+upper] = 58 * (upper_target[upper]-q[7+upper]) - 13 * v[6+upper]
        qdd[6+self.waist_roll] -= 0.85 * (13 * v_des[1] + a_des[1])

        tasks = np.vstack((m.com_jacobian, m.j_angular[0], m.j_linear[-2:].reshape(6, -1),
                           m.j_angular[-2:].reshape(6, -1)))
        rhs = np.r_[a_com - m.com_bias, a_root_rotation,
                    (a_foot_linear - m.bias_linear[-2:]).ravel(),
                    (a_foot_angular - m.bias_angular[-2:]).ravel()]
        rhs -= tasks @ qdd
        mat = tasks[:, m.base_leg]
        qdd[m.base_leg] = np.linalg.solve(mat.T @ mat + 0.000020 * np.eye(18), mat.T @ rhs)
        np.clip(qdd, -85, 85, out=qdd)
        support = None if swing is None else 1 - swing
        torque = m.inverse_dynamics(qdd, support)
        # Joint viscous compensation for the actuator transmission.
        torque += 0.16 * v[6:]
        torque = np.clip(torque, self.limits[:, 0], self.limits[:, 1])

        if round(t * 50) % 500 == 0:
            print(f"t={t:.2f} s {mode} x={q[0]:.3f} y={q[1]:.3f} z={q[2]:.3f} m",
                  file=sys.stderr)

        upright = m.r[2, 2] >= 0.97 and q[2] >= self.top_height + 0.60
        sole_x = m.points[-2:, 0]
        sole_height = m.points[-2:, 2]
        feet_on_top = (np.all(sole_x >= self.top_edge + 0.09)
                       and np.all(sole_x <= 8.91)
                       and np.all(abs(sole_height - self.top_height - self.plan.nominal_z) < 0.018)
                       and np.min(m.support_weights) >= 0.15)
        feet_quiet = (np.max(np.linalg.norm(m.vel_linear[-2:], axis=1)) < 0.075
                      and np.max(np.linalg.norm(m.vel_angular[-2:], axis=1)) < 0.22)
        body_quiet = np.linalg.norm(v[:3]) < 0.085 and np.linalg.norm(v[3:6]) < 0.22
        if (mode == "hold" and q[0] >= 3.4 and abs(q[1]) <= 0.75 and upright
                and feet_on_top and feet_quiet and body_quiet):
            if self.stable_since is None:
                self.stable_since = t
            if t - self.stable_since >= 1.06:
                return {"done": {"status": "stood_on_top", "x": float(q[0]), "y": float(q[1]),
                                 "standing_seconds": round(t - self.stable_since, 2),
                                 "elapsed_seconds": t}}
        else:
            self.stable_since = None
        if t >= min(179.8, self.plan.segments[-1][1] + 10) or m.r[2, 2] < 0.62:
            return {"done": {"status": "halted", "x": float(q[0]), "y": float(q[1])}}
        return {"torque": torque.tolist()}


def main():
    controller = None
    for line in sys.stdin:
        state = json.loads(line)
        if controller is None:
            controller = Controller(state)
        command = controller.command(state)
        print(json.dumps(command, separators=(",", ":"), allow_nan=False), flush=True)
        if "done" in command:
            print(json.dumps(command["done"], separators=(",", ":")), file=sys.stderr)
            break


if __name__ == "__main__":
    main()
