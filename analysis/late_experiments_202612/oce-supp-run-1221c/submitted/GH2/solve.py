"""Plan slow steps from the terrain profile and track them with joint torques."""

import json
import math
import os
import sys

os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"

import numpy as np

EYE = np.eye(3)
AXES = (1, 0, 2, 1, 1, 0)
GRAVITY = 9.81
SOLE = np.array([.035, 0., -.035])
COP_LIMIT = np.array([.069, .022])
ZEROS = np.zeros(3)

# Unitree's published G1 link offsets, masses and COM coordinates.
# https://github.com/unitreerobotics/unitree_mujoco/blob/main/unitree_robots/g1/g1_29dof.xml
LEG_NAMES = ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")
ARM_NAMES = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
             "wrist_roll", "wrist_pitch", "wrist_yaw")


def rotation(axis, angle):
    c, s = math.cos(angle), math.sin(angle)
    result = EYE.copy()
    a, b = (axis + 1) % 3, (axis + 2) % 3
    result[a, a] = result[b, b] = c
    result[b, a] = s
    result[a, b] = -s
    return result


def quaternion_matrix(quat):
    w, x, y, z = quat
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - w*z), 2 * (x*z + w*y)],
        [2 * (x*y + w*z), 1 - 2 * (x*x + z*z), 2 * (y*z - w*x)],
        [2 * (x*z - w*y), 2 * (y*z + w*x), 1 - 2 * (x*x + y*y)],
    ])


def cross(a, b):
    return np.array([a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]])


def cross_rows(a, b):
    return np.column_stack((a[:, 1]*b[:, 2]-a[:, 2]*b[:, 1],
                            a[:, 2]*b[:, 0]-a[:, 0]*b[:, 2],
                            a[:, 0]*b[:, 1]-a[:, 1]*b[:, 0]))


def orientation_error(matrix):
    return .5 * np.array([matrix[2, 1]-matrix[1, 2],
                          matrix[0, 2]-matrix[2, 0],
                          matrix[1, 0]-matrix[0, 1]])


def smoother(u):
    u = min(1., max(0., u))
    return u**3 * (10. + u * (-15. + 6.*u))


class G1:
    def __init__(self, joints):
        self.parent = [-1]
        self.pos = [ZEROS]
        self.pre = [EYE]
        self.axis = [-1]
        self.mass = [3.813]
        self.local_com = [np.array([0., 0., -.07605])]
        self.command_index = [-1]
        self.feet = []
        self.leg_ids = []
        self.joints = joints
        for side, sign in (("left", 1), ("right", -1)):
            p = 0
            ids = []
            specs = [
                ((0, .064452, -.1027), 0, 1.35, (.002741, .047791, -.02606)),
                ((0, .052, -.030465), -.17453, 1.52, (.029812, -.001045, -.087934)),
                ((.025001, 0, -.12412), 0, 1.702, (-.057709, -.010981, -.15078)),
                ((-.078273, .0021489, -.17734), .17453, 1.932, (.005457, .003964, -.12074)),
                ((0, -.000094445, -.30001), 0, .074, (-.007269, 0, .011137)),
                ((0, 0, -.017558), 0, .608, (.026505, 0, -.016425)),
            ]
            for name, axis, (pos, pitch, mass, com) in zip(LEG_NAMES, AXES, specs):
                p = self.add(p, side + "_" + name, pos, axis, rotation(1, pitch), mass, com, sign)
                ids.append(p)
            self.feet.append(p)
            self.leg_ids.append(np.array(ids))
        p = self.add(0, "waist_yaw", (0, 0, 0), 2, EYE, .244, (.003964, 0, .018769))
        p = self.add(p, "waist_roll", (-.0039635, 0, .035), 0, EYE, .047, (0, -.000236, .010111))
        torso = self.add(p, "waist_pitch", (0, 0, .019), 1, EYE, 9.598, (.00331658, .000261533, .179856))
        for side, sign in (("left", 1), ("right", -1)):
            p = torso
            specs = [
                ((.0039563, .10022, .23778), 1, .2793, .718, (0, .035892, -.011628)),
                ((0, .038, -.013831), 0, -.2793, .643, (-.000227, .00727, -.063243)),
                ((0, .00624, -.1032), 2, 0, .734, (.010773, -.002949, -.072009)),
                ((.015783, 0, -.080518), 1, 0, .6, (.064956, .004454, -.010062)),
                ((.1, .00188791, -.01), 0, 0, .085445, (.0171394, .000537591, 0)),
                ((.038, 0, 0), 1, 0, .48405, (.0229999, -.00111685, -.00111658)),
                ((.046, 0, 0), 2, 0, .254576, (.0708244, .000191745, .00161742)),
            ]
            for name, (pos, axis, roll, mass, com) in zip(ARM_NAMES, specs):
                p = self.add(p, side + "_" + name, pos, axis, rotation(0, sign * roll), mass, com, sign)
        self.mass = np.array(self.mass)
        self.inertia = make_inertias()
        self.total_mass = self.mass.sum()
        self.sub_mass = self.mass.copy()
        for j in range(len(self.mass)-1, 0, -1):
            self.sub_mass[self.parent[j]] += self.sub_mass[j]
        self.command_index = np.array(self.command_index[1:])
        n = len(self.mass)
        self.origin = np.empty((n, 3))
        self.rot = np.empty((n, 3, 3))
        self.world_axis = np.zeros((n, 3))
        self.moment = np.empty((n, 3))
        self.sole = np.empty((2, 3))

    def add(self, parent, name, pos, axis, pre, mass, com, sign=1):
        self.parent.append(parent)
        self.pos.append(np.array([pos[0], sign * pos[1], pos[2]]))
        self.pre.append(pre)
        self.axis.append(axis)
        self.mass.append(mass)
        self.local_com.append(np.array([com[0], sign * com[1], com[2]]))
        self.command_index.append(self.joints.index(name + "_joint"))
        return len(self.parent) - 1

    def update(self, q, v):
        self.origin[0] = q[:3]
        self.rot[0] = quaternion_matrix(q[3:7])
        self.omega = self.rot[0] @ v[3:6]
        angles = q[7:][self.command_index]
        self.joint_velocity = v[6:][self.command_index]
        self.moment[0] = self.mass[0] * (self.origin[0] + self.rot[0] @ self.local_com[0])
        for j, angle in enumerate(angles, 1):
            p = self.parent[j]
            self.origin[j] = self.origin[p] + self.rot[p] @ self.pos[j]
            base = self.rot[p] @ self.pre[j]
            axis = self.axis[j]
            self.world_axis[j] = base[:, axis]
            self.rot[j] = base @ rotation(axis, angle)
            self.moment[j] = self.mass[j] * (self.origin[j] + self.rot[j] @ self.local_com[j])
        for j in range(len(self.mass)-1, 0, -1):
            self.moment[self.parent[j]] += self.moment[j]
        lever = self.moment[1:] - self.sub_mass[1:, None] * self.origin[1:]
        com_jacobian = cross_rows(self.world_axis[1:], lever) / self.total_mass
        self.com_jacobian = com_jacobian
        self.com = self.moment[0] / self.total_mass
        self.com_velocity = v[:3] + cross(self.omega, self.com - q[:3]) + self.joint_velocity @ com_jacobian
        for i, foot in enumerate(self.feet):
            self.sole[i] = self.origin[foot] + self.rot[foot] @ SOLE

    def jacobian(self, i, point):
        ids = self.leg_ids[i]
        angular = self.world_axis[ids]
        linear = cross_rows(angular, point - self.origin[ids])
        return linear, angular


def footing_targets(stairs, start, end):
    """Divide flat sections into strides, with landings clear of risers."""
    safe_x, safe_z = start, 0.
    for edge, z in stairs:
        before = edge - .153
        if before > safe_x + .055:
            count = math.ceil((before - safe_x) / .21)
            for k in range(1, count + 1):
                yield safe_x + (before - safe_x) * k / count, safe_z
        safe_x, safe_z = edge + .109, z
        yield safe_x, safe_z
    count = max(0, math.ceil((end - safe_x) / .21))
    for k in range(1, count + 1):
        yield safe_x + (end - safe_x) * k / count, safe_z


class Walk:
    def __init__(self, robot, terrain):
        self.foot = robot.sole.copy()
        self.foot[:, 2] = 0.
        self.initial = robot.com.copy()
        self.height = self.initial[2] - .065
        self.top_x, self.top_z = terrain[-1]
        self.end_x = max(3.70, self.top_x + .38)
        self.waypoints = iter(footing_targets(terrain, self.foot[:, 0].mean(), self.end_x))
        self.support = 1
        self.swing = 0
        self.target = self.foot[0].copy()
        self.phase = "settle"
        self.time = 0.
        self.com_start = self.initial.copy()
        self.com_goal = self.initial.copy()
        self.com_goal[:2] = self.foot.mean(axis=0)[:2]
        self.com_goal[2] = self.height
        self.duration = 1.5
        self.base_y = np.array([.095, -.095]) + self.initial[1]
        self.stable = None
        self.waypoint = next(self.waypoints, None)

    def advance_phase(self, t, robot):
        self.time = t
        self.com_start = self.com_goal.copy()
        if self.phase in ("settle", "land"):
            if self.phase == "land":
                self.foot[self.swing] = self.target
                self.support, self.swing = self.swing, self.support
            if self.waypoint is None:
                self.phase = "hold"
                self.com_goal[:2] = self.foot.mean(axis=0)[:2]
                self.com_goal[2] = self.height + self.top_z
                self.duration = 1.5
                return
            x, z = self.waypoint
            if abs(self.foot[self.swing, 0] - x) < .015:
                self.support, self.swing = self.swing, self.support
            self.target = np.array([x, self.base_y[self.swing], z])
            self.phase = "shift"
            self.duration = 2.04
            self.com_goal = self.foot[self.support].copy()
            self.com_goal[1] = .9 * self.foot[self.support, 1] + .1 * self.base_y.mean()
            # Keep the body low while the trailing foot is still on the
            # lower tread. The subsequent swing raises it over the stance foot.
            self.com_goal[2] = self.height + min(self.foot[:, 2])
        elif self.phase == "shift":
            self.phase = "swing"
            self.duration = 1.36
            self.swing_start = robot.sole[self.swing].copy()
            self.com_goal[2] = self.height + self.foot[self.support, 2]
        elif self.phase == "swing":
            self.phase = "land"
            self.duration = .38
            if abs(self.foot[self.support, 0] - self.target[0]) < .015:
                self.waypoint = next(self.waypoints, None)

    def trajectory(self, t, robot):
        if self.phase != "hold" and t - self.time >= self.duration - 1e-5:
            self.advance_phase(t, robot)
        u = min(1., (t - self.time) / self.duration)
        s = smoother(u)
        com_delta = self.com_goal - self.com_start
        com_ref = self.com_start + s * com_delta
        com_vel = (30*u*u*(1-u)**2/self.duration) * com_delta
        com_acc = (60*u*(1-u)*(1-2*u)/self.duration**2) * com_delta
        foot_ref = None
        if self.phase == "swing":
            foot_ref = self.swing_path(t)
        elif self.phase == "land":
            foot_ref = self.target.copy()
            foot_ref[2] -= .008
        return com_ref, com_vel, com_acc, foot_ref, s


    def swing_path(self, t):
        u = min(1., max(0., (t-self.time) / self.duration))
        ref = self.swing_start + smoother((u-.19)/.53) * (self.target-self.swing_start)
        apex = max(self.swing_start[2], self.target[2]) + .080
        if u < .39:
            ref[2] = self.swing_start[2] + (apex-self.swing_start[2]) * smoother(u/.39)
        elif u < .68:
            ref[2] = apex
        else:
            ref[2] = apex + (self.target[2]-.007-apex) * smoother((u-.68)/.32)
        return ref


def contact_torques(robot, walk, force, moment, single_support, blend):
    centers = robot.sole.copy()
    centers[:, 2] = walk.foot[:, 2]
    if walk.phase == "land":
        centers[walk.swing, 2] = walk.target[2]
    # Split the required force across the supported soles and keep the
    # inferred center of pressure inside the modeled foot contact area.
    if single_support:
        weight = float(walk.support == 1)
    else:
        separation = centers[1, :2] - centers[0, :2]
        dz = centers[:, 2].mean() - robot.com[2]
        desired_cop = robot.com[:2] + (dz*force[:2] + np.array([-moment[1], moment[0]])) / force[2]
        weight = np.clip((desired_cop-centers[0,:2]) @ separation / max(.004, separation @ separation), 0., 1.)
        if walk.phase == "land":
            weight = (1.-blend) * float(walk.support == 1) + blend * weight
    weights = np.array([1.-weight, weight])
    center = weights @ centers
    z_delta = center[2] - robot.com[2]
    cop = robot.com[:2] + (z_delta*force[:2] + np.array([-moment[1], moment[0]])) / force[2]
    torques = np.empty((2, 6))
    for i in range(2):
        p = centers[i].copy()
        local_offset = np.clip(cop - center[:2], -COP_LIMIT, COP_LIMIT)
        p[:2] += local_offset
        linear, angular = robot.jacobian(i, p)
        torques[i] = -weights[i] * (linear @ force + angular[:, 2] * moment[2])
    return torques


# Principal moments and orientations from the public G1 description.
INERTIA_DATA = [
    ((.010549, .0093089, .0079184), (1, 0, -.000399, 0)),
    ((.00181517, .00153422, .00116212), (.954862, .293964, .0302556, .030122)),
    ((.00254986, .00241169, .00148755), (.977808, -.00001971, .205576, -.0403793)),
    ((.00776166, .00717575, .00160139), (.600598, .15832, .223482, .751181)),
    ((.0113804, .0112778, .00146458), (.923418, -.0327699, .0158246, .382067)),
    ((.0000189, .0000140805, .0000069195), (.603053, .369225, .369225, .603053)),
    ((.00167218, .0016161, .000217621), (-.000481092, .728482, -.000618967, .685065)),
]
TORSO_INERTIA = [
    ((.000158561, .000124229, .0000967669), (-.0178291, .628464, .0282471, .777121)),
    ((.000007515, .000006402, .000003984), (.99979, .020492, 0, 0)),
    ((.12407, .111951, .0325382), (.999831, .000376204, .0179895, -.00377704)),
]
ARM_INERTIA = [
    ((.000465864, .000432842, .000406394), (.654152, .0130458, -.326267, .68225)),
    ((.000691311, .000618011, .000388977), (.701256, -.0196223, -.00710317, .712604)),
    ((.00106187, .00103217, .000400661), (.716879, -.0964829, -.0679942, .687134)),
    ((.000443035, .000421612, .000259353), (.541765, .636132, .388821, .388129)),
    ((.0000548211, .0000496646, .0000357798), (.575338, .411667, -.574906, .411094)),
    ((.000430353, .000429873, .000164648), (.249998, .661363, .293036, .643608)),
    ((.000646113, .000559993, .000147566), (.510571, .526295, .468078, .493188)),
]


def make_inertias():
    def make(data, mirror=False):
        result = []
        reflection = np.diag([1., -1., 1.])
        for diag, quat in data:
            orient = quaternion_matrix(quat)
            I = (orient * np.array(diag)) @ orient.T
            result.append(reflection @ I @ reflection if mirror else I)
        return result
    return np.array(make(INERTIA_DATA) + make(INERTIA_DATA[1:], True)
                    + make(TORSO_INERTIA) + make(ARM_INERTIA) + make(ARM_INERTIA, True))


def link_motion(robot, root_v):
    n = len(robot.parent)
    v = np.zeros((n, 3))
    w = np.zeros((n, 3))
    a = np.zeros((n, 3))
    alpha = np.zeros((n, 3))
    v[0], w[0] = root_v, robot.omega
    offset = robot.origin - robot.origin[robot.parent]
    relative_w = robot.world_axis[1:] * robot.joint_velocity[:, None]
    for j, p in enumerate(robot.parent[1:], 1):
        relative_v = cross(w[p], offset[j])
        v[j] = v[p] + relative_v
        w[j] = w[p] + relative_w[j-1]
        a[j] = a[p] + cross(alpha[p], offset[j]) + cross(w[p], relative_v)
        alpha[j] = alpha[p] + cross(w[p], relative_w[j-1])
    com_offset = np.einsum('ijk,ik->ij', robot.rot, robot.local_com)
    com_bias = a + cross_rows(alpha, com_offset) + cross_rows(w, cross_rows(w, com_offset))
    return v, w, a, alpha, offset, com_offset, com_bias


def inverse_dynamics(robot, motion, linear, angular, joint_acc):
    _, w, _, alpha_bias, offset, com_offset, com_bias = motion
    a = np.empty_like(w)
    alpha = np.empty_like(w)
    a[0], alpha[0] = linear, angular
    for j, p in enumerate(robot.parent[1:], 1):
        a[j] = a[p] + cross(alpha[p], offset[j])
        alpha[j] = alpha[p] + robot.world_axis[j] * joint_acc[j-1]
    com_acc = a + cross_rows(alpha, com_offset) + com_bias
    alpha += alpha_bias
    forces = robot.mass[:, None] * (com_acc + np.array([0., 0., GRAVITY]))
    I = robot.rot @ robot.inertia @ np.swapaxes(robot.rot, 1, 2)
    inertia_w = np.einsum('ijk,ik->ij', I, w)
    moments = np.einsum('ijk,ik->ij', I, alpha) + cross_rows(w, inertia_w) + cross_rows(com_offset, forces)
    for j in range(len(w)-1, 0, -1):
        p = robot.parent[j]
        moments[p] += moments[j] + cross(offset[j], forces[j])
        forces[p] += forces[j]
    joint_torque = np.einsum('ij,ij->i', robot.world_axis[1:], moments[1:])
    joint_torque += .01 * joint_acc + .05 * robot.joint_velocity
    com_moment = moments[0] - cross(robot.com - robot.origin[0], forces[0])
    return joint_torque, forces[0], com_moment


def desired_leg_motion(robot, walk, motion, i, root_angular, foot_ref, t):
    origin_v, angular_v, origin_bias, angular_bias, _, _, _ = motion
    foot = robot.feet[i]
    p = robot.sole[i]
    r = p - robot.origin[foot]
    foot_velocity = origin_v[foot] + cross(angular_v[foot], r)
    foot_bias = origin_bias[foot] + cross(angular_bias[foot], r) + cross(angular_v[foot], cross(angular_v[foot], r))
    rot_error = orientation_error(robot.rot[foot])
    if i == walk.swing and foot_ref is not None and walk.phase == "swing":
        dt = .006
        before = walk.swing_path(t - dt)
        after = walk.swing_path(t + dt)
        reference_v = (after - before) / (2*dt)
        reference_a = (after + before - 2*foot_ref) / dt**2
        linear_goal = reference_a + 120. * (foot_ref-p) + 21. * (reference_v-foot_velocity)
        rotation_goal = -100. * rot_error - 18. * angular_v[foot]
    else:
        anchor = walk.foot[i] if i != walk.swing or foot_ref is None else foot_ref
        position_error = anchor - p
        position_error = position_error.copy()
        position_error[2] -= .003
        linear_goal = np.clip(np.array([30., 30., 78.]) * position_error, -.9, .9) - 12. * foot_velocity
        rotation_goal = -40. * rot_error - 10. * angular_v[foot]
    goal = np.r_[linear_goal - foot_bias - cross(root_angular, p-robot.origin[0]),
                 .24 * (rotation_goal - root_angular - angular_bias[foot])]
    jac, axes = robot.jacobian(i, p)
    matrix = np.vstack((jac.T, .24 * axes.T))
    inverse = np.linalg.solve(matrix.T @ matrix + .00035 * np.eye(6), matrix.T)
    return inverse @ goal, -inverse[:, :3]


def control(robot, walk, t, v, q, neutral):
    com_ref, com_vel, com_acc, foot_ref, blend = walk.trajectory(t, robot)
    motion = link_motion(robot, v[:3])
    acceleration = (com_acc + np.array([34., 38., 86.]) * (com_ref-robot.com)
                    + np.array([12., 13., 17.5]) * (com_vel-robot.com_velocity))
    acceleration = np.clip(acceleration, [-3.5, -3.5, -5.], [3.5, 3.5, 6.])
    angular = (-np.array([70., 70., 38.]) * orientation_error(robot.rot[0])
               - np.array([17., 17., 10.]) * robot.omega)
    angular = np.clip(angular, -24., 24.)
    fixed = np.zeros(len(robot.joint_velocity))
    mapping = np.zeros((len(fixed), 3))
    # Each leg's acceleration is affine in the requested pelvis translation.
    for i in range(2):
        idx = robot.leg_ids[i] - 1
        fixed[idx], mapping[idx] = desired_leg_motion(robot, walk, motion, i, angular, foot_ref, t)
    fixed[12:] = 90. * (neutral[12:] - q[7:][robot.command_index][12:]) - 15. * robot.joint_velocity[12:]
    # Solve for the pelvis acceleration that produces the desired COM motion.
    known_accel = (robot.mass @ motion[-1]) / robot.total_mass + cross(angular, robot.com-robot.origin[0])
    linear = np.linalg.solve(EYE + robot.com_jacobian.T @ mapping,
                             acceleration - known_accel - fixed @ robot.com_jacobian)
    joint_acc = np.clip(fixed + mapping @ linear, -125., 125.)
    torque, force, moment = inverse_dynamics(robot, motion, linear, angular, joint_acc)
    force[2] = max(force[2], .35 * robot.total_mass * GRAVITY)
    stance = contact_torques(robot, walk, force, moment, walk.phase == "swing", blend)
    for i in range(2):
        torque[robot.leg_ids[i]-1] += stance[i]
    return torque


def emit(command):
    print(json.dumps(command, separators=(",", ":"), allow_nan=False), flush=True)


def report(status, time, position, stable, reason=None):
    result = {
        "status": status,
        "position_m": position.tolist(),
        "simulation_seconds": round(float(time), 3),
        "stable_seconds": round(float(stable), 3),
    }
    if reason is not None:
        result["reason"] = reason
    print(json.dumps(result, separators=(",", ":")), file=sys.stderr, flush=True)
    emit({"done": result})


def is_standing(robot, walk, t, q, v):
    x, y, z = q[:3]
    return (
        walk.phase == "hold"
        and t - walk.time >= walk.duration
        and 3.4 <= x <= 8.65
        and abs(y) <= .75
        and z >= walk.top_z + .60
        and robot.rot[0, 2, 2] >= .97
        and np.all(robot.sole[:, 0] >= walk.top_x + .085)
        and np.all(np.abs(robot.sole[:, 2] - walk.top_z) <= .018)
        and np.linalg.norm(v[:3]) <= .055
        and np.linalg.norm(v[3:6]) <= .14
        and np.max(np.abs(robot.joint_velocity[:12])) <= .22
    )


def main():
    robot = None
    last_log = -10.
    for line in sys.stdin:
        state = json.loads(line)
        t, q, v = state["t"], np.array(state["q"]), np.array(state["v"])
        if robot is None:
            robot = G1(state["joints"])
            robot.update(q, v)
            walk = Walk(robot, sorted(state["terrain"]))
            neutral = q[7:][robot.command_index].copy()
            bounds = np.array(state["bounds"])
        else:
            robot.update(q, v)

        torque = control(robot, walk, t, v, q, neutral)
        x, y, z = q[:3]
        if t - last_log >= 8.:
            print(f"{t:.2f}s {walk.phase} x={x:.3f} y={y:.3f} z={z:.3f}", file=sys.stderr)
            last_log = t

        if is_standing(robot, walk, t, q, v):
            if walk.stable is None:
                walk.stable = t
            if t - walk.stable >= 1.24 - 1e-6:
                report("success", t, q[:3], t - walk.stable)
                return
        else:
            walk.stable = None

        reason = None
        if t >= 178.:
            reason = "time_limit"
        elif robot.rot[0, 2, 2] < .72:
            reason = "posture_limit"
        elif abs(y) > 1.70 or x > 8.70:
            reason = "course_boundary"
        if reason is not None:
            report("incomplete", t, q[:3], 0., reason)
            return

        command = np.empty_like(torque)
        command[robot.command_index] = torque
        emit({"torque": np.clip(command, bounds[:, 0], bounds[:, 1]).tolist()})


if __name__ == "__main__":
    main()
