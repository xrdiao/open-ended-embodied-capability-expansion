"""Terrain-aware quasi-static stair gait for the Unitree G1."""
import os
os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"

import json
import math
import sys

import numpy as np


AXES = np.eye(3)
GRAVITY = np.array([0., 0., 9.81])
SOLE = np.array([.035, 0., -.035])
FEET = (6, 12)
TARGET_X = 3.4
TARGET_HALF_WIDTH = .75
STAND_TRANSITION = 1.1
FINAL_HOLD = 1.18
JOINTS = [
    *[side + "_" + joint + "_joint"
      for side in ("left", "right")
      for joint in ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")],
    "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint",
    *[side + "_" + joint + "_joint"
      for side in ("left", "right")
      for joint in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
                    "wrist_roll", "wrist_pitch", "wrist_yaw")],
]


def cross(a, b):
    return np.array([a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]])


def skew(a):
    x, y, z = a
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


def quaternion_matrix(quaternion):
    w, x, y, z = quaternion
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
        [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
        [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)],
    ])


def rotation(axis, angle):
    c, s = math.cos(angle), math.sin(angle)
    a = np.eye(3) * c
    a[axis, axis] = 1.
    j, k = (axis+1) % 3, (axis+2) % 3
    a[j, k], a[k, j] = -s, s
    return a


def upright_error(r):
    return .5*np.array([r[1, 2]-r[2, 1], r[2, 0]-r[0, 2], r[0, 1]-r[1, 0]])


def blend(t, duration):
    u = max(0., min(1., t / duration))
    return (u**3*(10+u*(-15+6*u)),
            30*u*u*(1-u)**2/duration,
            60*u*(1-u)*(1-2*u)/(duration*duration))


# Link data from the MuJoCo Menagerie 29-DOF G1 model.
# https://github.com/google-deepmind/mujoco_menagerie/blob/main/unitree_g1/g1.xml
# Principal inertias are approximated on the link axes.
class G1:
    def __init__(self):
        self.parent = [-1]
        self.axis_index = [0]
        self.offset = [[0, 0, 0]]
        self.fixed = [np.eye(3)]
        self.mass = [3.813]
        self.center = [[0, 0, -.07605]]
        self.inertia = [[.01055, .00931, .00792]]

        for side in (1, -1):
            chain = [
                (1, (0, .064452*side, -.1027), 0, 1.35,
                 (.002741, .047791*side, -.02606), (.00181, .00148, .00122)),
                (0, (0, .052*side, -.030465), -.1749, 1.52,
                 (.029812, -.001045*side, -.087934), (.00238, .00241, .00166)),
                (2, (.025001, 0, -.12412), 0, 1.702,
                 (-.057709, -.010981*side, -.15078), (.00735, .00718, .00201)),
                (1, (-.078273, .0021489*side, -.17734), .1749, 1.932,
                 (.005457, .003964*side, -.12074), (.0113, .0113, .0015)),
                (1, (0, -.000094445*side, -.30001), 0, .074,
                 (-.007269, 0, .011137), (.000014, .000014, .000012)),
                (0, (0, 0, -.017558), 0, .608,
                 (.026505, 0, -.016425), (.00024, .00160, .00166)),
            ]
            parent = 0
            for axis, offset, pitch, mass, center, inertia in chain:
                parent = self.add(parent, axis, offset, rotation(1, pitch), mass, center, inertia)

        waist = [
            (2, (0, 0, 0), .214, (.003494, .000233, .018034), (.00013, .00012, .00012)),
            (0, (-.0039635, 0, .044), .086, (0, .000023, 0), (.000008, .000007, .000006)),
            (1, (0, 0, 0), 7.818, (.002032, .000340, .184568), (.122, .110, .028)),
        ]
        parent = 0
        for axis, offset, mass, center, inertia in waist:
            parent = self.add(parent, axis, offset, np.eye(3), mass, center, inertia)
        torso = parent

        for side in (1, -1):
            arm = [
                (1, (.0039563, .10022*side, .24778), .2793*side, .718,
                 (0, .035892*side, -.011628), (.00045, .00043, .00042)),
                (0, (0, .038*side, -.013831), -.2793*side, .643,
                 (-.000227, .00727*side, -.063243), (.00069, .00062, .00039)),
                (2, (0, .00624*side, -.1032), 0, .734,
                 (.010773, -.002949*side, -.072009), (.00106, .00103, .00040)),
                (1, (.015783, 0, -.080518), 0, .600,
                 (.064956, .004454*side, -.010062), (.00029, .00042, .00042)),
                (0, (.1, .00188791*side, -.01), 0, .085445,
                 (.017139, .000538*side, 0), (.00004, .00005, .00005)),
                (1, (.038, 0, 0), 0, .48405,
                 (.023, -.001117*side, -.001117), (.00017, .00043, .00043)),
                (2, (.046, 0, 0), 0, .254576,
                 (.070824, .000192*side, .001617), (.00015, .00056, .00065)),
            ]
            parent = torso
            for axis, offset, roll, mass, center, inertia in arm:
                parent = self.add(parent, axis, offset, rotation(0, roll), mass, center, inertia)

        self.offset = np.array(self.offset)
        self.center = np.array(self.center)
        self.mass = np.array(self.mass)
        self.total_mass = self.mass.sum()
        self.inertia = np.array(self.inertia)
        self.position = np.zeros((30, 3))
        self.rotation = np.zeros((30, 3, 3))
        self.delta = np.zeros((30, 3))
        self.axis = np.zeros((30, 3))
        self.vel = np.zeros((30, 3))
        self.omega = np.zeros((30, 3))
        self.linear_bias = np.zeros((30, 3))
        self.angular_bias = np.zeros((30, 3))

    def add(self, parent, axis, offset, fixed, mass, center, inertia):
        idx = len(self.parent)
        self.parent.append(parent)
        self.axis_index.append(axis)
        self.offset.append(offset)
        self.fixed.append(fixed)
        self.mass.append(mass)
        self.center.append(center)
        self.inertia.append(inertia)
        return idx

    def update(self, q, v):
        self.position[0] = q[:3]
        self.rotation[0] = quaternion_matrix(q[3:7])
        self.vel[0] = v[:3]
        self.omega[0] = self.rotation[0] @ v[3:6]
        for i in range(1, 30):
            p = self.parent[i]
            j = self.axis_index[i]
            r = self.rotation[p] @ self.offset[i]
            pre = self.rotation[p] @ self.fixed[i]
            axis = pre[:, j]
            wp = self.omega[p]
            dv = cross(wp, r)
            self.delta[i] = r
            self.position[i] = self.position[p] + r
            self.axis[i] = axis
            self.rotation[i] = pre @ rotation(j, q[i+6])
            self.vel[i] = self.vel[p] + dv
            self.omega[i] = wp + v[i+5]*axis
            self.linear_bias[i] = self.linear_bias[p] + cross(self.angular_bias[p], r) + cross(wp, dv)
            self.angular_bias[i] = self.angular_bias[p] + cross(wp, axis)*v[i+5]

        self.center_delta = (self.rotation @ self.center[:, :, None])[:, :, 0]
        self.center_position = self.position + self.center_delta
        self.com = self.mass @ self.center_position / self.total_mass
        cm_vel = self.vel + np.cross(self.omega, self.center_delta)
        self.com_vel = self.mass @ cm_vel / self.total_mass

    def foot(self, side):
        i = FEET[side]
        d = self.rotation[i] @ SOLE
        xyz = self.position[i] + d
        jac = np.empty((6, 6))
        ax = self.axis[i-5:i+1]
        jac[:3] = np.cross(ax, xyz-self.position[i-5:i+1]).T
        jac[3:] = ax.T
        velocity = self.vel[i] + cross(self.omega[i], d)
        bias = self.linear_bias[i] + cross(self.angular_bias[i], d)
        bias += cross(self.omega[i], cross(self.omega[i], d))
        return xyz, velocity, jac, bias

    def inverse_dynamics(self, base_linear, base_angular, joint_acc):
        linear = np.empty_like(self.vel)
        angular = np.empty_like(self.omega)
        linear[0] = base_linear + GRAVITY
        angular[0] = base_angular
        for i in range(1, 30):
            p = self.parent[i]
            linear[i] = (linear[p] + cross(angular[p], self.delta[i])
                         + cross(self.omega[p], cross(self.omega[p], self.delta[i])))
            angular[i] = (angular[p] + self.axis[i]*joint_acc[i-1]
                          + self.angular_bias[i]-self.angular_bias[p])

        accel = (linear + np.cross(angular, self.center_delta)
                 + np.cross(self.omega, np.cross(self.omega, self.center_delta)))
        force = self.mass[:, None]*accel
        body_angular = (self.rotation.transpose(0, 2, 1) @ angular[:, :, None])[:, :, 0]
        body_omega = (self.rotation.transpose(0, 2, 1) @ self.omega[:, :, None])[:, :, 0]
        gyro = np.cross(body_omega, self.inertia*body_omega)
        moment = ((self.rotation @ (self.inertia*body_angular+gyro)[:, :, None])[:, :, 0]
                  + np.cross(self.center_delta, force))
        torque = np.empty(29)
        for i in range(29, 0, -1):
            p = self.parent[i]
            torque[i-1] = self.axis[i] @ moment[i]
            force[p] += force[i]
            moment[p] += moment[i] + cross(self.delta[i], force[i])

        return force[0], moment[0], torque + .01*joint_acc


class Gait:
    def __init__(self, state, model, feet):
        self.stairs = sorted((float(x), float(z)) for x, z in state["terrain"])
        self.anchors = np.array([foot[0] for foot in feet])
        self.lane = self.anchors[:, 1] * .86
        self.targets = self.footholds()
        self.step = 0
        self.phase = "settle"
        self.start = state["t"]
        self.body = np.r_[model.com[:2], model.position[0, 2], 0.]
        self.body_from = self.body.copy()
        self.body_to = np.r_[self.anchors.mean(axis=0)[:2], .704, 0.]
        self.finish_since = None
        print(f"Planned {len(self.targets)} foot placements", file=sys.stderr, flush=True)

    def footholds(self):
        first = self.stairs[0][0]
        start = float(self.anchors[:, 0].mean())
        before = first-.18
        n = max(1, math.ceil((before-start)/.24))
        pairs = [(start+(before-start)*i/n, start+(before-start)*i/n, 0.)
                 for i in range(1, n+1)]
        for i, (edge, height) in enumerate(self.stairs):
            lead = edge+.125
            trailing = edge+.177
            if i+1 < len(self.stairs):
                next_edge = self.stairs[i+1][0]
                # Place the rear foot farther along long treads so that
                # the next transfer stays within the reach of both legs.
                trailing = min(next_edge-.145, max(trailing, next_edge+.125-.326))
            pairs.append((lead, trailing, height))
        top = self.stairs[-1][1]
        x = pairs[-1][1]
        stop = max(3.64, x+.08)
        n = max(1, math.ceil((stop-x)/.24))
        pairs.extend((x+(stop-x)*i/n, x+(stop-x)*i/n, top) for i in range(1, n+1))
        return [(side, np.array([pair[side], self.lane[side], pair[2]]))
                for pair in pairs for side in (0, 1)]

    def change(self, phase, t):
        self.phase = phase
        self.start = t
        self.body_from = self.body.copy()

    def reference(self, t, feet):
        elapsed = t-self.start
        if self.phase == "settle" and elapsed >= 1.35:
            self.change("shift", t)
        elif self.phase == "shift" and elapsed >= 2.45:
            side, target = self.targets[self.step]
            self.swing_from = feet[side][0].copy()
            self.swing_scale = 1.65 if target[2]-self.swing_from[2] > .02 else 1.
            self.swing_body_lift = .052 if self.anchors[1-side, 2]-self.swing_from[2] > .025 else 0.
            self.change("swing", t)
        elif self.phase == "swing" and elapsed >= 1.16*self.swing_scale:
            side, target = self.targets[self.step]
            self.anchors[side, :2] = feet[side][0][:2]
            self.anchors[side, 2] = target[2]
            self.change("land", t)
        elif self.phase == "land" and elapsed >= .20:
            self.step += 1
            self.change("stand" if self.step == len(self.targets) else "shift", t)

        elapsed = t-self.start
        swing = None
        foot_ref = None
        if self.phase == "settle":
            duration = 1.35
        elif self.phase == "stand":
            duration = STAND_TRANSITION
            self.body_to = np.r_[self.anchors.mean(axis=0)[:2], self.anchors[0, 2]+.765, 0.]
        else:
            side, target = self.targets[self.step]
            stance = self.anchors[1-side]
            if self.phase == "shift":
                old = self.anchors[side]
                support_xy = stance[:2].copy()
                support_xy[1] -= math.copysign(.012, stance[1])
                ground = min(old[2], stance[2], target[2])
                if stance[2]-old[2] > .02:
                    support_xy[0] -= .024
                    support_xy[1] += math.copysign(.013, stance[1])
                    reach = stance[0]-old[0]
                    body_height = .685-.42*max(0., reach-.30)
                elif target[2]-stance[2] > .02:
                    support_xy[0] += .017
                    body_height = .677
                else:
                    body_height = .704
                lean = -math.copysign(.30, stance[1]) if stance[2] > .02 else 0.
                self.body_to = np.r_[support_xy, ground+body_height, lean]
                duration = 2.15
            else:
                duration = 1.
                self.body_to = self.body_from
            if self.phase == "swing":
                swing = side
                foot_ref = self.swing_trajectory(elapsed/self.swing_scale, target, side)
        s, ds, dds = blend(elapsed, duration)
        delta = self.body_to-self.body_from
        self.body = self.body_from+s*delta
        vel = ds*delta
        accel = dds*delta
        if self.phase == "swing":
            rise, rise_v, rise_a = blend(elapsed-.09, .72)
            self.body[2] += self.swing_body_lift*rise
            vel[2] += self.swing_body_lift*rise_v
            accel[2] += self.swing_body_lift*rise_a
        return self.body, vel, accel, swing, foot_ref, self.anchors

    def swing_trajectory(self, t, target, side):
        start = self.swing_from
        xyz = start.copy()
        v = np.zeros(3)
        a = np.zeros(3)
        top = max(start[2], target[2])+.072
        x, dx, ddx = blend(t-.23, .57)
        xyz[:2] += (target[:2]-start[:2])*x
        v[:2] = (target[:2]-start[:2])*dx
        a[:2] = (target[:2]-start[:2])*ddx
        if t < .34:
            z0, z1 = start[2], top
            s, ds, dds = blend(t, .34)
        else:
            z0, z1 = top, target[2]-.003
            s, ds, dds = blend(t-.72, .42)
        xyz[2] = z0+(z1-z0)*s
        v[2] = (z1-z0)*ds
        a[2] = (z1-z0)*dds
        if t < .60:
            tilt, tilt_rate, tilt_acc = blend(t-.11, .25)
        else:
            s, ds, dds = blend(t-.69, .36)
            tilt, tilt_rate, tilt_acc = 1.-s, -ds, -dds
        rise = target[2]-start[2]
        pitch = .32 if rise > .025 else .13
        roll = .125 if side == 0 else -.125
        orient = rotation(1, pitch*tilt) @ rotation(0, roll*tilt)
        angular_v = tilt_rate * np.array([roll, pitch, 0.])
        angular_a = tilt_acc * np.array([roll, pitch, 0.])
        scale = self.swing_scale
        return xyz, v/scale, a/(scale*scale), orient, angular_v/scale, angular_a/(scale*scale)


def distribute_wrenches(model, feet, force, moment, swing):
    positions = np.array([foot[0] for foot in feet])
    root = model.position[0]
    if swing is None:
        side_vector = positions[0]-positions[1]
        residual = moment-cross(positions[1]-root, force)
        direction = cross(side_vector, force)
        weight = np.array([1., .22, .03])
        alpha = float(np.clip(np.dot(direction*weight, residual) /
                              max(1., np.dot(direction*weight, direction)), .015, .985))
    else:
        alpha = float(swing == 1)
    fractions = np.array([alpha, 1.-alpha])
    remainder = moment - cross(fractions @ positions - root, force)
    normal = max(0., force[2])
    moment_limit = normal*np.array([.025, .077, .032])
    remainder = np.clip(remainder, -moment_limit, moment_limit)
    return [(w*force, w*remainder) for w in fractions]


def controller(model, feet, q, v, arm_target, reference):
    body, body_v, body_a, swing, foot_reference, anchors = reference
    sensed_body = np.r_[model.com[:2], q[2]]
    sensed_v = np.r_[model.com_vel[:2], v[2]]
    base_a = body_a[:3] + np.array([28., 36., 75.])*(body[:3]-sensed_body)
    base_a += np.array([10., 11., 16.])*(body_v[:3]-sensed_v)
    base_a = np.clip(base_a, [-4., -4., -6.], [4., 4., 6.])
    base_alpha = np.clip(83.*upright_error(model.rotation[0])-15.*model.omega[0], -28., 28.)
    joint_acc = np.zeros(29)
    arm_reference = arm_target.copy()
    arm_reference[1] += body[3]
    joint_acc[12:] = np.clip(125.*(arm_reference-q[19:])-20.*v[18:], -60., 60.)
    joint_acc[13] += body_a[3] + 20.*body_v[3]

    sensitivity = np.empty((12, 2))
    for side, (xyz, velocity, jac, bias) in enumerate(feet):
        i = FEET[side]
        desired = np.zeros(6)
        if side == swing:
            ref_pos, ref_v, ref_acc, ref_rot, ref_omega, ref_alpha = foot_reference
            desired[:3] = np.clip(ref_acc + 175.*(ref_pos-xyz) + 23.*(ref_v-velocity), -20., 20.)
            angular_error = ref_rot @ upright_error(ref_rot.T @ model.rotation[i])
            desired[3:] = np.clip(ref_alpha+110.*angular_error+17.*(ref_omega-model.omega[i]), -34., 34.)
        else:
            ground = anchors[side].copy()
            ground[2] -= .004
            desired[:3] = np.clip(70.*(ground-xyz)-9.*velocity, -2.5, 2.5)
            desired[3:] = np.clip(65.*upright_error(model.rotation[i])-9.*model.omega[i], -8., 8.)
        lin_rhs = desired[:3]-bias-base_a-cross(base_alpha, xyz-q[:3])
        ang_rhs = desired[3:]-model.angular_bias[i]-base_alpha
        rhs = np.r_[lin_rhs, .28*ang_rhs]
        jac[3:] *= .28
        inverse = np.linalg.solve(jac @ jac.T + .012**2*np.eye(6), jac).T
        jac[3:] /= .28
        sol = inverse @ rhs
        joint_acc[i-6:i] = np.clip(sol, -90., 90.)
        sensitivity[i-6:i] = -inverse[:, :2]

    force, moment, torque = model.inverse_dynamics(base_a, base_alpha, joint_acc)
    if swing is not None:
        # Account for the swing leg's effect on whole-body acceleration and
        # keep the required roll and pitch moments inside the support sole.
        ramp = np.zeros(29)
        delta_wrench = np.empty((6, 2))
        for dim in range(2):
            ramp[:12] = sensitivity[:, dim]
            f, m, _ = model.inverse_dynamics(base_a+AXES[dim], base_alpha, joint_acc+ramp)
            delta_wrench[:, dim] = np.r_[f-force, m-moment]
        accel_error = base_a[:2] - force[:2]/model.total_mass
        adjustment = np.linalg.solve(delta_wrench[:2]/model.total_mass, accel_error)
        adjustment = np.clip(adjustment, -.95, .95)
        f = force + delta_wrench[:3] @ adjustment
        m = moment + delta_wrench[3:] @ adjustment
        radius = feet[1-swing][0]-q[:3]
        sole_moment = (m-cross(radius, f))[:2]
        sole_limit = np.array([.027, .072])*max(0., f[2])
        excess = sole_moment - np.clip(sole_moment, -sole_limit, sole_limit)
        if np.max(np.abs(excess)) > .2:
            moment_matrix = (delta_wrench[3:]-skew(radius) @ delta_wrench[:3])[:2]
            adjustment -= np.clip(np.linalg.solve(moment_matrix, excess), -1.8, 1.8)
        base_a[:2] += adjustment
        joint_acc[:12] += sensitivity @ adjustment
        joint_acc[:12] = np.clip(joint_acc[:12], -90., 90.)
        force, moment, torque = model.inverse_dynamics(base_a, base_alpha, joint_acc)
    wrenches = distribute_wrenches(model, feet, force, moment, swing)
    for side, (f, m) in enumerate(wrenches):
        i = FEET[side]
        torque[i-6:i] -= feet[side][2].T @ np.r_[f, m]
    return torque


def main():
    model = G1()
    gait = None
    for line in sys.stdin:
        state = json.loads(line)
        t = state["t"]
        if gait is None:
            indices = np.array([state["joints"].index(name) for name in JOINTS])
            order = np.argsort(indices)
            bounds = np.array(state["bounds"])
        q = np.r_[state["q"][:7], np.asarray(state["q"][7:])[indices]]
        v = np.r_[state["v"][:6], np.asarray(state["v"][6:])[indices]]
        model.update(q, v)
        feet = [model.foot(side) for side in range(2)]
        if gait is None:
            gait = Gait(state, model, feet)
            arm_target = q[19:].copy()
        reference = gait.reference(t, feet)
        torque = controller(model, feet, q, v, arm_target, reference)
        position = q[:3].tolist()
        x, y, z = position
        roll, pitch, _ = upright_error(model.rotation[0])
        tilt = max(abs(roll), abs(pitch))
        top_edge, top_height = gait.stairs[-1]

        settled = gait.phase == "stand" and t-gait.start >= STAND_TRANSITION
        in_goal = x >= TARGET_X and abs(y) <= TARGET_HALF_WIDTH and z >= top_height+.62
        still = np.linalg.norm(v[:3]) < .045 and np.linalg.norm(v[3:6]) < .15
        feet_on_top = all(
            sole[0] > top_edge+.095 and abs(sole[2]-top_height) < .015
            and np.linalg.norm(velocity) < .045
            for sole, velocity, _, _ in feet
        )
        if settled and in_goal and still and feet_on_top and tilt < .13:
            if gait.finish_since is None:
                gait.finish_since = t
            stable_seconds = t-gait.finish_since
            if stable_seconds+1e-9 >= FINAL_HOLD:
                print(f"complete t={t:.2f} x={x:.4f} y={y:.4f} z={z:.4f} "
                      f"stable={stable_seconds:.2f}", file=sys.stderr, flush=True)
                print(json.dumps({"done": {"success": True, "position_m": position,
                                           "sim_seconds": t, "stable_seconds": stable_seconds}}),
                      flush=True)
                break
        else:
            gait.finish_since = None

        if round(t*50) % 500 == 0:
            print(f"t={t:.2f} phase={gait.phase} step={gait.step} "
                  f"x={x:.3f} y={y:.3f} z={z:.3f}", file=sys.stderr)
        if t >= 175 or z < .39 or tilt > .67:
            reason = "time_limit" if t >= 175 else "loss_of_balance"
            print(f"stopped t={t:.2f} reason={reason} phase={gait.phase} step={gait.step}",
                  file=sys.stderr, flush=True)
            print(json.dumps({"done": {"success": False, "reason": reason,
                                       "position_m": position, "sim_seconds": t,
                                       "phase": gait.phase, "step": gait.step}}), flush=True)
            break
        torque = np.clip(torque[order], bounds[:, 0], bounds[:, 1])
        print(json.dumps({"torque": torque.tolist()}, separators=(",", ":")), flush=True)


if __name__ == "__main__":
    main()
