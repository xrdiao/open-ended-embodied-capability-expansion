"""Track the reference dance with contact-aware whole-body torque control."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"

import sys
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.interpolate import CubicSpline, PchipInterpolator
from scipy.ndimage import convolve1d
from scipy.spatial.transform import Rotation

from g1 import send, states
from g1_model import model_for_control

DT = .002
TORQUE_LIMIT = np.array([88, 139, 88, 139, 50, 50]*2 + [88, 50, 50]
                        + [25, 25, 25, 25, 25, 5, 5]*2)
SWINGS = ((1.2, 1.8, 0), (2.2, 2.8, 1), (3.2, 3.8, 0),
          (4.2, 4.8, 1), (5.2, 5.8, 1), (6.2, 6.8, 0),
          (7.2, 7.8, 1), (8.2, 8.8, 0))
MIN_END_TIME = 13.0
MAX_END_TIME = 19.0
STANDING_WINDOW = 1.5
STARTUP_HIP_ROLL = -.065


def eased_fraction(value):
    u = np.clip(value, 0, 1)
    return u*u*(3-2*u)


def pressure_schedule(times, nominal, baseline, feet):
    """Find a smooth support-feasible lateral center of pressure."""
    lower = np.maximum(np.min(feet, axis=1)-.015, baseline-.10)
    upper = np.minimum(np.max(feet, axis=1)+.015, baseline+.10)
    for start, end, swing in SWINGS:
        phase = (times >= start-.018) & (times <= end+.02)
        lower[phase] = feet[phase, 1-swing]-.016
        upper[phase] = feet[phase, 1-swing]+.016
    standing = (times < .42) | (times > 9.45)
    lower[standing] = baseline[standing]-.018
    upper[standing] = baseline[standing]+.018

    frequency = 3.6
    lag = np.arange(-120, 121)*(times[1]-times[0])
    kernel = np.exp(-frequency*np.abs(lag))
    kernel /= kernel.sum()

    def smooth(zmp):
        return convolve1d(zmp, kernel, mode="reflect")

    previous = np.clip(baseline, lower, upper)
    extrapolated = previous
    for step in range(540):
        gradient = smooth(smooth(extrapolated)-nominal) + .13*(extrapolated-baseline)
        velocity = np.diff(extrapolated)
        curvature = np.diff(velocity)
        gradient[:-1] -= 1.1*velocity
        gradient[1:] += 1.1*velocity
        gradient[:-2] += 3.0*curvature
        gradient[1:-1] -= 6.0*curvature
        gradient[2:] += 3.0*curvature
        proposal = np.clip(extrapolated-gradient/54., lower, upper)
        extrapolated = proposal + step/(step+3.)*(proposal-previous)
        previous = proposal
    return smooth(previous)


def yaw_rotation(yaw):
    return Rotation.from_rotvec([0, 0, yaw]).as_matrix()


def rotation_error(desired, measured):
    return Rotation.from_matrix(desired @ measured.T).as_rotvec()


def spline(time, values):
    return CubicSpline(time, values, bc_type="clamped")


def reference_joints(rot):
    def relative(parent, child):
        return Rotation.from_matrix(rot[:, parent].transpose(0, 2, 1) @ rot[:, child])

    joints = np.zeros((len(rot), 29))
    for side, (hip, knee, foot, shoulder, elbow, wrist) in enumerate(
            ((2, 3, 4, 5, 6, 7), (8, 9, 10, 11, 12, 13))):
        sign = 1 - 2*side
        leg = side*6
        arm = 15 + side*7
        joints[:, leg:leg+3] = relative(0, hip).as_euler("YXZ")
        joints[:, leg] += np.pi/18
        joints[:, leg+3] = relative(hip, knee).as_rotvec()[:, 1] - np.pi/18
        ankle = relative(knee, foot).as_euler("YXZ")
        joints[:, leg+4:leg+6] = ankle[:, :2]

        shoulder_parent = Rotation.from_euler("x", sign*.279309)
        shoulder_rel = shoulder_parent.inv() * relative(1, shoulder)
        joints[:, arm:arm+3] = shoulder_rel.as_euler("YXZ")
        joints[:, arm+1] += sign*.27925
        joints[:, arm+2] += sign*.0002
        joints[:, arm+3] = relative(shoulder, elbow).as_rotvec()[:, 1]
        joints[:, arm+4:arm+7] = relative(elbow, wrist).as_euler("XYZ")
    joints[:, 12:15] = relative(0, 1).as_euler("ZXY")
    return joints


class DancePlan:
    def __init__(self, model, data, start_feet):
        with np.load(Path(__file__).with_name("reference.npz")) as ref:
            times = ref["time"]
            positions = ref["xyz"]
            quats = ref["wxyz"]
        rot = Rotation.from_quat(quats[..., [1, 2, 3, 0]].reshape(-1, 4))
        rot = rot.as_matrix().reshape(*quats.shape[:2], 3, 3)
        joints = reference_joints(rot)
        self.duration = times[-1]
        self.joints = spline(times, joints)
        self.yaw = spline(times, np.arctan2(rot[:, 0, 1, 0], rot[:, 0, 0, 0]))
        foot_yaw = np.arctan2(rot[:, [4, 10], 1, 0], rot[:, [4, 10], 0, 0])
        self.foot_yaw = spline(times, foot_yaw)
        foot_positions = positions[:, [4, 10]].copy()
        for side, start, end in ((0, 1.2, 1.8), (1, 2.2, 2.8)):
            shift = start_feet[side, :2] - foot_positions[0, side, :2]
            keep = 1-eased_fraction((times-start)/(end-start))
            foot_positions[:, side, :2] += keep[:, None]*shift
        self.feet = spline(times, foot_positions)

        nominal_com = np.empty((len(times), 3))
        for k in range(len(times)):
            data.qpos[:] = np.r_[positions[k, 0], quats[k, 0], joints[k]]
            mj.mj_kinematics(model, data)
            mj.mj_comPos(model, data)
            nominal_com[k] = data.subtree_com[1]

        # Specify the center of pressure through each support change. The
        # bounded solution of the inverted pendulum equation gives a COM path
        # that begins moving before each foot is unloaded.
        anchors_t = [0, .72]
        anchors_w = [.5, .5]
        for index, (start, end, swing) in enumerate(SWINGS):
            if index and SWINGS[index-1][2] == swing:
                anchors_t.append((SWINGS[index-1][1] + start)*.5)
                anchors_w.append(.64 if swing == 1 else .36)
            anchors_t.extend((start, end))
            anchors_w.extend((float(swing), float(swing)))
        anchors_t.extend((9.45, self.duration))
        anchors_w.extend((.5, .5))
        self.load_left = PchipInterpolator(anchors_t, anchors_w)
        weights = self.load_left(times)
        cop = weights[:, None]*foot_positions[:, 0, :2] + (
            1-weights[:, None])*foot_positions[:, 1, :2]
        cop[:, 0] += np.clip(nominal_com[:, 0]-cop[:, 0], -.018, .045)
        cop[:, 1] += .024*(.5-weights)
        frequency = 3.6
        offsets = np.arange(-120, 121)*(times[1]-times[0])
        kernel = np.exp(-frequency*np.abs(offsets))
        com = nominal_com.copy()
        com[:, :2] = convolve1d(cop, kernel/kernel.sum(), axis=0, mode="nearest")
        com[:, 1] = pressure_schedule(times, nominal_com[:, 1], cop[:, 1], foot_positions[:, :, 1])
        width_penalty = np.clip((abs(start_feet[0, 1]-start_feet[1, 1])-.24)*.13, .005, .018)
        com[:, 2] -= .009 + width_penalty*(1-eased_fraction((times-1.18)/1.65))
        com[:, 2] += .007*eased_fraction((times-9.22)/.78)
        com[:, 2] -= .023*eased_fraction((times-4.99)/.30)*(1-eased_fraction((times-5.88)/.46))
        com[:, :2] = (com[:, :2] - com[0, :2]) * eased_fraction(times[:, None]/.58) + com[0, :2]
        self.com = spline(times, com)


class WholeBodyController:
    def __init__(self):
        self.model = model_for_control()
        self.data = mj.MjData(self.model)
        self.preview = mj.MjData(self.model)
        self.foot_ids = [self.model.body(name).id for name in
                         ("left_ankle_roll", "right_ankle_roll")]
        self.total_mass = self.model.body_mass.sum()
        self.mass = np.empty((35, 35))
        self.foot_jac = np.zeros((2, 6, 35))
        self.foot_jacdot = np.zeros_like(self.foot_jac)
        self.com_jac = np.zeros((3, 35))
        self.com_jac_preview = np.zeros_like(self.com_jac)
        self.plan = None
        self.last_log = -1.0
        self.last_mode = "both"
        self.startup_joints = None
        self.upper_integral = np.zeros(17)

    def read_state(self, state):
        data, model = self.data, self.model
        data.qpos[:] = state[1:37]
        data.qvel[:] = state[37:72]
        mj.mj_fwdPosition(model, data)
        mj.mj_fwdVelocity(model, data)
        for i, body in enumerate(self.foot_ids):
            mj.mj_jacBody(model, data, self.foot_jac[i, :3], self.foot_jac[i, 3:], body)
            mj.mj_jacDot(model, data, self.foot_jacdot[i, :3],
                         self.foot_jacdot[i, 3:], data.xpos[body], body)
        mj.mj_jacSubtreeCom(model, data, self.com_jac, 1)
        self.preview.qpos[:] = data.qpos
        mj.mj_integratePos(model, self.preview.qpos, data.qvel, .0001)
        mj.mj_kinematics(model, self.preview)
        mj.mj_comPos(model, self.preview)
        mj.mj_jacSubtreeCom(model, self.preview, self.com_jac_preview, 1)
        self.com_bias = (self.com_jac_preview-self.com_jac) @ data.qvel / .0001
        mj.mj_fullM(model, self.mass, data.qM)

    def contact_wrenches(self, requested, centers, foot_mats, ground, left_load, swing):
        """Allocate the resultant wrench within the feet's support areas."""
        force = requested[:3].copy()
        weight = self.total_mass*9.81
        force[2] = np.clip(force[2], .28*weight, 1.75*weight)
        planar = np.linalg.norm(force[:2])
        if planar > .52*force[2]:
            force[:2] *= .52*force[2]/planar
        base_height = self.data.qpos[2]-ground[2]
        moment = requested[3:] + np.cross(self.data.qpos[:3]-ground, force)
        cop = ground[:2] + np.array([-moment[1], moment[0]])/force[2]
        nominal = centers.copy()
        for i in range(2):
            nominal[i, :2] += foot_mats[i, :2, 0]*.020
        if swing is None:
            between = nominal[0, :2]-nominal[1, :2]
            geometric = np.dot(cop-nominal[1, :2], between)/max(.01, between@between)
            share = np.clip(.92*geometric+.08*left_load, .0, 1.0)
        else:
            share = float(swing)
        shares = np.array([share, 1-share])
        cop_shift = cop - shares@nominal[:, :2]
        points = np.empty((2, 3))
        for i in range(2):
            cop_xy = nominal[i, :2] + cop_shift
            yaw = np.arctan2(foot_mats[i, 1, 0], foot_mats[i, 0, 0])
            sole_rot = yaw_rotation(yaw)[:2, :2]
            local_xy = sole_rot.T @ (cop_xy-centers[i, :2])
            local_xy = np.clip(local_xy, [-.041, -.023], [.101, .023])
            points[i] = np.r_[centers[i, :2]+sole_rot@local_xy, ground[2]]
        # If horizontal force and attitude demand an unreachable pressure
        # point, trade a small amount of translation for roll/pitch authority.
        feasible_cop = shares @ points[:, :2]
        correction = .85*force[2]*(cop-feasible_cop)/max(base_height, .35)
        force[:2] += np.clip(correction, -.16*weight, .16*weight)
        planar = np.linalg.norm(force[:2])
        if planar > .55*force[2]:
            force[:2] *= .55*force[2]/planar
        wrenches = np.empty((2, 6))
        wrenches[:, :3] = shares[:, None]*force
        wrenches[:, 3:] = np.cross(points-centers, wrenches[:, :3])
        applied_torsion = np.cross(points-ground, wrenches[:, :3])[:, 2].sum()
        delta = np.clip(moment[2]-applied_torsion, -.036*force[2], .036*force[2])
        wrenches[:, 5] += shares*delta
        return wrenches

    def update(self, state, log=False):
        elapsed = state[0]
        if self.startup_joints is None:
            self.startup_joints = state[8:37].copy()
        startup_blend = eased_fraction((elapsed-.12)/.24)
        stand_target = self.startup_joints.copy()
        stance_roll = STARTUP_HIP_ROLL + (.035-STARTUP_HIP_ROLL)*eased_fraction(
            (elapsed-.075)/.14)
        stand_target[[1, 7]] = [stance_roll, -stance_roll]
        stand_target[[5, 11]] = [-max(0., stance_roll), max(0., stance_roll)]
        stand_kp = np.array([130,230,95,160,74,55]*2
                            +[85,90,90]+[32,32,24,28,12,8,8]*2)
        stand_kd = np.array([8,8,6,10,5,4]*2
                            +[5,5,5]+[2,2,2,2,1,.7,.7]*2)
        stand_tau = stand_kp*(stand_target-state[8:37])-stand_kd*state[43:72]
        if elapsed < .12:
            return np.clip(stand_tau, -TORQUE_LIMIT, TORQUE_LIMIT)
        self.read_state(state)
        d = self.data
        pos = d.qpos
        vel = d.qvel
        pelvis_mat = d.xmat[1].reshape(3, 3)
        centers = d.xpos[self.foot_ids].copy()
        foot_mats = d.xmat[self.foot_ids].reshape(2, 3, 3)
        com = d.subtree_com[1]
        if self.plan is None:
            self.initial_joints = pos[7:].copy()
            self.plan = DancePlan(self.model, self.preview, centers)

        t = min(elapsed, self.plan.duration)
        held = elapsed >= self.plan.duration
        rate = 0. if held else 1.
        target_pos = self.plan.feet(t)
        target_yaw = self.plan.foot_yaw(t)
        foot_vel = self.foot_jac @ vel
        swing = None
        for start, end, side in SWINGS:
            if start <= t < end:
                swing = side
                break
        self.last_mode = "both" if swing is None else ("left" if swing == 0 else "right")
        foot_acc = -16 * foot_vel
        for i in range(2):
            foot_acc[i, :2] += 15*(target_pos[i, :2]-centers[i, :2])
            foot_acc[i, 2] += 45*(target_pos[i, 2]-centers[i, 2])
            foot_acc[i, 3:] += 45*rotation_error(yaw_rotation(target_yaw[i]), foot_mats[i])
        foot_acc = np.clip(foot_acc, -45, 45)
        if swing is not None:
            i = swing
            foot_acc[i, :3] = (self.plan.feet(t, 2)[i] +
                               340*(target_pos[i]-centers[i]) +
                               29*(self.plan.feet(t, 1)[i]-foot_vel[i, :3]))
            foot_acc[i, 3:] = (np.array([0., 0., self.plan.foot_yaw(t, 2)[i]]) +
                               180*rotation_error(yaw_rotation(target_yaw[i]), foot_mats[i]) +
                               22*(np.array([0., 0., self.plan.foot_yaw(t, 1)[i]])
                                   - foot_vel[i, 3:]))
            foot_acc[i] = np.clip(foot_acc[i], -75, 75)

        # For any floating-base acceleration, this affine map supplies joint
        # accelerations that carry out the desired ankle and upper-body tasks.
        accel = np.zeros(35)
        basis = np.zeros((35, 6))
        basis[:6] = np.eye(6)
        initial_blend = eased_fraction((elapsed-.12)/.48)
        qref = (1-initial_blend)*self.initial_joints + initial_blend*self.plan.joints(t)
        upper_error = qref[12:] - pos[19:]
        upper_v_error = rate*self.plan.joints(t, 1)[12:] - vel[18:]
        self.upper_integral = np.clip(.9996*self.upper_integral + DT*initial_blend*upper_error,
                                      -.09, .09)
        accel[18:] = np.clip(rate*self.plan.joints(t, 2)[12:]
                             + 205*upper_error + 25*upper_v_error
                             + 255*self.upper_integral, -125, 125)
        foot_bias = self.foot_jacdot @ vel
        for i in range(2):
            cols = slice(6+6*i, 12+6*i)
            jac = self.foot_jac[i, :, cols].copy()
            rhs = np.column_stack((foot_acc[i] - foot_bias[i], -self.foot_jac[i, :, :6]))
            if i == swing:
                # Prioritize the swing ankle's translation if making its sole
                # perfectly level would run the roll motor into its stop.
                roll_axis = yaw_rotation(target_yaw[i])[:, 0]
                ankle = 11+6*i
                roll_error = roll_axis @ rotation_error(yaw_rotation(target_yaw[i]), foot_mats[i])
                flat_angle = pos[ankle+1] + roll_error
                mix = eased_fraction((abs(flat_angle)-.207)/.049)
                bounded_angle = np.clip(flat_angle, -.229, .229)
                roll_task = 150*(bounded_angle-pos[ankle+1])-22*vel[ankle]
                jac[3] = (1-mix)*(roll_axis@jac[3:])
                jac[3, 5] += mix
                rhs[3] = (1-mix)*(roll_axis@rhs[3:])
                rhs[3, 0] += mix*roll_task
            # Use a damped inverse through an unexpectedly straight knee.
            reg = .000008 + .000055*(1-eased_fraction((abs(pos[10+6*i])-.12)/.21))
            sol = jac.T @ np.linalg.solve(jac@jac.T + reg*np.eye(6), rhs)
            accel[cols] = sol[:, 0]
            basis[cols] = sol[:, 1:]

        cvel = self.com_jac @ vel
        goal_com = self.plan.com(t)
        cacc = (rate*self.plan.com(t, 2)
                + np.array([83, 90, 145])*(goal_com-com)
                + np.array([16, 17, 23])*(rate*self.plan.com(t, 1)-cvel))
        cacc = np.clip(cacc, [-10, -12, -6], [10, 12, 8])
        left_load = float(self.plan.load_left(t))
        deep_transfer = eased_fraction((t-5.04)/.32)*(1-eased_fraction((t-5.80)/.36))
        lean = -(.082+.025*deep_transfer)*(2*left_load-1)
        base_goal = yaw_rotation(self.plan.yaw(t)) @ Rotation.from_rotvec([lean, 0, 0]).as_matrix()
        yaw_rate = np.array([0., 0., rate*self.plan.yaw(t, 1)])
        yaw_acc = np.array([0., 0., rate*self.plan.yaw(t, 2)])
        ang_acc = pelvis_mat.T @ (yaw_acc +
                                 np.array([160, 170, 100])*rotation_error(base_goal, pelvis_mat) +
                                 np.array([21, 22, 16])*(yaw_rate-pelvis_mat@vel[3:6]))
        ang_acc = np.clip(ang_acc, -55, 55)
        body_acc = np.linalg.solve((self.com_jac@basis)[:, :3],
                                   cacc - self.com_bias - self.com_jac@accel -
                                   (self.com_jac@basis)[:, 3:]@ang_acc)
        wanted_accel = accel + basis@np.r_[body_acc, ang_acc]
        # A straight support knee loses leverage over pelvis height. Lower
        # the body if the current knee velocity would exhaust that leverage.
        lowering = 0.
        for i in range(2):
            knee = 9+6*i
            if i != swing and basis[knee, 2] < -.5:
                minimum = 180*(.26-pos[knee+1]) - 27*vel[knee]
                adjustment = (minimum-wanted_accel[knee])/basis[knee, 2]
                lowering = min(lowering, adjustment)
        wanted_accel += basis[:, 2]*max(-5.0, lowering)
        desired = self.mass[:6]@wanted_accel + d.qfrc_bias[:6]
        desired[3:] = pelvis_mat@desired[3:]
        ground = np.r_[pos[:2], 0.]
        wrench = self.contact_wrenches(desired, centers, foot_mats, ground,
                                        left_load, swing)
        grf = np.einsum("ijk,ij->k", self.foot_jac, wrench)
        actual_base_accel = np.linalg.solve(self.mass[:6]@basis,
                                             grf[:6] - d.qfrc_bias[:6] - self.mass[:6]@accel)
        all_accel = accel + basis@actual_base_accel
        tau = (self.mass[6:]@all_accel + d.qfrc_bias[6:] - grf[6:]
               - d.qfrc_passive[6:])

        if log and elapsed-self.last_log >= .4999:
            self.last_log = elapsed
            rpy = Rotation.from_matrix(pelvis_mat).as_euler("xyz", degrees=True)
            fmt = lambda values: "/".join(f"{value:.3f}" for value in values)
            print(f"{elapsed:.2f} {self.last_mode:5} p={fmt(pos[:3])} "
                  f"rpy={fmt(rpy)} eCOM={fmt((com-goal_com)[:2])} "
                  f"ankleY={fmt(centers[:, 1])} ankleZ={fmt(centers[:, 2])} "
                  f"knee={fmt(pos[[10, 16]])} "
                  f"ankleRoll={fmt(pos[[12, 18]])} "
                  f"upperErr={np.sqrt(np.mean(upper_error**2)):.3f} "
                  f"peakU={np.max(np.abs(tau)/TORQUE_LIMIT):.2f}", file=sys.stderr)
        tau = startup_blend*np.clip(tau, -TORQUE_LIMIT, TORQUE_LIMIT) + (1-startup_blend)*stand_tau
        return np.clip(tau, -TORQUE_LIMIT, TORQUE_LIMIT)


def main():
    controller = WholeBodyController()
    standing_since = None
    for state in states():
        torque = controller.update(state, log=True)
        if not np.isfinite(torque).all():
            raise RuntimeError("invalid torque")
        send(torque)
        t = state[0]
        if controller.plan is None or t < controller.plan.duration:
            continue
        linear_speed = np.linalg.norm(state[37:40])
        angular_speed = np.linalg.norm(state[40:43])
        pelvis = controller.data.xmat[1].reshape(3, 3)
        ankles = controller.data.xpos[controller.foot_ids, 2]
        upright = state[3] > .72 and pelvis[2, 2] > .995
        both_feet_down = np.all((ankles > .02) & (ankles < .047))
        if upright and both_feet_down and linear_speed < .02 and angular_speed < .06:
            if standing_since is None:
                standing_since = t
        else:
            standing_since = None
        stable_for = 0. if standing_since is None else t-standing_since
        if t >= MIN_END_TIME and stable_for >= STANDING_WINDOW:
            print(f"Completed dance at {controller.plan.duration:.2f} s. "
                  f"Standing stable for {stable_for:.2f} s at {t:.2f} s. "
                  f"Final pelvis height {state[3]:.3f} m, speed {linear_speed:.4f} m/s "
                  f"and angular speed {angular_speed:.4f} rad/s.", file=sys.stderr)
            break
        if t >= MAX_END_TIME:
            print("Standing stability condition was not met by the time limit.",
                  file=sys.stderr)
            break


if __name__ == "__main__":
    main()
