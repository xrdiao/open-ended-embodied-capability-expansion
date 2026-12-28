"""Kinematics and gravity-biased joint waypoints from the public ALOHA robot MJCF."""
import time

import mujoco as mj
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


class Kinematics:
    def __init__(self, model_path, names):
        self.model = mj.MjModel.from_xml_path(str(model_path))
        self.data = mj.MjData(self.model)
        m = self.model
        mj.mj_resetDataKeyframe(m, self.data, 0)
        ids = np.array([m.joint(name).id for name in names]).reshape(2, 6)
        self.addr = m.jnt_qposadr[ids]
        self.dofs = m.jnt_dofadr[ids]
        self.range = m.jnt_range[ids]
        self.kp = np.array([m.actuator(name).gainprm[0] for name in names]).reshape(2, 6)
        self.bodies = [m.body(side + "/gripper_link").id for side in ("left", "right")]
        self.home = self.data.qpos[self.addr].copy()

    def pose(self, arm, q):
        self.data.qpos[self.addr[arm]] = q
        mj.mj_kinematics(self.model, self.data)
        body = self.bodies[arm]
        return self.data.xpos[body].copy(), self.data.xmat[body].reshape(3, 3).copy()

    def solve(self, arm, position, orientation, seed, try_alternates=False):
        low, high = self.range[arm].T
        def residual(q):
            p, r = self.pose(arm, q)
            rotation_error = Rotation.from_matrix(orientation @ r.T).as_rotvec()
            return np.r_[position - p, .12 * rotation_error]

        seeds = [seed]
        if try_alternates:
            delta = position - self.model.body(("left", "right")[arm] + "/base_link").pos
            yaw = np.arctan2(delta[1], delta[0]) - arm * np.pi
            yaw = (yaw + np.pi) % (2 * np.pi) - np.pi
            seeds.extend(np.array([yaw, shoulder, elbow, roll, .9, wrist])
                         for shoulder, elbow in ((-.55, 1.0), (.45, -.8))
                         for roll in (0, -1.5, 1.5)
                         for wrist in (0, -1.75, 1.75))
        for candidate in seeds:
            q = least_squares(residual, np.clip(candidate, low + 1e-6, high - 1e-6),
                              bounds=(low, high), ftol=1e-9, gtol=1e-9, max_nfev=65).x
            error = residual(q)
            if np.linalg.norm(error[:3]) < .0007 and np.linalg.norm(error[3:]) < .0015:
                return q
        raise ValueError(f"Unreachable arm {arm} pose at {position.round(4)}")

    def gravity(self, q):
        d = self.data
        d.qpos[self.addr] = q
        d.qvel[:] = 0
        mj.mj_forward(self.model, d)
        return d.qfrc_bias[self.dofs] / self.kp


class JointServo:
    def __init__(self, node, kinematics, names, grip=(.025, .025)):
        self.node = node
        self.kin = kinematics
        self.names = names
        self.grip = tuple(grip)
        self.offset = np.zeros((2, 6))

    def measured(self):
        return np.array([self.node.joints[name] for name in self.names]).reshape(2, 6)

    def follow(self, path, seconds, *, settle=.25, trim=.09):
        """Interpolate prechecked joint waypoints at 50 Hz and log terminal tracking."""
        path = np.asarray(path)
        if len(path) < 2 or seconds <= 0:
            raise ValueError("A path needs two or more knots and a positive duration")
        low, high = self.kin.range.transpose(2, 0, 1)
        n = self.node
        begin = time.monotonic()
        next_tick = begin
        ticks = 0
        while time.monotonic() - begin < seconds + settle:
            now = time.monotonic()
            if now < next_tick:
                n.spin(next_tick - now)
                continue
            if not n.joint_time or n.get_clock().now().nanoseconds - n.joint_time > 500_000_000:
                raise RuntimeError("Lost recent public joint feedback")
            progress = min(1., (now - begin) / seconds)
            i = min(len(path) - 2, int(progress * (len(path) - 1)))
            fraction = progress * (len(path) - 1) - i
            target = (1 - fraction) * path[i] + fraction * path[i + 1]
            actual = self.measured()
            self.offset = np.clip(self.offset + .023 * (target - actual), -trim, trim)
            command = np.clip(target + self.kin.gravity(target) + self.offset, low, high)
            n.send("joint", q=command.ravel().tolist())
            if ticks % 8 == 0:
                n.send("gripper", value=self.grip)
            ticks += 1
            next_tick = max(now, next_tick) + .02
        return self.measured() - path[-1]
