"""Free-floating G1 with Unitree's public velocity ONNX and torque actuators."""

from collections import deque
from pathlib import Path
import time

import mujoco as mj
import numpy as np
import onnxruntime as ort
import yaml

from .estimate import Attitude


ASSETS = Path(__file__).resolve().parents[1] / ".assets"
MODEL = ASSETS / "unitree_mujoco/unitree_robots/g1/scene_29dof.xml"
VELOCITY = ASSETS / "velocity"
HANDS = ASSETS / "unitree_ros/robots/g1_description/g1_29dof_with_hand_rev_1_0.xml"
FINGERS = ("thumb_0", "thumb_1", "thumb_2", "index_0", "index_1", "middle_0", "middle_1")
CAMERA_POSITION = (0.0576235, 0.01753, 0.42987)
LIDAR_POSITION = (0.0002835, 0.00003, 0.428434)


class VelocityPolicy:
    def __init__(self):
        cfg = yaml.safe_load((VELOCITY / "deploy.yaml").read_text())
        self.order = np.asarray(cfg["joint_ids_map"])
        self.home = np.asarray(cfg["default_joint_pos"])
        self.kp = np.asarray(cfg["stiffness"])
        self.kd = np.asarray(cfg["damping"])
        self.period = cfg["step_dt"]
        self.terms = cfg["observations"]
        self.scale = np.asarray(cfg["actions"]["JointPositionAction"]["scale"])
        self.offset = np.asarray(cfg["actions"]["JointPositionAction"]["offset"])
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(
            str(VELOCITY / "policy.onnx"), options, providers=["CPUExecutionProvider"]
        )
        self.input = self.session.get_inputs()[0].name
        self.reset()

    def to_dds(self, values):
        result = np.empty(len(self.order))
        result[self.order] = values
        return result

    def reset(self):
        self.history = {
            name: deque(maxlen=term["history_length"]) for name, term in self.terms.items()
        }
        self.action = np.zeros(len(self.order))

    def __call__(self, gyro, gravity, command, q, dq):
        samples = {
            "base_ang_vel": gyro,
            "projected_gravity": gravity,
            "velocity_commands": command,
            "joint_pos_rel": q[self.order] - self.home,
            "joint_vel_rel": dq[self.order],
            "last_action": self.action,
        }
        for name, history in self.history.items():
            sample = samples[name] * self.terms[name]["scale"]
            if not history:
                history.extend([sample] * history.maxlen)
            history.append(sample)
        obs = np.concatenate([item for history in self.history.values() for item in history])
        self.action = self.session.run(None, {self.input: obs[None].astype(np.float32)})[0][0]
        return self.to_dds(self.offset + self.scale * self.action)


class Plant:
    def __init__(self, model_path=MODEL, policy=None, hands=None):
        self.policy = (policy or VelocityPolicy)()
        self.attitude = Attitude()
        spec = mj.MjSpec.from_file(str(model_path))
        self.hands = model_path == HANDS if hands is None else hands
        if self.hands:
            pelvis = spec.body("pelvis")
            pelvis.add_site(name="imu", pos=[0.04525, 0, -0.08339])
            for name, kind in (("imu_gyro", mj.mjtSensor.mjSENS_GYRO),
                               ("imu_acc", mj.mjtSensor.mjSENS_ACCELEROMETER)):
                spec.add_sensor(name=name, type=kind, objtype=mj.mjtObj.mjOBJ_SITE, objname="imu")
        torso = spec.body("torso_link")
        angle = 0.8307767239493009
        camera_z = [-np.cos(angle), 0, np.sin(angle)]
        torso.add_camera(name="head", pos=CAMERA_POSITION, xyaxes=[0, -1, 0, *np.cross(camera_z, [0, -1, 0])], fovy=42.5)
        angle = 0.05112069379091391
        torso.add_site(name="mid360", pos=LIDAR_POSITION, quat=[0, np.cos(angle / 2), -np.sin(angle / 2), 0])
        self.m = spec.compile()
        self.d = mj.MjData(self.m)
        self.m.opt.timestep = 0.002
        all_joints = self.m.actuator_trnid[:, 0]
        self.body = np.array([i for i, j in enumerate(all_joints) if "_hand_" not in self.m.joint(int(j)).name])
        self.joints = all_joints[self.body]
        self.finger_actuators = {
            side: np.array([next(i for i, j in enumerate(all_joints)
                                 if self.m.joint(int(j)).name == f"{side}_hand_{finger}_joint")
                            for finger in FINGERS])
            for side in ("left", "right") if self.hands
        }
        if self.hands:
            fingers = np.concatenate(list(self.finger_actuators.values()))
            finger_dofs = self.m.jnt_dofadr[all_joints[fingers]]
            self.m.dof_armature[finger_dofs] = .003
            self.m.dof_damping[finger_dofs] = .08
        self.finger_commands = {}
        self.arm_command = None
        self.arm_cartesian = {}
        self.arm_jacobian = np.empty((3, self.m.nv))
        self.names = [self.m.joint(int(j)).name for j in self.joints]
        self.qadr = self.m.jnt_qposadr[self.joints]
        self.vadr = self.m.jnt_dofadr[self.joints]
        if self.hands:
            reference = mj.MjModel.from_xml_path(str(MODEL))
            for field in ("dof_damping", "dof_armature", "dof_frictionloss"):
                source = getattr(reference, field)
                getattr(self.m, field)[self.vadr] = [source[reference.joint(name).dofadr[0]] for name in self.names]
        self.limits = self.m.jnt_range[self.joints]
        self.effort = self.m.jnt_actfrcrange[self.joints].copy()
        motor_limits = np.array([32, 20, 32, 20, 30, 30] * 2 + [32, 30, 30] + [37, 37, 37, 37, 37, 22, 22] * 2)
        self.speed = motor_limits
        self.home = self.policy.to_dds(self.policy.home)
        self.d.qpos[self.qadr] = self.home
        mj.mj_forward(self.m, self.d)
        # Align the initial sole geometry to the neutral floor before the first step.
        sole = [g for g in range(self.m.ngeom) if self.m.geom(g).name.startswith(("left_foot", "right_foot"))]
        if sole:
            height = min(self.d.geom_xpos[g, 2] - self.m.geom_size[g, 0] for g in sole)
            self.d.qpos[2] -= height - 0.002
        mj.mj_forward(self.m, self.d)
        self.mode = "high"
        self.crouch_amount = 0.
        self.crouch_requested = False
        self.target = self.home.copy()
        self.velocity = np.zeros(3)
        self.requested = np.zeros(3)
        self.deadline = 0.
        self.packet = None
        self.tick = 0
        self.turn_ticks = 0
        self.rejected = 0

    @property
    def q(self):
        return self.d.qpos[self.qadr]

    @property
    def dq(self):
        return self.d.qvel[self.vadr]

    def set_mode(self, mode):
        if mode not in ("high", "low", "damp"):
            return False
        if mode != "damp" and np.linalg.norm(self.velocity) > 0.03:
            return False
        self.mode = mode
        self.crouch_requested = False
        self.requested[:] = 0
        self.velocity[:] = 0
        self.packet = None
        self.turn_ticks = 0
        self.arm_command = None
        self.arm_cartesian.clear()
        self.deadline = time.monotonic() + 0.5
        self.policy.reset()
        self.target = self.q
        return True

    def move(self, velocity):
        values = np.asarray(velocity, dtype=float)
        if self.mode != "high" or values.shape != (3,) or not np.isfinite(values).all():
            self.rejected += 1
            return False
        if self.crouch_requested or self.crouch_amount > .01:
            return bool(np.linalg.norm(values) == 0.)
        self.requested = np.clip(values, [-0.5, -0.3, -0.2], [1., 0.3, 0.2])
        self.deadline = time.monotonic() + 0.4
        return True

    def low(self, packet):
        values = np.asarray(packet, dtype=float)
        if self.mode != "low" or values.shape != (5, len(self.joints)) or not np.isfinite(values).all():
            self.rejected += 1
            return False
        q, dq, kp, kd, tau = values
        active = kp > 0
        if (np.any((q[active] < self.limits[active, 0]) | (q[active] > self.limits[active, 1]))
                or np.any(np.abs(dq) > self.speed)
                or np.any((kp < 0) | (kp > 200) | (kd < 0) | (kd > 15))
                or np.any((tau < self.effort[:, 0]) | (tau > self.effort[:, 1]))):
            self.rejected += 1
            return False
        self.packet = values
        self.deadline = time.monotonic() + 0.5
        return True

    def crouch(self, enabled):
        if self.mode != "high" or np.linalg.norm(self.velocity) > .03:
            return False
        self.crouch_requested = enabled
        return True

    def fingers(self, side, q):
        return self.hand_packet(side, np.stack([q, np.zeros(7), np.full(7, 3.), np.full(7, .16), np.zeros(7)]))

    def hand_packet(self, side, packet):
        ids = self.finger_actuators[side]
        joints = self.m.actuator_trnid[ids, 0]
        limits = self.m.jnt_range[joints]
        q, dq, kp, kd, tau = packet
        active = kp > 0
        effort = self.m.jnt_actfrcrange[joints, 1]
        if (not np.isfinite(packet).all() or np.any((q[active] < limits[active, 0]) | (q[active] > limits[active, 1]))
                or np.any(np.abs(dq) > [3.14, 12, 12, 12, 12, 12, 12])
                or np.any((kp < 0) | (kp > 10) | (kd < 0) | (kd > 2)) or np.any(np.abs(tau) > effort)):
            return False
        self.finger_commands[side] = packet.copy(), time.monotonic() + .5
        return True

    def arm(self, q):
        limits = self.limits[15:]
        if (self.mode != "high" or q.shape != (14,) or not np.isfinite(q).all()
                or np.any((q < limits[:, 0]) | (q > limits[:, 1]))):
            return False
        self.arm_cartesian.clear()
        self.arm_command = q.copy(), time.monotonic() + 0.4
        return True

    def wrist_position(self, side):
        torso = self.d.body("torso_link")
        wrist = self.d.body(f"{side}_wrist_yaw_link")
        rotation = torso.xmat.reshape(3, 3)
        return rotation.T @ (wrist.xpos - torso.xpos)

    def set_wrist_position(self, side, goal):
        if (self.mode != "high" or np.linalg.norm(self.velocity) >= .03
                or not np.isfinite(goal).all()
                or np.linalg.norm(goal - self.wrist_position(side)) > .18):
            return False
        self.arm_command = None
        self.arm_cartesian[side] = goal.copy(), time.monotonic() + .4
        return True

    def wrist_targets(self, targets, now):
        if np.linalg.norm(self.velocity) >= .03:
            return
        torso = self.d.body("torso_link")
        rotation = torso.xmat.reshape(3, 3)
        for side, (goal, deadline) in self.arm_cartesian.items():
            if now > deadline:
                continue
            start = 15 if side == "left" else 22
            indices = slice(start, start + 7)
            wrist = self.d.body(f"{side}_wrist_yaw_link")
            mj.mj_jacBody(self.m, self.d, self.arm_jacobian, None, wrist.id)
            jac = rotation.T @ self.arm_jacobian[:, self.vadr[indices]]
            error = goal - self.wrist_position(side)
            update = jac.T @ np.linalg.solve(jac @ jac.T + .003 * np.eye(3), error)
            targets[indices] = self.q[indices] + np.clip(2. * update, -.20, .20)

    def step(self):
        now = time.monotonic()
        gyro = self.d.sensor("imu_gyro").data
        self.attitude.update(gyro, self.d.sensor("imu_acc").data, self.m.opt.timestep)
        if self.mode == "high":
            if now > self.deadline:
                self.requested[:] = 0
            if self.tick % 10 == 0:
                desired = self.requested.copy()
                # A pure yaw request uses short alternating steps to keep the gait active.
                # Cadence advances with policy time, independently of packet arrival.
                if (not isinstance(self.policy, GymVelocityPolicy)
                        and np.linalg.norm(desired[:2]) < .01 and abs(desired[2]) >= .09):
                    half_cycle = self.turn_ticks // 50
                    desired[0] = -.22 if half_cycle % 2 == 0 else .27
                    self.turn_ticks += 1
                else:
                    self.turn_ticks = 0
                self.velocity += np.clip(desired - self.velocity, -0.025, 0.025)
                gravity = -self.attitude.rotation[2]
                self.target = self.policy(gyro, gravity, self.velocity, self.q, self.dq)
            self.crouch_amount += np.clip(float(self.crouch_requested) - self.crouch_amount, -.002, .002)
            self.crouch_amount = float(np.clip(self.crouch_amount, 0., 1.))
            targets = self.target.copy()
            for indices in ([0, 3, 4], [6, 9, 10]):
                targets[indices] += self.crouch_amount * np.array([-.16, .32, -.16])
            if self.arm_command and now <= self.arm_command[1] and np.linalg.norm(self.velocity) < 0.03:
                targets[15:] = self.arm_command[0]
            self.wrist_targets(targets, now)
            target = np.clip(targets, self.limits[:, 0], self.limits[:, 1])
            torque = self.policy.kp * (target - self.q) - self.policy.kd * self.dq
        else:
            if self.mode == "low" and now > self.deadline:
                self.set_mode("damp")
            torque = -3 * self.dq
            if self.mode == "low" and self.packet is not None:
                q, dq, kp, kd, tau = self.packet
                torque = tau + kp * (q - self.q) + kd * (dq - self.dq)
        torque = np.where((np.abs(self.dq) >= self.speed) & (torque * self.dq > 0), 0, torque)
        self.d.ctrl[self.body] = np.clip(torque, self.effort[:, 0], self.effort[:, 1])
        for side, ids in self.finger_actuators.items():
            joints = self.m.actuator_trnid[ids, 0]
            v = self.d.qvel[self.m.jnt_dofadr[joints]]
            q = self.d.qpos[self.m.jnt_qposadr[joints]]
            command = self.finger_commands.get(side)
            torque = -.16 * v
            if command and now <= command[1]:
                pos, vel, kp, kd, feedforward = command[0]
                torque = feedforward + kp * (pos - q) + kd * (vel - v)
            speed = np.array([3.14, 12, 12, 12, 12, 12, 12])
            torque = np.where((np.abs(v) >= speed) & (torque * v > 0), 0, torque)
            limits = self.m.jnt_actfrcrange[joints]
            self.d.ctrl[ids] = np.clip(torque, limits[:, 0], limits[:, 1])
        mj.mj_step(self.m, self.d)
        self.tick += 1


class GymVelocityPolicy(VelocityPolicy):
    """The pinned RL Gym 47-observation LSTM, with a held upper-body target."""

    def __init__(self):
        import zipfile

        directory = ASSETS / "gym"
        cfg = yaml.safe_load((directory / "g1.yaml").read_text())
        self.order = np.arange(29)
        self.home = np.array([*cfg["default_angles"], 0., 0., 0.,
                              0., .25, 0., .97, .15, 0., 0.,
                              0., -.25, 0., .97, -.15, 0., 0.])
        self.kp = np.array([*cfg["kps"], 200., 200., 200., *([40.] * 14)])
        self.kd = np.array([*cfg["kds"], 5., 5., 5., *([10.] * 14)])
        self.period = cfg["simulation_dt"] * cfg["control_decimation"]
        self.cfg = cfg
        shapes = [(32, 64), (32,), (12, 32), (12,), (256, 47), (256, 64), (256,), (256,)]
        with zipfile.ZipFile(directory / "motion.pt") as archive:
            self.weights = [np.frombuffer(archive.read(f"policy_lstm_1/data/{i}"), "<f4").reshape(shape)
                            for i, shape in enumerate(shapes, start=2)]
        self.reset()

    def reset(self):
        self.hidden = np.zeros(64, dtype=np.float32)
        self.cell = np.zeros(64, dtype=np.float32)
        self.action = np.zeros(12, dtype=np.float32)
        self.tick = 0

    def __call__(self, gyro, gravity, command, q, dq):
        self.tick += 1
        phase = (self.tick * self.period % .8) * (2 * np.pi / .8)
        obs = np.concatenate((gyro * self.cfg["ang_vel_scale"], gravity,
                              command * self.cfg["cmd_scale"],
                              (q[:12] - self.home[:12]) * self.cfg["dof_pos_scale"],
                              dq[:12] * self.cfg["dof_vel_scale"], self.action,
                              [np.sin(phase), np.cos(phase)])).astype(np.float32)
        w0, b0, w1, b1, wi, wh, bi, bh = self.weights
        i, f, g, o = np.split(wi @ obs + bi + wh @ self.hidden + bh, 4)
        i, f, o = [1. / (1. + np.exp(-gate)) for gate in (i, f, o)]
        self.cell = f * self.cell + i * np.tanh(g)
        self.hidden = o * np.tanh(self.cell)
        activation = w0 @ self.hidden + b0
        negative = activation < 0
        activation[negative] = np.expm1(activation[negative])
        self.action = w1 @ activation + b1
        result = self.home.copy()
        result[:12] += self.cfg["action_scale"] * self.action
        return result
