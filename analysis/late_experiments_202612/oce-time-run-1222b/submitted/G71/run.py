"""Track the supplied G1 dance and hold its final stance.

Startup uses NVIDIA GEAR-SONIC weights and observations from the
2026-02-19 release at https://huggingface.co/nvidia/GEAR-SONIC/tree/0af0cb7568257b04a8569b9c76f326e707b122fc.
"""

import os
from pathlib import Path
import sys

# Each controller update solves a small dense system.
os.environ["OPENBLAS_NUM_THREADS"] = "1"

import mujoco as mj
import numpy as np
import onnxruntime as ort
from scipy.spatial.transform import Rotation

from g1 import send, states
from whole_body import DT, TORQUE_LIMIT, WholeBody

ROOT = Path(__file__).resolve().parent
POLICY_PERIOD = 0.02
DECIMATION = round(POLICY_PERIOD / DT)
WARMUP_TICK = round(0.2 / DT)
END_TIME = 19.8

# Simulator order to the SONIC checkpoint's Isaac Lab order.
TO_POLICY = np.array([
    0, 6, 12, 1, 7, 13, 2, 8, 14, 3, 9, 15, 22, 4, 10,
    16, 23, 5, 11, 17, 24, 18, 25, 19, 26, 20, 27, 21, 28,
])
TO_DEVICE = np.argsort(TO_POLICY)
REST = np.array(
    [-0.312, 0, 0, 0.669, -0.363, 0] * 2 + [0, 0, 0]
    + [0.2, 0.2, 0, 0.6, 0, 0, 0] + [0.2, -0.2, 0, 0.6, 0, 0, 0]
)

# Motor model and position-target scaling from the public deployment parameters.
ARMATURE = np.array(
    [0.025101925, 0.025101925, 0.010177520, 0.025101925, 0.003609725, 0.003609725] * 2
    + [0.010177520, 0.003609725, 0.003609725]
    + ([0.003609725] * 5 + [0.00425] * 2) * 2
)
FREQUENCY = 2 * np.pi * 10
MOTOR_EFFORT = np.array(
    [139, 139, 88, 139, 25, 25] * 2 + [88, 25, 25] + [25, 25, 25, 25, 25, 5, 5] * 2
)
ACTION_SCALE = 0.25 * MOTOR_EFFORT / (ARMATURE * FREQUENCY**2)
GAIN_MULTIPLIER = np.ones(29)
GAIN_MULTIPLIER[[4, 5, 10, 11, 13, 14]] = 2
KP = GAIN_MULTIPLIER * ARMATURE * FREQUENCY**2
KD = GAIN_MULTIPLIER * 4 * ARMATURE * FREQUENCY


class SonicWarmup:
    def __init__(self, initial_state):
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        self.encoder = ort.InferenceSession(
            str(ROOT / "sonic/model_encoder.onnx"), options, providers=["CPUExecutionProvider"]
        )
        self.decoder = ort.InferenceSession(
            str(ROOT / "sonic/model_decoder.onnx"), options, providers=["CPUExecutionProvider"]
        )
        with np.load(ROOT / "reference.npz") as reference:
            joints = np.load(ROOT / "reference_joints.npy")[:, TO_POLICY]
            times = reference["time"]
            target_rotation = Rotation.from_quat(reference["wxyz"][:, 0], scalar_first=True)
        initial_rotation = Rotation.from_quat(initial_state[4:8], scalar_first=True)
        heading = initial_rotation.as_euler("zyx")[0] - target_rotation[0].as_euler("zyx")[0]
        self.reference_rotation = Rotation.from_rotvec([0, 0, heading]) * target_rotation
        self.reference_joints = joints
        self.reference_velocities = np.gradient(joints, times, axis=0)
        self.reference_velocities[[0, -1]] = 0
        self.last_action = np.zeros(29, dtype=np.float32)
        self.target = initial_state[8:37].copy()
        self.encoder_input = np.zeros((1, 1762), dtype=np.float32)
        self.decoder_input = np.zeros((1, 994), dtype=np.float32)
        self.history = [
            np.repeat(initial_state[40:43][None, :], 10, axis=0).astype(np.float32),
            np.repeat((initial_state[8:37] - REST)[None, TO_POLICY], 10, axis=0).astype(np.float32),
            np.repeat(initial_state[43:72][None, TO_POLICY], 10, axis=0).astype(np.float32),
            np.zeros((10, 29), dtype=np.float32),
            np.repeat((-initial_rotation.as_matrix()[2])[None, :], 10, axis=0).astype(np.float32),
        ]

    def update(self, tick, state):
        frame = tick // DECIMATION
        future = np.minimum(frame + 5 * np.arange(10), len(self.reference_joints) - 1)
        rotation = Rotation.from_quat(state[4:8], scalar_first=True)
        orientation = (rotation.inv() * self.reference_rotation[future]).as_matrix()

        # Input layout from the release observation configuration, with unused
        # modalities left at zero. This uses the robot reference encoder (mode 0).
        self.encoder_input[0, 4:294] = self.reference_joints[future].ravel()
        self.encoder_input[0, 294:584] = self.reference_velocities[future].ravel()
        self.encoder_input[0, 601:661] = orientation[:, :, :2].ravel()
        tokens = self.encoder.run(None, {"obs_dict": self.encoder_input})[0]

        observations = (
            state[40:43], (state[8:37] - REST)[TO_POLICY], state[43:72][TO_POLICY],
            self.last_action, -rotation.as_matrix()[2],
        )
        offset = 64
        self.decoder_input[0, :offset] = tokens[0]
        for history, observation in zip(self.history, observations):
            history[:-1] = history[1:]
            history[-1] = observation
            self.decoder_input[0, offset:offset + history.size] = history.ravel()
            offset += history.size
        self.last_action = self.decoder.run(None, {"obs_dict": self.decoder_input})[0][0]
        self.target = REST + ACTION_SCALE * self.last_action[TO_DEVICE]

    def step(self, state):
        tick = round(state[0] / DT)
        if tick % DECIMATION == 0:
            self.update(tick, state)
        torque = KP * (self.target - state[8:37]) - KD * state[43:72]
        return np.clip(torque, -TORQUE_LIMIT, TORQUE_LIMIT)


def tracking_errors(controller, poses, reference):
    """Measure world-space pose errors from the recorded generalized positions."""
    model = controller.model
    data = mj.MjData(model)
    ids = controller.motion.body_ids
    reference_xyz = reference["xyz"]
    reference_wxyz = reference["wxyz"]
    positions = np.empty_like(reference_xyz)
    orientations = np.empty_like(reference_wxyz)
    for frame, pose in enumerate(poses):
        data.qpos[:] = pose
        mj.mj_kinematics(model, data)
        positions[frame] = data.xpos[ids]
        orientations[frame] = data.xquat[ids]
    position_error = np.linalg.norm(positions - reference_xyz, axis=-1).mean()
    measured = Rotation.from_quat(orientations.reshape(-1, 4), scalar_first=True)
    target = Rotation.from_quat(reference_wxyz.reshape(-1, 4), scalar_first=True)
    angle_error = np.degrees((measured.inv() * target).magnitude().mean())
    return position_error, angle_error


def main():
    active = None
    recorded_poses = []
    min_height = np.inf
    peak_stand_speed = 0.0
    peak_stand_rate = 0.0
    with np.load(ROOT / "reference.npz") as reference:
        times = reference["time"]
        for state in states():
            time = state[0]
            tick = round(time / DT)
            if active is None:
                active = SonicWarmup(state)
            if tick == WARMUP_TICK:
                # The initial stance is wider than the reference and settles on
                # the floor during the first 200 ms.
                active = WholeBody(state)

            min_height = min(min_height, state[3])
            if tick % DECIMATION == 0 and tick // DECIMATION < len(times):
                recorded_poses.append(state[1:37].copy())
            if time >= times[-1] + 1.0:
                peak_stand_speed = max(peak_stand_speed, np.linalg.norm(state[37:40]))
                peak_stand_rate = max(peak_stand_rate, np.linalg.norm(state[40:43]))
            if tick % 500 == 0:
                print(f"{time:.0f} s pelvis {state[1:4].round(4).tolist()}", file=sys.stderr)
            if time >= END_TIME:
                if len(recorded_poses) == len(times):
                    position_error, angle_error = tracking_errors(active, recorded_poses, reference)
                    print(
                        f"Mean tracking error over {len(times)} frames "
                        f"{position_error:.4f} m, {angle_error:.2f} deg.",
                        file=sys.stderr,
                    )
                print(
                    f"Minimum pelvis height {min_height:.4f} m. "
                    f"Standing peak pelvis speed {peak_stand_speed:.5f} m/s, "
                    f"angular speed {peak_stand_rate:.5f} rad/s.",
                    file=sys.stderr,
                )
                return
            send(active.step(state))


if __name__ == "__main__":
    main()
