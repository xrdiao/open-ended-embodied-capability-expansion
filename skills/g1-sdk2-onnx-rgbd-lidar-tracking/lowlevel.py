"""Unitree G1 29-DoF SDK2/ONNX velocity policy adapter for the public simulation."""
import os
import sys
import time
from pathlib import Path
from xml.etree import ElementTree

import numpy as np
import yaml
from scipy.spatial.transform import Rotation
from unitree_sdk2py.core import channel
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
from unitree_sdk2py.utils.crc import CRC

LOOPBACK = (
    '<CycloneDDS><Domain Id="any"><General><Interfaces>'
    '<NetworkInterface name="$__IF_NAME__$" multicast="true"/>'
    '</Interfaces></General></Domain></CycloneDDS>'
)


class G1LowLevel:
    """Read public LowState and send CRC-protected PR-mode joint targets."""

    def __init__(self, domain):
        channel.ChannelConfigHasInterface = LOOPBACK
        channel.ChannelFactoryInitialize(domain, "lo")
        self.state = None
        self.sub = channel.ChannelSubscriber("rt/lowstate", LowState_)
        self.sub.Init(self._read)
        self.pub = channel.ChannelPublisher("rt/lowcmd", LowCmd_)
        self.pub.Init()
        self.packet = unitree_hg_msg_dds__LowCmd_()
        self.packet.mode_pr = 0
        self.packet.mode_machine = 0
        self.crc = CRC()
        for motor in self.packet.motor_cmd[:29]:
            motor.mode = 1

    def _read(self, state):
        self.state = time.monotonic(), state

    def wait_state(self, seconds=8):
        end = time.monotonic() + seconds
        while self.state is None and time.monotonic() < end:
            time.sleep(.01)
        if self.state is None:
            raise TimeoutError("No SDK2 LowState on loopback")
        return self.state[1]

    def send(self, q, kp, kd):
        for motor, position, stiffness, damping in zip(
            self.packet.motor_cmd[:29], q, kp, kd
        ):
            motor.q = float(position)
            motor.kp = float(stiffness)
            motor.kd = float(damping)
        self.packet.crc = self.crc.Crc(self.packet)
        return self.pub.Write(self.packet)

    def close(self):
        self.sub.Close()
        self.pub.Close()


def read_state(state):
    fields = [(motor.q, motor.dq) for motor in state.motor_state[:29]]
    q, dq = np.asarray(fields).T
    quat = state.imu_state.quaternion
    rotation = Rotation.from_quat([quat[1], quat[2], quat[3], quat[0]])
    return q, dq, rotation, np.asarray(state.imu_state.gyroscope)


def load_gait(model_path, skill_dir):
    skill_dir = Path(skill_dir).resolve()
    sys.path.insert(0, str(skill_dir))
    from onnx_gait import BODY_JOINTS, VelocityGait

    model = ElementTree.parse(model_path)
    joints = {joint.get("name"): joint for joint in model.iter("joint")}
    assets = skill_dir / "policy"
    config_path = assets / "deploy.yaml"
    config = yaml.safe_load(config_path.read_text())
    q_default = np.empty(29)
    q_default[config["joint_ids_map"]] = config["default_joint_pos"]
    actuators = [
        {
            "name": name,
            "kp": kp,
            "kv": kd,
            "command_range": [float(n) for n in joints[name].get("range").split()],
            "actuator_force_range": [
                float(n) for n in joints[name].get("actuatorfrcrange").split()
            ],
        }
        for name, kp, kd in zip(BODY_JOINTS, config["stiffness"], config["damping"])
    ]
    return VelocityGait(
        assets / "policy.onnx", config_path, actuators, q_default, style="direct"
    )


def default_io():
    return G1LowLevel(int(os.environ["G1_SDK_DOMAIN_ID"]))

