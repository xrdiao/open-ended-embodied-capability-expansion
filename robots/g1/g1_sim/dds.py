"""Unitree SDK2 wire contract on a loopback-only DDS domain."""

import json
from threading import Lock
import time

import numpy as np
from unitree_sdk2py.core import channel
from unitree_sdk2py.g1.loco import g1_loco_api as api
from unitree_sdk2py.idl.default import (unitree_hg_msg_dds__LowState_, unitree_hg_msg_dds__HandState_,
                                       unitree_hg_msg_dds__MotorState_)
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import HandCmd_, HandState_, LowCmd_, LowState_
from unitree_sdk2py.rpc.internal import RPC_ERR_SERVER_API_PARAMETER
from unitree_sdk2py.rpc.server import Server
from unitree_sdk2py.utils.crc import CRC


def initialize(domain):
    if not 1 <= domain <= 230:
        raise ValueError("Select an isolated DDS domain between 1 and 230")
    channel.ChannelConfigHasInterface = """
    <CycloneDDS><Domain Id="any">
      <General><Interfaces><NetworkInterface name="$__IF_NAME__$" multicast="true"/>
      </Interfaces></General>
    </Domain></CycloneDDS>
    """
    channel.ChannelFactoryInitialize(domain, "lo")


class DdsBridge:
    def __init__(self, plant):
        self.plant = plant
        self.lock = Lock()
        self.crc = CRC()
        self.publisher = channel.ChannelPublisher("rt/lowstate", LowState_)
        self.publisher.Init()
        self.sub = channel.ChannelSubscriber("rt/lowcmd", LowCmd_)
        self.sub.Init(self.receive, 1)
        self.hand_links = {}
        for side in plant.finger_actuators:
            tx = channel.ChannelPublisher(f"rt/dex3/{side}/state", HandState_)
            tx.Init()
            rx = channel.ChannelSubscriber(f"rt/dex3/{side}/cmd", HandCmd_)
            rx.Init(lambda msg, side=side: self.receive_hand(side, msg), 1)
            self.hand_links[side] = tx, rx
        self.server = Server(api.LOCO_SERVICE_NAME)
        self.server._SetApiVersion(api.LOCO_API_VERSION)
        handlers = {
            api.ROBOT_API_ID_LOCO_GET_FSM_ID: self.fsm,
            api.ROBOT_API_ID_LOCO_GET_FSM_MODE: self.fsm,
            api.ROBOT_API_ID_LOCO_SET_FSM_ID: self.set_fsm,
            api.ROBOT_API_ID_LOCO_SET_VELOCITY: self.velocity,
            api.ROBOT_API_ID_LOCO_SWITCH_TO_USER_CTRL: lambda _: self.plant.set_mode("low"),
            api.ROBOT_API_ID_LOCO_SWITCH_TO_INTERNAL_CTRL: self.internal,
        }
        for key, fn in handlers.items():
            self.server._RegistHandler(key, self.rpc(fn), False)
        self.server.Start()

    def rpc(self, fn):
        def handle(raw):
            try:
                with self.lock:
                    value = fn(json.loads(raw))
            except (KeyError, TypeError, ValueError):
                value = False
            if value is False:
                return RPC_ERR_SERVER_API_PARAMETER, ""
            return 0, json.dumps({"data": value})
        return handle

    def fsm(self, _):
        return {"high": 500, "low": 0, "damp": 1}[self.plant.mode]

    def set_fsm(self, args):
        if args["data"] == 706:
            return self.plant.crouch(not self.plant.crouch_requested)
        mode = {1: "damp", 500: "high"}.get(args["data"])
        return self.plant.set_mode(mode)

    def internal(self, args):
        mode = {0: "high", 1: "damp", 2: "high"}.get(args["data"])
        return self.plant.set_mode(mode)

    def velocity(self, args):
        duration = float(args["duration"])
        if not np.isfinite(duration) or duration <= 0 or not self.plant.move(args["velocity"]):
            return False
        self.plant.deadline = time.monotonic() + min(duration, 0.4)
        return True

    def receive(self, msg):
        with self.lock:
            motors = msg.motor_cmd
            if (msg.crc != self.crc.Crc(msg) or msg.mode_pr != 0 or msg.mode_machine != 0
                    or any(m.mode not in (0, 1) for m in motors[:29])
                    or any(m.mode != 0 for m in motors[29:])):
                self.plant.rejected += 1
                return
            self.plant.low([[getattr(m, field) if m.mode else 0. for m in motors[:29]]
                            for field in ("q", "dq", "kp", "kd", "tau")])

    def receive_hand(self, side, msg):
        if len(msg.motor_cmd) != 7:
            return
        order = [0, 1, 2, 5, 6, 3, 4] if side == "left" else list(range(7))
        motors = [msg.motor_cmd[i] for i in order]
        values = np.array([[getattr(m, field) for m in motors] for field in ("q", "dq", "kp", "kd", "tau")])
        with self.lock:
            self.plant.hand_packet(side, values)

    def publish(self):
        p = self.plant
        msg = unitree_hg_msg_dds__LowState_()
        msg.tick = int(round(p.d.time * 1000)) % (2**32)
        msg.imu_state.quaternion = p.attitude.quat.tolist()
        msg.imu_state.gyroscope = p.d.sensor("imu_gyro").data.tolist()
        msg.imu_state.accelerometer = p.d.sensor("imu_acc").data.tolist()
        for i, state in enumerate(msg.motor_state[:29]):
            state.mode = 1
            state.q = float(p.d.qpos[p.qadr[i]])
            state.dq = float(p.d.qvel[p.vadr[i]])
            state.ddq = float(p.d.qacc[p.vadr[i]])
            state.tau_est = float(p.d.actuator_force[p.body[i]])
        msg.crc = self.crc.Crc(msg)
        self.publisher.Write(msg)
        if p.tick % 5 == 0:
            for side, (tx, _) in self.hand_links.items():
                ids = p.finger_actuators[side]
                if side == "left":
                    ids = ids[[0, 1, 2, 5, 6, 3, 4]]
                state = unitree_hg_msg_dds__HandState_()
                state.press_sensor_state = []
                state.motor_state = []
                for i in ids:
                    joint = p.m.actuator_trnid[i, 0]
                    qaddr, vaddr = p.m.jnt_qposadr[joint], p.m.jnt_dofadr[joint]
                    motor = unitree_hg_msg_dds__MotorState_()
                    motor.mode = 1
                    motor.q = float(p.d.qpos[qaddr])
                    motor.dq = float(p.d.qvel[vaddr])
                    motor.ddq = float(p.d.qacc[vaddr])
                    motor.tau_est = float(p.d.actuator_force[i])
                    state.motor_state.append(motor)
                tx.Write(state)
