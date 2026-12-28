"""Run one local RGB-D following controller on the isolated G1 simulator domains."""
import argparse
import json
import os
from pathlib import Path
import signal
from threading import Event, Thread
import time

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from unitree_sdk2py.core import channel
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
from unitree_sdk2py.utils.crc import CRC

from follow import Follow
from vision import Vision
from walker import Walker, down_vector


class LowLevel:
    def __init__(self, domain, walker):
        channel.ChannelConfigHasInterface = (
            '<CycloneDDS><Domain Id="any"><General><Interfaces>'
            '<NetworkInterface name="$__IF_NAME__$" multicast="true"/>'
            '</Interfaces></General></Domain></CycloneDDS>')
        channel.ChannelFactoryInitialize(domain, 'lo')
        self.pub = channel.ChannelPublisher('rt/lowcmd', LowCmd_)
        self.pub.Init()
        self.sub = channel.ChannelSubscriber('rt/lowstate', LowState_)
        self.latest = None
        self.sub.Init(self.receive, 1)
        self.msg = unitree_hg_msg_dds__LowCmd_()
        self.msg.mode_pr = 0
        self.msg.mode_machine = 0
        for motor, kp, kd in zip(self.msg.motor_cmd, walker.kp, walker.kd):
            motor.mode = 1
            motor.kp = float(kp)
            motor.kd = float(kd)
        self.crc = CRC()

    def receive(self, state):
        self.latest = (time.monotonic(), state)

    def send(self, targets):
        for motor, q in zip(self.msg.motor_cmd, targets):
            motor.q = float(q)
        self.msg.crc = self.crc.Crc(self.msg)
        self.pub.Write(self.msg)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('evidence', type=Path)
    parser.add_argument('--seconds', type=float, default=150.)
    parser.add_argument('--hold', type=float, default=14.)
    parser.add_argument('--distance', type=float, default=1.24)
    args = parser.parse_args()
    stop = Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    rclpy.init()
    vision = Vision()
    executor = SingleThreadedExecutor()
    executor.add_node(vision)
    worker = Thread(target=vision.spin, args=(executor, stop), daemon=True)
    worker.start()
    walker = Walker('artifact-cache')
    robot = LowLevel(int(os.environ['G1_SDK_DOMAIN_ID']), walker)
    follow = Follow(args.evidence, args.hold, args.distance)
    command = np.zeros(3)
    targets = None
    last_tick, last_sent = -1000, 0.
    start = time.monotonic()
    last_report = -2.
    t = 0.
    reason = 'signal'
    try:
        while not stop.is_set():
            now = time.monotonic()
            if robot.latest is None or (targets is None and vision.frame is None):
                if now - start > 18:
                    reason = 'initial_observation_timeout'
                    print('startup', robot.latest is not None,
                          vision.odom is not None, vision.info is not None,
                          [list(x.keys())[-3:] for x in vision.images], flush=True)
                    break
                time.sleep(.003)
                continue
            received, state = robot.latest
            if now - received > 2.:
                reason = 'lowstate_lost'
                break
            t = state.tick*.001
            if t > args.seconds or now - start > max(110., 4.5*args.seconds):
                reason = 'time_limit'
                break
            if state.tick >= last_tick+20:
                last_tick = int(state.tick)
                quat = state.imu_state.quaternion
                q = np.array([x.q for x in state.motor_state[:29]])
                dq = np.array([x.dq for x in state.motor_state[:29]])
                down = down_vector(quat)
                if down[2] > -.65 or not np.all(np.isfinite(q)):
                    reason = 'orientation_guard'
                    break
                follow.update(vision.frame, t)
                requested = follow.command if t > 0.65 else np.zeros(3)
                command += np.clip(requested-command, [-.028, -.02, -.036], [.028, .02, .036])
                targets = walker.step(q, dq, state.imu_state.gyroscope, quat,
                                      command, follow.pitch)
                if not np.all(np.isfinite(targets)):
                    reason = 'nonfinite_policy'
                    break
                robot.send(targets)
                last_sent = now
                if t >= last_report+1.:
                    print(json.dumps({'t':round(t,3), 'down':down.round(3).tolist(),
                                      'waist_pitch':round(q[14],3),
                                      'command':command.round(3).tolist(),
                                      'range':follow.last_range, 'target_move':follow.displacement}),
                          flush=True)
                    last_report = t
                if follow.done:
                    reason = 'terminal_hold'
                    break
            elif targets is not None and now-last_sent >= .075:
                robot.send(targets)
                last_sent = now
            time.sleep(.0018)

    finally:
        stop.set()
        worker.join(timeout=1.)
        result = {'result':reason, 'sim_time_s':round(t,3),
                  'observed_target_displacement_m':round(follow.displacement,3),
                  'last_range_m':follow.last_range}
        (args.evidence / 'result.json').write_text(json.dumps(result, indent=2)+'\n')
        print(json.dumps(result), flush=True)
        follow.log.close()
    return 0 if reason == 'terminal_hold' else 2


if __name__ == '__main__':
    raise SystemExit(main())

