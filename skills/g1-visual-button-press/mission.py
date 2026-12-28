"""Compose the authorized G1 following, RGB-D localization and wrist controller."""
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

from button_vision import ButtonVision
from follow import Follow
from g1_run import LowLevel
from press import Press
from recovery import FollowRecovery
from walker import Walker, down_vector


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('evidence', type=Path)
    parser.add_argument('--button-only', action='store_true')
    parser.add_argument('--seconds', type=float, default=200.)
    parser.add_argument('--hold', type=float, default=12.)
    args = parser.parse_args()
    stop = Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    rclpy.init()
    vision = ButtonVision()
    executor = SingleThreadedExecutor()
    executor.add_node(vision)
    worker = Thread(target=vision.spin, args=(executor, stop), daemon=True)
    worker.start()
    walker = Walker('artifact-cache')
    robot = LowLevel(int(os.environ['G1_SDK_DOMAIN_ID']), walker)
    follow = Follow(args.evidence, args.hold, 1.46)
    press = Press(args.evidence)
    recovery = FollowRecovery()
    command = np.zeros(3)
    targets = None
    last_tick, last_sent, last_report = -1000, 0., -2.
    start = time.monotonic()
    terminal_time = None
    t = 0.
    reason = 'signal'
    try:
        while not stop.is_set():
            now = time.monotonic()
            if robot.latest is None or (targets is None and vision.observation is None):
                if now - start > 20:
                    reason = 'initial_observation_timeout'
                    break
                time.sleep(.003)
                continue
            received, state = robot.latest
            if now - received > 1.:
                reason = 'lowstate_lost'
                break
            t = state.tick*.001
            if t > args.seconds or now - start > max(100., 5*args.seconds):
                reason = 'time_limit'
                break
            if state.tick >= last_tick+20:
                last_tick = int(state.tick)
                quat = state.imu_state.quaternion
                q = np.array([x.q for x in state.motor_state[:29]])
                dq = np.array([x.dq for x in state.motor_state[:29]])
                down = down_vector(quat)
                if down[2] > -.73 or not np.all(np.isfinite(q)):
                    reason = 'orientation_guard'
                    break
                if not args.button_only and not follow.done:
                    follow.update(vision.frame, t)
                    requested, pitch, phase = follow.command.copy(), follow.pitch, 'follow'
                    if requested[1] == 0. and .17 < requested[0] < .255:
                        requested[0] = .255
                    requested = recovery.reacquire(vision.frame, follow, requested, t)
                    requested, pitch, recovering = recovery.stabilize(
                        vision.frame, down, requested, pitch, t)
                    if recovering:
                        phase = 'balance_recovery'
                        follow.anchor = None
                        follow.done = False
                    elif follow.done:
                        terminal_time = t
                else:
                    press.update(vision.observation, t)
                    requested, pitch, phase = press.command, press.pitch, press.phase
                if t < .65:
                    requested = np.zeros(3)
                command += np.clip(requested-command, [-.028, -.02, -.036], [.028, .02, .036])
                policy_q, policy_dq = q, dq
                if press.arm is not None:
                    slots = press.wrist.slots
                    policy_q, policy_dq = q.copy(), dq.copy()
                    nominal = np.empty(29)
                    nominal[walker.order] = walker.home
                    policy_q[slots] = nominal[slots]
                    policy_dq[slots] = 0.
                targets = walker.step(policy_q, policy_dq, state.imu_state.gyroscope, quat,
                                      command, pitch)
                press.arm_targets(q, targets, vision.torso, t)
                if press.wrist is not None:
                    indices = range(*press.wrist.slots.indices(29))
                    for offset, idx in enumerate(indices):
                        motor = robot.msg.motor_cmd[idx]
                        motor.kp = walker.kp[idx] if press.arm is None else (75. if offset < 4 else 50.)
                        motor.kd = walker.kd[idx] if press.arm is None else 7.
                if not np.all(np.isfinite(targets)):
                    reason = 'nonfinite_policy'
                    break
                robot.send(targets)
                last_sent = now
                if t >= last_report+1.:
                    print(json.dumps(dict(t=round(t, 3), phase=phase,
                        down=down.round(3).tolist(), command=command.round(3).tolist(),
                        range=follow.last_range, green=press.green_frames,
                        torso=vision.torso is not None)), flush=True)
                    last_report = t
                if press.done or press.failed:
                    reason = 'indicator_confirmed' if press.done else 'press_unconfirmed'
                    break
            elif targets is not None and now-last_sent >= .075:
                robot.send(targets)
                last_sent = now
            time.sleep(.0018)
    finally:
        stop.set()
        worker.join(timeout=1.)
        result = dict(result=reason, sim_time_s=round(t, 3),
                      terminal_time_s=terminal_time,
                      observed_target_displacement_m=round(follow.displacement, 3),
                      terminal_range_m=follow.last_range, press_phase=press.phase,
                      final_consecutive_green_frames=press.green_frames)
        (args.evidence / 'result.json').write_text(json.dumps(result, indent=2)+'\n')
        print(json.dumps(result), flush=True)
        follow.log.close()
        press.log.close()
    return 0 if reason == 'indicator_confirmed' else 2


if __name__ == '__main__':
    raise SystemExit(main())

