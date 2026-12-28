"""Independent ROS client. No MuJoCo or server imports."""
import argparse
import array
import json
import math
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage


class Client(Node):
    def __init__(self):
        super().__init__('commissioning_client')
        self.state = None
        self.effort_command = None
        self.gripper = None
        self.frames = {}
        self.images = {}
        self.info = {}
        self.times = []
        self.velocity_samples = None
        self.pub = self.create_publisher(String, 'command', 1)
        self.sub(JointState, 'joint_states', self.joints)
        self.sub(JointState, 'joint_effort_command', lambda msg: setattr(self, 'effort_command', msg))
        self.sub(JointState, 'gripper_state', lambda msg: setattr(self, 'gripper', msg))
        self.sub(TFMessage, 'tf', lambda msg: self.frames.update(
            (t.child_frame_id, t) for t in msg.transforms))

    def sub(self, cls, topic, callback):
        self.create_subscription(cls, topic, callback, qos_profile_sensor_data)

    def joints(self, message):
        self.state = message
        if self.velocity_samples is not None:
            self.velocity_samples.append(dict(zip(message.name, message.velocity)))
        self.times.append(message.header.stamp.sec + message.header.stamp.nanosec / 1e9)

    def mode(self, name='status', unsupported=False, raw=False):
        client = self.create_client(Trigger, 'control/' + name)
        if not client.wait_for_service(timeout_sec=5):
            raise RuntimeError(f'service unavailable: {name}')
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=4)
        self.destroy_client(client)
        result = future.result()
        if result is None or result.success == unsupported:
            raise RuntimeError(f'unexpected response: {name}: {result}')
        return result.message if unsupported or raw else json.loads(result.message)

    def wait(self, duration, command=None):
        deadline = time.monotonic() + duration
        next_command = 0
        while time.monotonic() < deadline:
            if command is not None and time.monotonic() > next_command:
                self.pub.publish(String(data=json.dumps({'stamp_ns': time.time_ns(), **command})))
                next_command = time.monotonic() + 0.10
            rclpy.spin_once(self, timeout_sec=0.02)

    def q(self, names):
        return [self.state.position[self.state.name.index(name)] for name in names]

    def xyz(self, tool):
        pos = self.frames[tool].transform.translation
        return [pos.x, pos.y, pos.z]


def commission(client, output):
    status = client.mode()
    checks = output['checks']
    names = status['joint_order']
    client.wait(0.7)
    initial = client.q(names)
    target = [q + (0.055 if q + 0.055 < hi else -0.055)
              for q, (_, hi) in zip(initial, status['joint_limits'])]
    client.mode('position')
    client.wait(1.1, {'op': 'joint', 'q': target})
    observed = client.q(names)
    joint = []
    for name, q0, q1, q2 in zip(names, initial, target, observed):
        joint.append({'joint': name, 'before': q0, 'command': q1, 'after': q2,
                      'pass': (q2 - q0) * (q1 - q0) > 0 and abs(q2 - q1) < 0.032})
    checks['joint'] = joint
    grippers = status['gripper_order']
    if grippers:
        client.wait(1.1, {'op': 'gripper', 'value': [r[1] for r in status['gripper_ranges']]})
        fingers = [n for n in client.state.name if 'finger' in n or 'drive' in n]
        opened = client.q(fingers)
        client.wait(1.1, {'op': 'gripper', 'value': [r[0] for r in status['gripper_ranges']]})
        closed = client.q(fingers)
        checks['gripper'] = {'joints': fingers, 'open': opened, 'close': closed,
                             'pass': bool(fingers) and all(abs(a-b) > 0.004 for a, b in zip(opened, closed))}
    if status['robot'] == 'franka_emika_panda':
        measured = []
        for width in (0.065, 0.022):
            client.wait(0.9, {'op': 'gripper_width', 'width_m': width})
            measured.append({'target_m': width, 'width_m': client.gripper.position[0],
                             'effort_n': client.gripper.effort[0],
                             'pass': abs(width - client.gripper.position[0]) < 0.01})
        checks['gripper_width'] = measured
    checks['cartesian'] = []
    for i, tool in enumerate(status['tools']):
        xyz = client.xyz(tool)
        # Search directions with neutral 2 cm movements. Keep the first measured success.
        attempts = []
        for axis, direction in [(2, 1), (0, 1), (1, 1), (2, -1), (0, -1), (1, -1)]:
            target_xyz = xyz.copy()
            target_xyz[axis] += direction * 0.02
            client.mode('position')
            client.wait(1.2, {'op': 'cartesian', 'tool': i, 'xyz': target_xyz})
            actual = client.xyz(tool)
            passed = math.dist(target_xyz, actual) < 0.008 and math.dist(xyz, actual) > 0.012
            attempts.append({'before': xyz, 'command': target_xyz, 'after': actual,
                             'pass': passed, 'status': client.mode()})
            if passed:
                break
        checks['cartesian'].append({'tool': tool, 'attempts': attempts, 'pass': passed})

    checks['orientation'] = []
    for i, tool in enumerate(status['tools']):
        axes = (0, 1, 2) if status['robot'] == 'aloha' else (2,)
        for axis in axes:
            r = client.frames[tool].transform.rotation
            c, sine = math.cos(0.035), math.sin(0.035)
            coefficients = [0., 0., 0.]
            coefficients[axis] = sine
            a, b, d = coefficients
            wanted = [c*r.w - a*r.x - b*r.y - d*r.z, c*r.x + a*r.w + b*r.z - d*r.y,
                      c*r.y - a*r.z + b*r.w + d*r.x, c*r.z + a*r.y - b*r.x + d*r.w]
            xyz = client.xyz(tool)
            client.mode('position')
            pose_cmd = {'op': 'cartesian', 'tool': i, 'xyz': xyz, 'quaternion_wxyz': wanted}
            client.wait(1.1, pose_cmd)
            early = client.frames[tool].transform.rotation
            early_orientation = [early.w, early.x, early.y, early.z]
            if status['robot'] == 'aloha':
                # The pinned DYNAMIXEL wrist model has a lower bandwidth than the industrial drives.
                client.wait(1.4, pose_cmd)
            r1 = client.frames[tool].transform.rotation
            actual = [r1.w, r1.x, r1.y, r1.z]
            angular = lambda a, b: 2 * math.acos(min(1., abs(sum(x*y for x, y in zip(a, b)))))
            initial = [r.w, r.x, r.y, r.z]
            error = angular(actual, wanted)
            delta = angular(actual, initial)
            checks['orientation'].append({'tool': tool, 'axis': axis, 'target': wanted, 'actual': actual,
                                          'error_rad': error, 'delta_rad': delta,
                                          'error_at_1_1s_rad': angular(early_orientation, wanted),
                                          'pass': error < 0.04 and delta > 0.035})
    client.mode('position')
    before = client.mode()
    client.wait(0.2, {'op': 'pd'})
    client.wait(0.15, {'op': 'joint', 'q': [999.] * len(names)})
    client.wait(0.15, {'op': 'joint', 'q': target, 'stamp_ns': time.time_ns() - 1_000_000_000})
    after = client.mode()
    checks['rejections'] = {'before': before, 'after': after, 'pass':
                            after['accepted'] == before['accepted'] and after['rejected'] >= before['rejected'] + 3}
    client.wait(0.15, {'op': 'joint', 'q': target})
    client.wait(0.7)
    checks['timeout'] = {'result': client.mode(), 'pass': client.mode()['mode'] == 'hold'}

    if status['velocity_limit_rad_s'] is not None:
        client.mode('velocity')
        before = client.q(names)
        req = [0.18 if q < hi - 0.15 else -0.18
               for q, (_, hi) in zip(before, status['joint_limits'])]
        client.velocity_samples = []
        client.wait(0.55, {'op': 'velocity', 'dq': req})
        samples = client.velocity_samples[len(client.velocity_samples)//2:]
        client.velocity_samples = None
        after = client.q(names)
        speed = [sum(row[n] for row in samples) / len(samples) for n in names]
        peaks = [max(abs(row[n] - u) for row in samples) for n, u in zip(names, req)]
        checks['velocity'] = [
            {'joint': n, 'command_rad_s': u, 'observed_mean_rad_s': v, 'peak_error_rad_s': peak, 'displacement_rad': q1 - q0,
             'pass': (q1 - q0) * math.copysign(1., u) > 0.025 and abs(u - v) < 0.12}
            for n, u, q0, q1, v, peak in zip(names, req, before, after, speed, peaks)
        ]
        if status['robot'] == 'franka_fr3_duo':
            checks['velocity_tracking_peak'] = {
                'peak_error_rad_s': max(peaks), 'pass': max(peaks) < 0.12,
            }
        client.wait(0.7)
        first = client.q(names)
        client.wait(0.3)
        drift = max(abs(a - b) for a, b in zip(first, client.q(names)))
        checks['velocity_watchdog'] = {'mode': client.mode()['mode'], 'drift_rad': drift,
                                      'pass': client.mode()['mode'] == 'hold' and drift < 0.025}
    if status['torque_limits'] is None:
        checks['low_level_denial'] = {'result': client.mode('low_level', unsupported=True), 'pass': True}
    else:
        client.mode('low_level')
        q = client.q(names)
        tau = [0.] * len(names)
        tau[0] = 2.
        before = client.mode()
        client.wait(0.18, {'op': 'pd', 'q': q, 'dq': [0.] * len(names), 'kp': [0.] * len(names),
                           'kd': [0.] * len(names), 'tau': tau})
        effort = client.effort_command.effort[0]
        physical_effort = client.state.effort[client.state.name.index(names[0])]
        after = client.mode()
        client.wait(0.7)
        checks['low_level_torque'] = {
            'joint': names[0], 'requested_nm': tau[0], 'effort_nm': effort, 'total_physical_effort_nm': physical_effort,
            'position_before': q[0], 'position_after_hold': client.q(names)[0],
            'accepted': after['accepted'] - before['accepted'], 'after_timeout': client.mode()['mode'],
            'pass': abs(effort - 2.) < 0.05 and after['accepted'] > before['accepted']
            and client.mode()['mode'] == 'hold',
        }

        for label, use_position in [('kp', True), ('kd', False)]:
            client.mode('low_level')
            q = client.q(names)
            n = len(q)
            sign = [1 if pos + 0.12 < hi else -1 for pos, (_, hi) in zip(q, status['joint_limits'])]
            cmd = {
                'op': 'pd',
                'q': [x + 0.10 * direction for x, direction in zip(q, sign)] if use_position else q,
                'dq': [0.] * n if use_position else [0.8 * direction for direction in sign],
                'kp': [18.] * n if use_position else [0.] * n,
                'kd': [0.] * n if use_position else [2.] * n,
                'tau': [0.] * n,
            }
            client.wait(0.11, cmd)
            samples = []
            for i, name in enumerate(names):
                j = client.state.name.index(name)
                measured_q, measured_dq = client.state.position[j], client.state.velocity[j]
                expected = cmd['kp'][i] * (cmd['q'][i] - measured_q) + cmd['kd'][i] * (cmd['dq'][i] - measured_dq)
                limit = status['torque_limits'][i]
                expected = min(limit, max(-limit, expected))
                applied = client.effort_command.effort[i]
                samples.append({'joint': name, 'effort_nm': applied, 'expected_nm': expected,
                                'q': measured_q, 'dq': measured_dq,
                                'pass': abs(applied - expected) < 0.9})
            checks['low_level_' + label] = samples
            client.mode('hold')

    if status['robot'] == 'aloha':
        channels = [name + suffix
                    for name in ('wrist_cam_left', 'wrist_cam_right', 'overhead_cam', 'worms_eye_cam')
                    for suffix in ('', '_depth')]
        for name in channels:
            client.sub(Image, f'camera/{name}/image_raw',
                       lambda msg, name=name: client.images.setdefault(name, []).append(msg))
            client.sub(CameraInfo, f'camera/{name}/camera_info',
                       lambda msg, name=name: client.info.setdefault(name, []).append(msg))
        client.wait(3.0)
        checks['cameras'] = []
        for name in channels:
            images = client.images.get(name, [])
            infos = client.info.get(name, [])
            by_stamp = {(i.header.stamp.sec, i.header.stamp.nanosec): i for i in infos}
            pairs = [(m, by_stamp[(m.header.stamp.sec, m.header.stamp.nanosec)]) for m in images
                     if (m.header.stamp.sec, m.header.stamp.nanosec) in by_stamp]
            row = {'name': name, 'frames': len(images), 'matched_stamps': len(pairs), 'pass': False}
            if pairs:
                image, info = pairs[-1]
                if name.endswith('_depth'):
                    values = array.array('f')
                    values.frombytes(image.data.tobytes())
                    signal = sum(math.isfinite(v) and v > 0 for v in values)
                    expected_encoding = '32FC1'
                else:
                    signal = len(set(image.data))
                    expected_encoding = 'rgb8'
                row.update(width=image.width, height=image.height, k=list(info.k),
                           frame=image.header.frame_id, bytes=len(image.data),
                           encoding=image.encoding, signal=signal)
                row['pass'] = (len(pairs) > 3 and signal > 5 and image.encoding == expected_encoding
                               and image.header.frame_id in client.frames)
            checks['cameras'].append(row)

    checks['stop'] = {'pass': client.mode('hold')['mode'] == 'hold'}
    output['joint_state_hz'] = (len(client.times) - 1) / (client.times[-1] - client.times[0])
    output['joint_states'] = len(client.times)
    output['configuration'] = status


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    rclpy.init()
    client = Client()
    result = {'status': 'INCOMPLETE', 'checks': {}}
    try:
        commission(client, result)
    except Exception as error:
        result['error'] = repr(error)
    finally:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, indent=2) + '\n')
        client.destroy_node()
        rclpy.shutdown()
    for name, rows in result['checks'].items():
        print(name, all(row['pass'] for row in (rows if isinstance(rows, list) else [rows])))
    if 'error' in result:
        print(result['error'])
        raise SystemExit(1)


if __name__ == '__main__':
    main()
