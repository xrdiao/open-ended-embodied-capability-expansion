"""Independent Go1 ROS commissioning client."""
import argparse
import array
import json
import math
from pathlib import Path
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState

from arm_client import Client


def commission(client, trace, result):
    checks = result['checks']
    imu, feet, foot_state, odometry = [], [], [], []
    client.sub(Odometry, 'odom', odometry.append)
    client.sub(JointState, 'foot/kinematics', foot_state.append)
    client.sub(Imu, 'imu/data_raw', imu.append)
    client.sub(JointState, 'foot/contact_force', feet.append)
    pub = client.create_publisher(TwistStamped, 'cmd_vel', 1)
    configuration = result['configuration'] = client.mode()
    client.wait(0.8)

    def send_for(v, seconds):
        start = time.time()
        deadline = time.monotonic() + seconds
        next_send = 0.
        while time.monotonic() < deadline:
            if v is not None and time.monotonic() >= next_send:
                msg = TwistStamped()
                msg.header.stamp = client.get_clock().now().to_msg()
                msg.header.frame_id = 'trunk'
                msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = v
                pub.publish(msg)
                next_send = time.monotonic() + 0.06
            rclpy.spin_once(client, timeout_sec=0.01)
        last = time.time()
        return [r for r in map(json.loads, trace.read_text().rpartition('\n')[0].splitlines()) if start <= r[0] <= last]

    def metrics(samples):
        a, b = samples[0], samples[-1]
        dx, dy = b[2] - a[2], b[3] - a[3]
        return {
            'start': a, 'end': b, 'x': math.cos(a[5])*dx + math.sin(a[5])*dy,
            'y': -math.sin(a[5])*dx + math.cos(a[5])*dy,
            'yaw': math.atan2(math.sin(b[5]-a[5]), math.cos(b[5]-a[5])),
            'min_height': min(r[4] for r in samples), 'min_upright': min(r[7] for r in samples),
            'non_foot_contacts': sum(r[6] for r in samples),
        }

    client.mode('crouch')
    crouching = metrics(send_for(None, 1.4))
    client.mode('stand')
    standing = metrics(send_for(None, 1.4))
    checks['posture_transition'] = {
        'crouch': crouching, 'stand': standing,
        'pass': standing['end'][4] - crouching['end'][4] > 0.07
        and standing['end'][4] > 0.22 and standing['min_upright'] > 0.85,
    }
    client.mode('high')
    client.wait(0.5)
    for label, cmd, axis, sign in [
        ('forward', (0.35, 0., 0.), 'x', 1),
        ('backward', (-0.35, 0., 0.), 'x', -1),
        ('strafe', (0., 0.30, 0.), 'y', 1),
        ('turn', (0., 0., 0.65), 'yaw', 1),
    ]:
        estimates_before = odometry[-1].pose.pose.position
        row = metrics(send_for(cmd, 2.0))
        estimates_after = odometry[-1].pose.pose.position
        if label == 'forward':
            distance = math.hypot(estimates_after.x - estimates_before.x, estimates_after.y - estimates_before.y)
            checks['contact_odometry'] = {
                'estimated_distance_m': distance, 'physical_distance_m': math.hypot(row['x'], row['y']),
                'pass': abs(distance-math.hypot(row['x'], row['y'])) < 0.23 and distance > 0.16
                and 'trunk' in client.frames,
            }
        row['pass'] = sign * row[axis] > 0.17 and row['min_upright'] > 0.85 and row['min_height'] > 0.22
        checks[label] = row
        client.wait(0.95)
        drift = metrics(send_for(None, 0.6))
        drift['pass'] = (math.hypot(drift['x'], drift['y']) < 0.10 and abs(drift['yaw']) < 0.18
                         and drift['min_height'] > 0.22)
        checks[label + '_watchdog'] = drift

    checks['feedback'] = {
        'imu_messages': len(imu), 'foot_messages': len(feet),
        'feet': list(feet[-1].name),
        'max_normal_force_n': [max(msg.effort[i] for msg in feet) for i in range(4)],
        'joint_state_hz': (len(client.times) - 1) / (client.times[-1] - client.times[0]),
        'pass': bool(imu) and all(max(msg.effort[i] for msg in feet) > 15. for i in range(4))
        and all(math.isfinite(m.linear_acceleration.z) and m.orientation_covariance[0] < 0 for m in imu),
    }
    last = foot_state[-1]
    checks['foot_kinematics'] = {'frames': len(foot_state), 'position': list(last.position),
                                'velocity': list(last.velocity), 'pass': len(last.position) == 12
                                and last.header.frame_id == 'trunk' and
                                all(math.isfinite(v) for v in [*last.position, *last.velocity])}
    before = client.mode('low_level')
    send_for((0.3, 0., 0.), 0.10)
    rejected = client.mode()
    checks['mode_conflict'] = {'before': before, 'after': rejected,
                               'pass': before['accepted'] == rejected['accepted']
                               and rejected['rejected'] > before['rejected']}
    q = client.q(configuration['joint_order'])
    kp, kd = [35.] * 12, [3.] * 12
    upper = configuration['joint_limits'][0][1]
    q[0] = min(upper, q[0] + 0.08)
    command = {'q': q, 'dq': [0.02] + [0.] * 11,
               'kp': kp, 'kd': kd, 'tau': [1.5] + [0.] * 11}
    client.wait(0.21, command)
    after = client.mode()
    checks['pd'] = {'command': command, 'effort_nm': list(client.state.effort),
                    'position': list(client.state.position), 'before': rejected, 'after': after,
                    'pass': after['accepted'] >= rejected['accepted'] + 2
                    and max(map(abs, client.state.effort)) > 0.5}
    row = metrics(send_for(None, 0.85))
    row['mode'] = client.mode()['mode']
    row['pass'] = row['mode'] == 'damp'
    checks['low_watchdog'] = row
    client.mode('stand')
    direct_stand = metrics(send_for(None, 1.8))
    client.mode('high')
    direct_walk = metrics(send_for((0.28, 0., 0.), 1.6))
    checks['direct_reacquisition'] = {
        'standing': direct_stand, 'walking': direct_walk,
        'pass': direct_stand['end'][4] > 0.22 and direct_walk['x'] > 0.13
        and direct_walk['min_upright'] > 0.85,
    }
    reset = client.mode('reset')
    row = metrics(send_for((0.35, 0., 0.), 2.0))
    row['pass'] = reset['mode'] == 'high' and row['x'] > 0.17 and row['min_height'] > 0.22
    checks['reset_and_recovery'] = row
    stop = client.mode('stop')
    client.wait(0.75)
    paused = metrics(send_for((0.35, 0., 0.), 0.65))
    status = client.mode()
    checks['motion_inhibited'] = {
        'trace': paused, 'accepted_before': stop['accepted'], 'accepted_after': status['accepted'],
        'pass': status['mode'] == 'stopped' and status['accepted'] == stop['accepted']
        and status['rejected'] > stop['rejected'] and math.hypot(paused['x'], paused['y']) < 0.09,
    }
    eyes = ('face', 'chin', 'left', 'right', 'rearDown')
    images, infos = {}, {}
    channels = [name + suffix for name in eyes for suffix in ('', '_depth')]
    for name in channels:
        client.sub(Image, f'camera/{name}/image_raw',
                   lambda msg, name=name: images.setdefault(name, []).append(msg))
        client.sub(CameraInfo, f'camera/{name}/camera_info',
                   lambda msg, name=name: infos.setdefault(name, []).append(msg))
    client.wait(3.2)
    checks['camera_streams'] = []
    for name in channels:
        key = lambda message: (message.header.stamp.sec, message.header.stamp.nanosec)
        info_by_stamp = {key(i): i for i in infos.get(name, [])}
        matches = [msg for msg in images.get(name, []) if key(msg) in info_by_stamp]
        row = {'stream': name, 'matches': len(matches), 'pass': False}
        if matches:
            img = matches[-1]
            info = info_by_stamp[key(img)]
            depth = name.endswith('_depth')
            payload = array.array('f')
            if depth:
                payload.frombytes(img.data.tobytes())
            row.update(encoding=img.encoding, frame=img.header.frame_id, fx=info.k[0], pixels=img.width*img.height,
                       finite_depth_pixels=sum(math.isfinite(x) for x in payload) if depth else None)
            row['pass'] = (len(matches) >= 4 and row['frame'] in client.frames and info.k[0] > 0
                           and img.encoding == ('32FC1' if depth else 'rgb8')
                           and len(img.data) == img.width*img.height*(4 if depth else 3))
        checks['camera_streams'].append(row)
    checks['camera_depth_observation'] = {
        'pass': sum((row.get('finite_depth_pixels') or 0) > 30
                    for row in checks['camera_streams']) >= 2,
    }
    checks['stop'] = {'pass': client.mode('stop')['mode'] == 'stopped'}


def main():
    p = argparse.ArgumentParser()
    p.add_argument('trace', type=Path)
    p.add_argument('output', type=Path)
    args = p.parse_args()
    rclpy.init()
    client = Client()
    result = {'status': 'INCOMPLETE', 'checks': {}}
    try:
        commission(client, args.trace, result)
    except Exception as err:
        result['error'] = repr(err)
    finally:
        args.output.write_text(json.dumps(result, indent=2) + '\n')
        client.destroy_node()
        rclpy.shutdown()
    print(result.get('error', 'checks recorded'))


if __name__ == '__main__':
    main()
