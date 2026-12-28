"""Wheel/arm commissioning through ROS, with a separate supervisor trajectory."""
import argparse
import json
import math
from pathlib import Path
import time

import rclpy
from geometry_msgs.msg import PointStamped, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan

from arm_client import Client


def run(client, robot, trace, result):
    rows = result['checks']
    odom = []
    imu = []
    client.sub(Odometry, 'odom', odom.append)
    client.sub(Imu, 'imu/data_raw', imu.append)
    drive = client.create_publisher(TwistStamped, 'cmd_vel', 1)
    arm = client.create_publisher(JointState, 'actuator_position', 1)
    config = client.mode()
    result['configuration'] = config
    client.wait(0.6)
    base = odom[-1].child_frame_id
    client.mode('enable', raw=True)

    def interval(seconds, send=None):
        start = time.monotonic()
        next_command = 0.
        wall_start = time.time()
        while time.monotonic() - start < seconds:
            if send and time.monotonic() > next_command:
                send()
                next_command = time.monotonic() + 0.07
            rclpy.spin_once(client, timeout_sec=0.02)
        return wall_start, time.time()

    def motion(x, y, w, old=False):
        msg = TwistStamped()
        msg.header.stamp = client.get_clock().now().to_msg()
        if old:
            msg.header.stamp.sec -= 2
        msg.header.frame_id = base
        msg.twist.linear.x = x
        msg.twist.linear.y = y
        msg.twist.angular.z = w
        drive.publish(msg)

    def metrics(window):
        selected = [json.loads(s) for s in trace.read_text().rpartition('\n')[0].splitlines()
                    if window[0] <= float(s.split(',')[0][1:]) <= window[1]]
        poses = [selected[0], selected[-1]]
        a, b = poses
        dx, dy = b[2] - a[2], b[3] - a[3]
        return {'start': a, 'end': b, 'x': dx * math.cos(a[5]) + dy * math.sin(a[5]),
                'y': -dx * math.sin(a[5]) + dy * math.cos(a[5]),
                'yaw': math.atan2(math.sin(b[5] - a[5]), math.cos(b[5] - a[5]))}

    motions = [('forward', (0.14, 0., 0.), 'x', 1),
               ('backward', (-0.14, 0., 0.), 'x', -1),
               ('turn', (0., 0., 0.65 if robot == 'pal_tiago_dual' else 0.5), 'yaw', 1)]
    if config['base_axes'][1]:
        motions += [('strafe', (0., 0.14, 0.), 'y', 1)]
    for name, cmd, axis, direction in motions:
        seconds = 3.0 if name == 'turn' and robot == 'pal_tiago_dual' else 1.7
        window = interval(seconds, lambda: motion(*cmd))
        measured = metrics(window)
        measured['pass'] = measured[axis] * direction > (0.09 if axis == 'yaw' else 0.045)
        rows[name] = measured
        interval(0.85)
        residual = metrics(interval(0.35))
        residual['pass'] = math.hypot(residual['x'], residual['y']) < 0.015 and abs(residual['yaw']) < 0.04
        rows[name + '_watchdog'] = residual

    before = client.mode()
    interval(0.2, lambda: motion(0.14, 0., 0., old=True))
    after = client.mode()
    rows['stale'] = {'before': before, 'after': after,
                     'pass': before['accepted'] == after['accepted'] and after['rejected'] > before['rejected']}
    pairs = {
        'hello_robot_stretch_3': [
            ('lift', 'joint_lift'), ('arm', 'joint_arm_l0'), ('wrist_yaw', 'joint_wrist_yaw'),
            ('gripper', 'joint_gripper_slide'), ('wrist_pitch', 'joint_wrist_pitch'),
            ('wrist_roll', 'joint_wrist_roll'), ('head_pan', 'joint_head_pan'),
            ('head_tilt', 'joint_head_tilt')],
        'pal_tiago_dual': [(n, n.removesuffix('_position')) for n in config['actuators']
                           if n.startswith(('arm_', 'gripper_'))],
        'robot_soccer_kit': [],
        'turtlebot3_burger': [],
    }[robot]

    def command(pairs, values):
        msg = JointState()
        msg.header.stamp = client.get_clock().now().to_msg()
        msg.name = [a for a, _ in pairs]
        msg.position = values
        arm.publish(msg)

    if pairs:
        values0 = [min(max(a, 0.), b) for a, b in (config['actuators'][n] for n, _ in pairs)]
        if robot == 'hello_robot_stretch_3':
            values0 = [0.55, 0.05, 0., 0., -0.10, 0., 0., 0.]
            values1 = [0.68, 0.18, 0.25, 0.02, 0.12, 0.25, 0.18, -0.22]
        else:
            limits = [config['actuators'][n] for n, _ in pairs]
            values1 = [hi if 'gripper' in n else min(max(v + (0.12 if hi-v > 0.12 else -0.12), lo), hi)
                       for (n, _), v, (lo, hi) in zip(pairs, values0, limits)]
        interval(1.4, lambda: command(pairs, values0))
        names = [n for _, n in pairs]
        before = client.q(names)
        tools_before = [client.xyz(n) for n in config['tools']]
        interval(1.4, lambda: command(pairs, values1))
        after = client.q(names)
        rows['actuators'] = [{'actuator': a, 'encoder': n, 'before': b, 'after': c,
                              'request_before': v0, 'request_after': v1,
                              'pass': abs(c - b) > 0.002 and (c - b) * (v1 - v0) > 0}
                             for (a, n), b, c, v0, v1 in zip(pairs, before, after, values0, values1)]

        rows['tool_tf'] = [
            {'frame': name, 'before': prior, 'after': client.xyz(name),
             'pass': client.frames[name].header.frame_id == base and math.dist(prior, client.xyz(name)) > 0.01}
            for name, prior in zip(config['tools'], tools_before)
        ]

    if robot == 'hello_robot_stretch_3':
        client.mode('arm_cartesian', raw=True)
        pub = client.create_publisher(PointStamped, 'tool_position', 1)
        tool = config['tools'][0]
        initial = client.xyz(tool)
        goal = [initial[0], initial[1], initial[2] - 0.055]

        def send_tool():
            msg = PointStamped()
            msg.header.stamp = client.get_clock().now().to_msg()
            msg.header.frame_id = base
            msg.point.x, msg.point.y, msg.point.z = goal
            pub.publish(msg)

        interval(1., send_tool)
        actual = client.xyz(tool)
        rows['cartesian'] = {'before': initial, 'target': goal, 'after': actual,
                             'pass': math.dist(actual, goal) < 0.015 and math.dist(initial, actual) > 0.035}
        state = client.mode()
        interval(0.18, lambda: command([('lift', 'joint_lift')], [0.6]))
        conflict = client.mode()
        interval(0.7)
        rows['arm_control_mode'] = {
            'before': state, 'after_joint_attempt': conflict, 'after_timeout': client.mode()['arm_mode'],
            'pass': state['arm_mode'] == 'cartesian' and conflict['accepted'] == state['accepted']
            and conflict['rejected'] > state['rejected'] and client.mode()['arm_mode'] == 'position',
        }

    rows['imu'] = {'messages': len(imu), 'pass': bool(imu) and
                   all(math.isfinite(m.linear_acceleration.z) for m in imu)} if robot in ('hello_robot_stretch_3', 'turtlebot3_burger') else []
    if robot == 'hello_robot_stretch_3':
        scans, images, intrinsics = [], {}, {}
        client.sub(LaserScan, 'scan', scans.append)
        names = ('d405_rgb', 'd405_depth', 'd435i_camera_rgb', 'd435i_camera_depth', 'nav_camera_rgb')
        for name in names:
            client.sub(Image, f'camera/{name}/image_raw',
                       lambda msg, name=name: images.setdefault(name, []).append(msg))
            client.sub(CameraInfo, f'camera/{name}/camera_info',
                       lambda msg, name=name: intrinsics.setdefault(name, []).append(msg))
        interval(2.5)
        rows['perception'] = []
        for name in names:
            messages = images.get(name, [])
            infos = intrinsics.get(name, [])
            stamps = {(m.header.stamp.sec, m.header.stamp.nanosec): m for m in infos}
            pairs = [(m, stamps[(m.header.stamp.sec, m.header.stamp.nanosec)]) for m in messages
                     if (m.header.stamp.sec, m.header.stamp.nanosec) in stamps]
            if pairs:
                img, cam = pairs[-1]
                rows['perception'].append({
                    'name': name, 'frames': len(messages), 'matched_stamps': len(pairs), 'k': list(cam.k),
                    'encoding': img.encoding, 'size': [img.width, img.height],
                    'pass': len(pairs) > 3 and cam.k[0] > 0
                    and img.header.stamp == cam.header.stamp and img.header.frame_id in client.frames,
                })
            else:
                rows['perception'].append({'name': name, 'pass': False})
        rows['scan'] = {'frames': len(scans), 'rays': len(scans[-1].ranges) if scans else 0,
                        'finite_rays': sum(map(math.isfinite, scans[-1].ranges)) if scans else 0,
                        'pass': len(scans) > 3 and len(scans[-1].ranges) == 360
                        and any(map(math.isfinite, scans[-1].ranges)) and 'laser' in client.frames}
    if robot == 'turtlebot3_burger':
        scans = []
        client.sub(LaserScan, 'scan', scans.append)
        interval(1.25)
        scan = scans[-1]
        returns = [distance for distance in scan.ranges if math.isfinite(distance)]
        rows['lds02'] = {'received': len(scans), 'finite_returns': len(returns),
                         'closest_m': min(returns, default=None), 'frame': scan.header.frame_id,
                         'pass': len(scans) >= 4 and len(scan.ranges) == 360 and bool(returns)
                         and 0.8 < min(returns) < 1.8 and scan.header.frame_id in client.frames}
    if robot in ('turtlebot3_burger', 'hello_robot_stretch_3'):
        position_before = odom[-1].pose.pose.position
        window = interval(0.9, lambda: motion(0.16, 0., 0.))
        movement = metrics(window)
        position_after = odom[-1].pose.pose.position
        encoder = math.hypot(position_after.x - position_before.x, position_after.y - position_before.y)
        rows['encoder_physics_agreement'] = {'encoder_m': encoder, 'body_m': movement['x'],
                                            'pass': encoder > 0.07 and abs(encoder - movement['x']) < 0.025}
        client.mode('stop', raw=True)
        state = client.mode()
        interval(0.45, lambda: motion(0.16, 0., 0.))
        after_stop = client.mode()
        residual = metrics(interval(0.45, lambda: motion(0.16, 0., 0.)))
        rows['disabled_under_command'] = {'residual': residual, 'accepted_before': state['accepted'],
                                          'accepted_after': after_stop['accepted'],
                                          'pass': math.hypot(residual['x'], residual['y']) < 0.01
                                          and state['accepted'] == after_stop['accepted']
                                          and after_stop['rejected'] > state['rejected']}
        client.mode('enable', raw=True)
        recovered = metrics(interval(0.8, lambda: motion(-0.14, 0., 0.)))
        rows['reacquisition'] = {**recovered, 'pass': recovered['x'] < -0.06}
    client.mode('stop', raw=True)
    rows['stop'] = {'pass': not client.mode()['enabled']}
    duration = ((odom[-1].header.stamp.sec - odom[0].header.stamp.sec)
                + (odom[-1].header.stamp.nanosec - odom[0].header.stamp.nanosec) / 1e9)
    rows['odom_tf'] = {'messages': len(odom), 'hz': (len(odom) - 1) / duration,
                       'frames': sorted(client.frames),
                       'pass': base in client.frames and len(odom) > 10}


def main():
    p = argparse.ArgumentParser()
    p.add_argument('robot')
    p.add_argument('output', type=Path)
    p.add_argument('trace', type=Path)
    args = p.parse_args()
    rclpy.init()
    client = Client()
    result = {'status': 'INCOMPLETE', 'checks': {}}
    try:
        run(client, args.robot, args.trace, result)
    except Exception as err:
        result['error'] = repr(err)
    finally:
        args.output.write_text(json.dumps(result, indent=2) + '\n')
        client.destroy_node()
        rclpy.shutdown()
    print(args.robot, result.get('error', 'checks recorded'))


if __name__ == '__main__':
    main()
