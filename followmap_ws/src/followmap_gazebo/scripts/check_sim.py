#!/usr/bin/env python3
"""Check Phase 1's exit criteria on a freshly started simulation. Exits non-zero on failure.

Start it within about 15 s (sim time) of the launch, while the person is still waiting
in front of the robot. It drives the robot forward for 2 s at the end.
"""
import math
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from tf2_ros import Buffer, TransformListener

PERSON_RADIUS = 0.2   # person_proxy's cylinder
LIDAR_X = 0.15        # lidar_link ahead of base_footprint
SCAN_TOLERANCE = 0.12


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


class Check(Node):
    def __init__(self):
        super().__init__('check_sim', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.last, self.stamps = {}, {}
        self.scans, self.poses = [], {'/ground_truth/robot': [], '/ground_truth/person': []}
        for topic, kind in {'/odom': Odometry, '/ground_truth/robot': Odometry,
                            '/ground_truth/person': Odometry, '/scan': LaserScan,
                            '/camera/image_raw': Image,
                            '/camera/depth/image_raw': Image}.items():
            # Reliable for images: they span many UDP fragments, and best-effort loses
            # the whole frame if one is dropped (3 Hz instead of 30 was measured).
            qos = 10 if kind is Image else qos_profile_sensor_data
            self.create_subscription(kind, topic, lambda m, t=topic: self.receive(t, m), qos)
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def receive(self, topic, msg):
        self.last[topic] = msg
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.stamps.setdefault(topic, []).append(stamp)
        if topic == '/scan':
            self.scans.append((stamp, msg))
        elif topic in self.poses:
            p = msg.pose.pose
            self.poses[topic].append((stamp, p.position.x, p.position.y, yaw_of(p.orientation)))

    def blob_errors(self, since):
        """Per scan: (person x, measured - expected range at the person's bearing).

        Poses are interpolated to each scan's stamp. Pairing by arrival order instead
        would report transport delay as position error (0.8 m/s * 0.15 s = 0.12 m).
        """
        robot, person = (np.array(self.poses[t]).T
                         for t in ('/ground_truth/robot', '/ground_truth/person'))
        result = []
        for t, scan in self.scans:
            if not max(since, robot[0][0], person[0][0]) <= t <= min(robot[0][-1], person[0][-1]):
                continue
            rx, ry = (np.interp(t, robot[0], robot[k]) for k in (1, 2))
            yaw = np.interp(t, robot[0], np.unwrap(robot[3]))
            px, py = (np.interp(t, person[0], person[k]) for k in (1, 2))
            dx = px - (rx + LIDAR_X * math.cos(yaw))
            dy = py - (ry + LIDAR_X * math.sin(yaw))
            bearing = math.remainder(math.atan2(dy, dx) - yaw, 2 * math.pi)
            i = round((bearing - scan.angle_min) / scan.angle_increment)
            if 1 <= i < len(scan.ranges) - 1:
                measured = float(np.median(scan.ranges[i - 1:i + 2]))
                result.append((px, measured - (math.hypot(dx, dy) - PERSON_RADIUS)))
        return result

    def spin_for(self, seconds, command=None):
        end = self.now() + seconds
        while self.now() < end:
            if command is not None:
                self.cmd.publish(command)
            rclpy.spin_once(self, timeout_sec=0.05)

    def rate(self, topic):
        t = self.stamps.get(topic, [])
        return (len(t) - 1) / (t[-1] - t[0]) if len(t) > 1 and t[-1] > t[0] else 0.0


def main():
    rclpy.init()
    node = Check()
    needed = {'/odom', '/scan', '/camera/image_raw', '/camera/depth/image_raw',
              '/ground_truth/robot', '/ground_truth/person'}
    for _ in range(1200):   # about 60 s of wall time at most
        rclpy.spin_once(node, timeout_sec=0.05)
        if needed <= set(node.last):
            break
    failures = []

    def report(ok, text):
        print(('PASS  ' if ok else 'FAIL  ') + text, flush=True)
        if not ok:
            failures.append(text)

    missing = needed - set(node.last)
    report(not missing, f'all topics are publishing{f" (missing: {sorted(missing)})" if missing else ""}')
    if missing:
        sys.exit(1)

    # The waiting person is 1.57 m ahead of the camera, in the middle of the image
    if node.now() < 14.0:
        img = node.last['/camera/depth/image_raw']
        depth = np.frombuffer(bytes(img.data), np.float32).reshape(img.height, img.width)
        z = float(np.median(depth[230:250, 310:330]))
        report(1.1 < z < 1.8, f'the depth camera sees the person ({z:.2f} m)')
    else:
        report(False, 'started too late to check depth: relaunch and run this within 15 s')

    # Long enough to see the person standing, then walking away down the first leg
    since = node.now()
    node.spin_for(max(0.0, 15.0 - since) + 5.0)
    xs, errors = np.array(node.blob_errors(since)).T
    travelled = xs.max() - xs.min()
    hits = np.mean(np.abs(errors) < SCAN_TOLERANCE)
    report(travelled > 1.0, f'the person walks ({travelled:.2f} m along x)')
    # Every scan: a few percent of misses here once hid a race that made the person vanish
    report(hits == 1.0, f'the person is in /scan where ground truth says: {hits:.0%} of '
                        f'{len(errors)} scans within {SCAN_TOLERANCE} m, '
                        f'median error {np.median(errors) * 100:+.1f} cm')

    for topic, minimum in (('/scan', 9.0), ('/camera/image_raw', 25.0),
                           ('/camera/depth/image_raw', 25.0), ('/odom', 45.0)):
        hz = node.rate(topic)
        report(hz >= minimum, f'{topic} {hz:.1f} Hz in sim time (needs {minimum:g})')

    for frame in ('lidar_link', 'camera_optical_frame', 'left_wheel', 'right_wheel'):
        report(node.tf.can_transform('odom', frame, rclpy.time.Time()), f'TF odom -> {frame}')

    def position(topic):
        p = node.last[topic].pose.pose.position
        return np.array([p.x, p.y])

    start = {t: position(t) for t in ('/odom', '/ground_truth/robot')}
    forward = Twist()
    forward.linear.x = 0.3
    node.spin_for(2.0, forward)
    node.spin_for(1.5, Twist())
    odom, truth = (np.linalg.norm(position(t) - start[t]) for t in start)
    report(0.4 < truth < 0.8, f'/cmd_vel drives the robot ({truth:.2f} m)')
    report(abs(odom - truth) < 0.05, f'odometry agrees with ground truth '
                                     f'({odom:.3f} m vs {truth:.3f} m)')

    print(f'\n{len(failures)} check(s) failed' if failures else '\nAll checks passed')
    sys.exit(bool(failures))


if __name__ == '__main__':
    main()
