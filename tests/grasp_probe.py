#!/usr/bin/env python3
"""Record a grasp attempt (EVALUATION, ground truth): where the gripper really is against where the debris really is.

Columns: t, state, robot x y yaw (truth), tip x y z (world, forward kinematics of the measured joints on the true base
pose), cube x y z (/sim/pose/debris_S<n>), finger gap, joints. Usage: grasp_probe.py <out.csv> [model=debris_S1] [wall_s]
"""
import csv
import json
import math
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from sewer_manipulation.arm_kinematics import ArmGeometry, FINGERS, JOINTS, fk


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Probe(Node):
    def __init__(self, out, model):
        super().__init__('grasp_probe', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.f = open(out, 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(['t', 'state', 'task', 'robot_x', 'robot_y', 'robot_yaw', 'tip_x', 'tip_y', 'tip_z', 'cube_x',
                         'cube_y', 'cube_z', 'gap', 'turret', 'shoulder', 'elbow', 'wrist', 'wyaw'])
        self.geo = ArmGeometry()
        self.robot, self.q, self.cube, self.state, self.task = None, {}, None, '', ''
        self.n = 0
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_odom, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(TFMessage, f'/sim/pose/{model}', self.on_cube, 10)
        self.create_subscription(String, '/manipulation/status', self.on_status, 10)

    def on_status(self, m):
        d = json.loads(m.data)
        self.state, self.task = d.get('state', ''), d.get('task_id', '')

    def on_cube(self, m):
        if m.transforms:
            v = m.transforms[-1].transform.translation
            self.cube = (v.x, v.y, v.z)

    def on_joints(self, m):
        for n, p in zip(m.name, m.position):
            self.q[n] = p

    def on_odom(self, m):
        p = m.pose.pose
        self.robot = (p.position.x, p.position.y, yaw_of(p.orientation), p.position.z)
        if self.state in ('', 'IDLE') or not all(j in self.q for j in JOINTS) or self.cube is None:
            return
        t = self.get_clock().now().nanoseconds * 1e-9
        k = fk(self.geo, [self.q[j] for j in JOINTS])
        tx, ty, tz = (float(v) for v in k['tip'])
        c, s = math.cos(self.robot[2]), math.sin(self.robot[2])
        gx, gy = self.robot[0] + c * tx - s * ty, self.robot[1] + s * tx + c * ty
        gz = self.robot[3] + tz - 0.0
        gap = self.q.get(FINGERS[0], 0.0) + self.q.get(FINGERS[1], 0.0)
        self.w.writerow([f'{t:.2f}', self.state, self.task, f'{self.robot[0]:.3f}', f'{self.robot[1]:.3f}',
                         f'{self.robot[2]:.3f}', f'{gx:.3f}', f'{gy:.3f}', f'{gz:.3f}', *(f'{v:.3f}' for v in self.cube),
                         f'{gap:.3f}', *(f'{self.q[j]:.2f}' for j in JOINTS)])
        self.n += 1
        if self.n % 10 == 0:
            self.f.flush()


def main():
    out = sys.argv[1]
    model = sys.argv[2] if len(sys.argv) > 2 else 'debris_S1'
    dur = float(sys.argv[3]) if len(sys.argv) > 3 else 600.0
    rclpy.init()
    n = Probe(out, model)
    t0 = time.time()
    while time.time() - t0 < dur:
        rclpy.spin_once(n, timeout_sec=0.2)
    n.f.close()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
