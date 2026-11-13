#!/usr/bin/env python3
"""Record a mission run as a CSV (EVALUATION): where the robot really is (ground truth) against where it believes it is
(estimated pose), the commanded speed and the mission state with its target, in simulated time.

Usage: trace_run.py <out.csv> [duration_wall_s]       (run it next to the mission; it only listens)
Columns: t, true_x, true_y, true_yaw, est_x, est_y, est_yaw, cmd_v, cmd_w, state, target_id, goal_x, goal_y
"""
import csv
import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Trace(Node):
    def __init__(self, out):
        super().__init__('trace_run', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.f = open(out, 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(['t', 'true_x', 'true_y', 'true_yaw', 'est_x', 'est_y', 'est_yaw', 'cmd_v', 'cmd_w', 'state',
                         'target_id', 'goal_x', 'goal_y'])
        self.true = self.est = (float('nan'),) * 3
        self.cmd = (0.0, 0.0)
        self.state, self.tid, self.goal = '', '', (float('nan'), float('nan'))
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_true, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/reliability/estimated_pose', self.on_est, 10)
        self.create_subscription(Twist, '/cmd_vel', lambda m: setattr(self, 'cmd', (m.linear.x, m.angular.z)), 10)
        self.create_subscription(String, '/mission/state', self.on_state, 10)

    def on_true(self, m):
        p = m.pose.pose
        self.true = (p.position.x, p.position.y, yaw_of(p.orientation))
        t = self.get_clock().now().nanoseconds * 1e-9
        self.w.writerow([f'{t:.3f}', *(f'{v:.3f}' for v in self.true), *(f'{v:.3f}' for v in self.est),
                         f'{self.cmd[0]:.3f}', f'{self.cmd[1]:.3f}', self.state, self.tid, *(f'{v:.3f}' for v in self.goal)])
        self.n = getattr(self, 'n', 0) + 1
        if self.n % 25 == 0:
            self.f.flush()                       # the run is usually killed: never leave rows in the buffer

    def on_est(self, m):
        p = m.pose.pose
        self.est = (p.position.x, p.position.y, yaw_of(p.orientation))

    def on_state(self, m):
        d = json.loads(m.data)
        self.state = d.get('state', '')
        tg = d.get('target')
        self.tid = tg['id'] if tg else ''
        ap = tg.get('approach') if tg else None
        self.goal = (float(ap['xy'][0]), float(ap['xy'][1])) if ap else (float('nan'), float('nan'))


def main():
    out = sys.argv[1]
    dur = float(sys.argv[2]) if len(sys.argv) > 2 else 600.0
    rclpy.init()
    n = Trace(out)
    t0 = time.time()
    while time.time() - t0 < dur:
        rclpy.spin_once(n, timeout_sec=0.2)
    n.f.close()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
