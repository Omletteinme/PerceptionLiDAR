#!/usr/bin/env python3
"""Grasp bench (TEST DRIVER, EVALUATION): one pick -> carry -> drop-in-the-tray cycle per case, in about a minute.

The robot starts at the entrance A. The bench teleports one debris model down the corridor, drives past it and back to a
stand-off point like the mission does (Gazebo set_pose), restarts
Account 2's nodes so perception has no history, waits for the object to be confirmed, sends the same /mission/task
messages the Mission Manager sends, drives the carry (same speed profile as the follower while carrying) and reads the
RESULT from the simulator's object pose. Ground truth is used only to place the object relative to the robot and to
judge the outcome; the system under test sees only its sensors.

Start the simulator first (tests/grasp_bench.sh does it). Results: <out>/results.json plus one grasp-probe CSV per case.
"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'src', 'sewer_gazebo', 'scripts'))
from account2_pick_place_check import STATION, Check, wrap          # noqa: E402
from sewer_planning.pursuit import ease                              # noqa: E402
import inspection_scene as scene                                     # noqa: E402

DEBRIS = {d['id']: d for d in scene.SMALL_DEBRIS}
TRAY = scene.DISPOSAL
# where objects that are not under test wait: their own places, except S1 whose place is in view of the bench
PARK = {i: (d['x'], d['y']) for i, d in DEBRIS.items()}
PARK['S1'] = (6.6, 0.25)
CARRY_VMAX = 0.5                                                      # route_follower_node while carrying
APPROACH_VMAX = 0.7                                                   # the demo's driving speed
DWELL = 1.5                                                           # mission_manager MissionParams.dwell
FAR = 1.7                                                             # the object is put this far down the corridor [m]


class Bench(Check):
    def __init__(self, out):
        super().__init__(out)
        self.sim, self.drive = {}, (0.0, 0.0)
        for i in DEBRIS:
            self.create_subscription(TFMessage, f'/sim/pose/debris_{i}', lambda m, k=i: self.on_sim(k, m), 10)

    def on_sim(self, key, m):
        if m.transforms:
            v = m.transforms[-1].transform.translation
            self.sim[key] = (v.x, v.y, v.z)

    def fresh_task_channel(self):
        """/mission/task is latched: a new publisher per case, or the restarted arm node replays the previous request."""
        self.destroy_publisher(self.task)
        self.task = self.create_publisher(String, '/mission/task',
                                          QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def spin_sim(self, seconds, until=None):
        """Spin for `seconds` of SIMULATED time (wall-time cap 6x), stopping early when until() is true."""
        t0, w0 = self.now(), time.time()
        while self.now() - t0 < seconds and time.time() - w0 < 6 * seconds + 20:
            rclpy.spin_once(self, timeout_sec=0.05)
            if until is not None and until():
                return True
        return False

    def teleport(self, key, x, y, yaw):
        z = DEBRIS[key]['size'][2] / 2 + 0.002
        req = (f'name: "debris_{key}", position: {{x: {x:.4f}, y: {y:.4f}, z: {z:.4f}}}, '
               f'orientation: {{z: {math.sin(yaw / 2):.6f}, w: {math.cos(yaw / 2):.6f}}}')
        for attempt in range(4):                       # the service call sometimes times out on a loaded machine
            r = subprocess.run(['gz', 'service', '-s', '/world/sewer_network/set_pose', '--reqtype', 'gz.msgs.Pose',
                                '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', req],
                               capture_output=True, text=True, timeout=30)
            if 'true' in r.stdout:
                return
        raise RuntimeError(f'set_pose {key} failed: {r.stdout} {r.stderr}')

    def carry_to(self, x, y, final_yaw=None, tol=0.1, timeout=60, vmax=CARRY_VMAX, carrying=True, until=None):
        """Pure pursuit to a point with the follower's speed law (carrying: pursuit.ease). With until(x) the drive is
        left as soon as it holds, still moving."""
        t0 = t_prev = self.now()
        w0 = time.time()
        while self.now() - t0 < timeout and time.time() - w0 < 4 * timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            ex, ey, th = self.est
            d = math.hypot(x - ex, y - ey)
            if until is not None and until(ex):
                return
            if d < tol:
                break
            err = wrap(math.atan2(y - ey, x - ex) - th)
            now = self.now()
            if now - t_prev < 0.05:                                  # the follower's 20 Hz
                continue
            if abs(err) > 0.6:
                v, w = 0.0, max(-1.0, min(1.0, 1.5 * err))
            else:
                v, w = min(vmax * max(0.3, 1.0 - abs(err)), 0.5 * d + 0.1), max(-1.0, min(1.0, 2.0 * err))
            if carrying:
                v, w = ease(*self.drive, v, w, now - t_prev)
            t_prev, self.drive = now, (v, w)
            tw = Twist()
            tw.linear.x, tw.angular.z = float(v), float(w)
            self.cmd.publish(tw)
        self.stop()
        self.drive = (0.0, 0.0)
        if final_yaw is not None:
            self.turn_to(final_yaw, tol=0.05)
        self.stop()


class Nodes:
    """Account 2's perception + manipulation, restarted for every case (no memory of the previous object)."""

    def __init__(self, log):
        self.log, self.p = log, None

    def start(self):
        self.p = subprocess.Popen(['ros2', 'launch', 'sewer_manipulation', 'inspection.launch.py', 'self_filter:=false',
                                   f'evidence_dir:={os.path.dirname(self.log)}/evidence'],
                                  stdout=open(self.log, 'w'), stderr=subprocess.STDOUT, start_new_session=True)

    def stop(self):
        if self.p is None:
            return
        for sig, wait in ((signal.SIGINT, 8), (signal.SIGKILL, 5)):
            try:
                os.killpg(self.p.pid, sig)
                self.p.wait(timeout=wait)
                break
            except subprocess.TimeoutExpired:
                continue
            except ProcessLookupError:
                break
        self.p = None


def in_base(point, pose):
    """A point of the plane seen from a pose (x, y, yaw): (ahead, left)."""
    dx, dy = point[0] - pose[0], point[1] - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return c * dx + s * dy, -s * dx + c * dy


def in_tray(p):
    return p is not None and TRAY['x_min'] <= p[0] <= TRAY['x_max'] and TRAY['y_min'] <= p[1] <= TRAY['y_max']


def held(b, key):
    """The simulator says the object is up with the gripper: well above the floor and near the robot."""
    p = b.sim.get(key)
    return p is not None and p[2] > 0.12 and math.hypot(p[0] - b.true[0], p[1] - b.true[1]) < 0.7


def run_case(b, key, ahead, left, yaw, out, tag):
    res = dict(object=key, ahead=ahead, left=left, yaw=round(yaw, 3), stage='setup')
    nodes = Nodes(os.path.join(out, tag + '_nodes.log'))
    probe = None
    try:
        b.stop()
        b.carry_to(0.0, 0.0, final_yaw=0.0, tol=0.06, carrying=False)
        for other in DEBRIS:
            if other != key:
                b.teleport(other, *PARK[other], DEBRIS[other]['yaw'])
        b.spin_sim(0.5)
        x, y, th = b.true
        wx = x + math.cos(th) * FAR - math.sin(th) * left       # placed down the corridor, then approached
        wy = y + math.sin(th) * FAR + math.cos(th) * left
        b.teleport(key, wx, wy, th + yaw)
        b.manip, b.disposal, b.debris = {}, {}, None
        b.fresh_task_channel()
        nodes.start()

        def seen():
            if b.manip.get('state') != 'IDLE' or not b.debris or b.est is None:
                return None
            # perception works in the estimated frame: compare relative to the robot
            near = [o for o in b.debris.get('objects', []) if math.hypot(o['x'] - wx, o['y'] - wy) < 0.35]
            return min(near, key=lambda o: math.hypot(o['x'] - wx, o['y'] - wy)) if near else None

        # both restarted nodes must be up before the drive past (a detector that starts late has missed the object)
        b.spin_sim(25, lambda: b.manip.get('state') == 'IDLE' and b.debris is not None)
        b.spin_sim(2)
        # like the mission: drive past the object (that close pass is when perception confirms it), then come back to a
        # stand-off point beyond it, facing -x (towards the entrance)
        b.carry_to(FAR + 0.55, 0.0, tol=0.08, vmax=APPROACH_VMAX, carrying=False)
        if not b.spin_sim(8, lambda: seen() is not None):
            res.update(stage='not_seen', placed=[round(wx, 2), round(wy, 2)], sim=[round(v, 3) for v in b.sim.get(key, ())],
                       robot=[round(v, 2) for v in b.true], manip=b.manip.get('state'),
                       published=[(o['id'], round(o['x'], 2), round(o['y'], 2), [round(v, 2) for v in o['size']])
                                  for o in (b.debris or {}).get('objects', [])])
            return res
        goal = None
        for _ in range(2):                                           # stand-off from the latest detection, like the manager
            obj = seen()
            if obj is not None:
                goal = (obj['x'] + ahead, 0.0)
                b.carry_to(*goal, tol=0.06, vmax=APPROACH_VMAX, carrying=False)
        obj = seen() or obj
        if goal is not None and obj is not None:                      # face the object, like the manager's route_yaw
            b.turn_to(math.atan2(obj['y'] - goal[1], obj['x'] - goal[0]), tol=0.05)
        b.stop()
        b.spin_sim(DWELL)                                            # the Mission Manager's dwell at the stand-off
        obj = seen()
        if obj is None:
            res['stage'] = 'not_seen'
            return res
        res['seen_size'] = [round(v, 3) for v in obj['size']]
        res['views'] = obj.get('views')
        res['seen_error'] = round(math.dist(in_base((obj['x'], obj['y']), b.est), in_base((wx, wy), b.true)), 3)
        res['stop_true'] = [round(v, 3) for v in in_base((wx, wy), b.true)]   # where the object really is: ahead, left
        probe = subprocess.Popen([sys.executable, os.path.join(HERE, 'grasp_probe.py'), os.path.join(out, tag + '.csv'),
                                  f'debris_{key}', '200'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        b.last_task = 'T1'
        b.send('PICKUP', 'T1', obj['id'], dict(x=obj['x'], y=obj['y'], yaw=0.0, frame_id='map'), 'grasp_and_lift')
        b.spin_sim(90, lambda: b.manip.get('task_id') == 'T1' and b.manip.get('state') in ('HOLDING', 'FAILED'))
        if b.manip.get('state') != 'HOLDING':
            res.update(stage='grasp_failed', reason=b.manip.get('reason', 'timeout'))
            b.spin_sim(12)                                           # let the arm fold up
            if str(b.manip.get('reason', '')).startswith('controller'):
                res['controller_fault'] = True
            return res
        # carry stress: away at carrying speed and, still moving, turn right back (as at a corner of the route)
        b.carry_to(3.8, 0.0, until=lambda ex: ex > 3.0)
        b.carry_to(STATION[0] + 0.35, 0.0)
        b.carry_to(STATION[0], STATION[1], final_yaw=STATION[2], tol=0.06)
        b.spin_sim(1.5)
        if b.manip.get('state') != 'HOLDING' or not held(b, key):
            res.update(stage='dropped_carrying', reason=b.manip.get('reason', ''))
            b.spin_sim(10)
            return res
        b.last_task = 'T2'
        b.send('DISPOSE', 'T2', obj['id'], dict(x=0.0, y=0.0, frame_id='map'), 'release_in_zone')
        b.spin_sim(60, lambda: b.manip.get('task_id') == 'T2' and b.manip.get('state') in ('RELEASED', 'FAILED'))
        b.spin_sim(10, lambda: bool(b.disposal.get('verified'))
                   or str(b.disposal.get('reason', '')).startswith('failed'))
        b.spin_sim(2)
        res.update(stage='in_tray' if in_tray(b.sim.get(key)) else 'missed_tray',
                   reason=b.disposal.get('reason', ''), verified=bool(b.disposal.get('verified')),
                   final=[round(v, 3) for v in b.sim.get(key, ())])
        return res
    finally:
        b.stop()
        if probe is not None:
            probe.terminate()
        nodes.stop()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--objects', default='S1,S2,S4,S5')
    ap.add_argument('--yaws', default='0,0.3,0.8,0.785')
    ap.add_argument('--offsets', default='0.39:0.27,0.39:-0.27',
                    help='stand-off along the corridor : lateral place of the object (world y) [m]')
    ap.add_argument('--cases', default='', help='explicit list OBJ:ahead:left:yaw,... (replaces the matrix)')
    ap.add_argument('--repeat', type=int, default=1)
    ap.add_argument('--out', default=os.path.expanduser('~/sewer_ws/logs/bench/run'))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    if a.cases:
        cases = [(c.split(':')[0], *map(float, c.split(':')[1:])) for c in a.cases.split(',')]
    else:
        cases = []
        for key in a.objects.split(','):
            yaws = [0.0] if DEBRIS[key]['kind'] == 'cyl' else [float(v) for v in a.yaws.split(',')]
            for off in a.offsets.split(','):
                ahead, left = map(float, off.split(':'))
                cases += [(key, ahead, left, yaw) for yaw in yaws]
    cases = cases * a.repeat
    rclpy.init()
    b = Bench(a.out)
    if not b.spin_sim(30, lambda: b.est is not None and b.true is not None):
        sys.exit('no estimated pose / ground truth: is the simulator and localization running?')
    results = []
    for n, (key, ahead, left, yaw) in enumerate(cases):
        w0 = time.time()
        try:
            r = run_case(b, key, ahead, left, yaw, a.out, f'case{n:02d}_{key}')
        except Exception as e:  # noqa: BLE001  (one broken case must not lose the rest of the matrix)
            r = dict(object=key, ahead=ahead, left=left, yaw=yaw, stage='bench_error', reason=repr(e))
        r['wall_s'] = round(time.time() - w0)
        results.append(r)
        print(f"[{n + 1}/{len(cases)}] {key} ahead={ahead} left={left:+} yaw={yaw:.2f}: {r['stage']} "
              f"{r.get('reason', '')} size={r.get('seen_size')} err={r.get('seen_error')} ({r['wall_s']} s)", flush=True)
        with open(os.path.join(a.out, 'results.json'), 'w') as f:
            json.dump(results, f, indent=1)
    print('--- pass table (in_tray / cases)')
    for key in sorted({r['object'] for r in results}):
        rs = [r for r in results if r['object'] == key]
        fails = {}
        for r in rs:
            if r['stage'] != 'in_tray':
                k = f"{r['stage']} {str(r.get('reason', '')).split(' (')[0]}".strip()
                fails[k] = fails.get(k, 0) + 1
        print(f"{key}: {sum(r['stage'] == 'in_tray' for r in rs)}/{len(rs)}  {fails if fails else ''}")
    print(f"TOTAL: {sum(r['stage'] == 'in_tray' for r in results)}/{len(results)}")
    print('BENCH_DONE')
    b.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
