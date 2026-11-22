"""ROS 2 Mission Manager node (CUSTOM): the single authority that sequences the mission.

Thin wrapper around sewer_planning.mission_manager (pure NumPy, shared with sandbox/mission_sim.py). It includes the
explorer, so in a mission it replaces both route_planner_node and exploration_node. route_follower_node remains the
only node that publishes /cmd_vel.

Inputs:
  /reliability/estimated_pose       PoseWithCovarianceStamped  ESTIMATED pose (never ground truth); header stamp = age
  /reliability/scan_reliability_R   Float32                    scan reliability R (route cost)
  /reliability/localization_health  String (JSON)              RELIABLE / DEGRADED / CRITICAL
  edge_gaps                         String (JSON)              blockage detector
  /perception/debris                String (JSON)              Account 2, PROPOSED schema (docs/mission_interfaces.md)
  /perception/defects               String (JSON)              Account 2, PROPOSED schema
  /manipulation/status              String (JSON)              Account 2, PROPOSED schema
  /disposal/status                  String (JSON)              Account 2, PROPOSED schema
Outputs:
  route            nav_msgs/Path            what the follower drives; an EMPTY path means stop
  /mission/state   std_msgs/String (JSON)   state, reason, target (id, approach point, score), localization health
  /mission/task    std_msgs/String (JSON)   MissionTask (PICKUP / DISPOSE / STOP ...), published once per request
  /mission/report  std_msgs/String (JSON)   final-report structure, every 2 s and once on MISSION_COMPLETE / SAFE_STOP
  coverage/status  std_msgs/String (JSON)   CoverageTracker.summary()
  /exploration/status  std_msgs/String (JSON)  the explorer's state, reason and coverage (explorer runs inside the manager)
  /exploration/map nav_msgs/OccupancyGrid   the live map: unknown until a corridor stretch is explored, 1 Hz, latched
  /mission/markers visualization_msgs/MarkerArray  coverage bins, target, disposal station, mission state text (RViz)
Malformed or non-map-frame messages are dropped and listed under input_errors in the report.
"""
import json
import math
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import ColorRGBA, Float32, Float64, String
from visualization_msgs.msg import Marker, MarkerArray

from sewer_localization.map_utils import OccupancyMap
from . import mission_view as mv
from .graph import Graph
from .mission_interfaces import SchemaError, parse_debris, parse_defects, parse_disposal, parse_manipulation
from .mission_manager import TERMINAL, MissionManager, MissionParams
from .report_render import decimate, write_report
from .route_cost import CostParams, RouteModel
from .route_planner_node import RoutePlannerNode
from .task_prioritizer import GripperLimits, PriorityParams, TaskPrioritizer


def sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class MissionManagerNode(Node):
    def __init__(self):
        super().__init__('mission_manager')
        d = self.declare_parameter
        graph_path, map_path = d('graph_path', '').value, d('map_path', '').value
        pose_topic = d('pose_topic', '/reliability/estimated_pose').value
        r_topic = d('r_topic', '/reliability/scan_reliability_R').value
        health_topic = d('health_topic', '/reliability/localization_health').value
        if not graph_path or not map_path:
            raise ValueError("parameters 'graph_path' and 'map_path' are required")
        self.graph = Graph.load(graph_path)
        self.omap = OccupancyMap.load(map_path)
        self.report_dir = os.path.expanduser(d('report_dir', '~/sewer_ws/logs/mission_reports').value)
        self.path_xy = []
        model = RouteModel(self.graph, self.omap, CostParams(w_unc=float(d('w_unc', 2.0).value)))
        lim = GripperLimits(max_width=float(d('gripper_max_width', 0.11).value),
                            max_length=float(d('gripper_max_length', 0.32).value),
                            max_height=float(d('gripper_max_height', 0.15).value))
        prio = TaskPrioritizer(model, lim, PriorityParams(w_size=float(d('w_size', 0.4).value),
                                                          w_obstruction=float(d('w_obstruction', 0.3).value),
                                                          w_access=float(d('w_access', 0.2).value),
                                                          w_grasp=float(d('w_grasp', 0.1).value),
                                                          standoff=float(d('standoff', 0.25).value)))
        station = d('station_xy', [0.0, 0.0]).value if d('use_station_xy', False).value else None
        self.mm = MissionManager(self.graph, model, prioritizer=prio,
                                 params=MissionParams(require_manipulator=bool(d('require_manipulator', True).value),
                                                      init_timeout=float(d('init_timeout', 20.0).value),
                                                      arrive_tol=float(d('arrive_tol', 0.25).value),
                                                      carry_speed=float(d('carry_speed', 0.5).value),
                                                      dwell=float(d('dwell', 1.5).value)),
                                 station_xy=station)
        self.pose = self.pose_stamp = self.cov = self.yaw = None
        self.R, self.health, self.status = 0.9, 'RELIABLE', {}
        self.new_debris, self.new_defects, self.manip, self.disposal = [], [], None, None
        self.create_subscription(PoseWithCovarianceStamped, pose_topic, self.on_pose, qos_profile_sensor_data)
        self.create_subscription(Float32, r_topic, self.on_r, qos_profile_sensor_data)
        if health_topic:
            self.create_subscription(String, health_topic, self.on_health, 10)
        self.create_subscription(String, 'edge_gaps', self.on_gaps, 10)
        self.create_subscription(String, '/perception/debris', self.on_debris, 10)
        self.create_subscription(String, '/perception/defects', self.on_defects, 10)
        self.create_subscription(String, '/manipulation/status', self.on_manip, 10)
        self.create_subscription(String, '/disposal/status', self.on_disposal, 10)
        latched = QoSProfile(depth=10, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.path_pub = self.create_publisher(Path, 'route', 10)
        self.yaw_pub = self.create_publisher(Float64, 'route_yaw', 10)    # heading to take at the route's end (NaN = any)
        self.cap_pub = self.create_publisher(Float64, 'route_vmax', 10)   # speed limit while carrying (NaN = none)
        self.state_pub = self.create_publisher(String, '/mission/state', 10)
        self.task_pub = self.create_publisher(String, '/mission/task', latched)
        self.report_pub = self.create_publisher(String, '/mission/report', latched)
        self.cov_pub = self.create_publisher(String, 'coverage/status', 10)
        self.map_pub = self.create_publisher(OccupancyGrid, '/exploration/map', latched)
        self.marker_pub = self.create_publisher(MarkerArray, '/mission/markers', 10)
        self.expl_pub = self.create_publisher(String, '/exploration/status', 10)
        self.create_timer(0.5, self.step)
        self.create_timer(2.0, self.publish_report)
        self.create_timer(1.0, self.publish_view)
        self.get_logger().info(f'mission manager: home={self.mm.home} station={self.mm.station_xy.tolist()}')

    # ------------------------------------------------------------------ inputs
    def _bad(self, what, err):
        self.mm.input_errors.append(f'{what}: {err}')
        self.get_logger().warn(f'dropped {what}: {err}', throttle_duration_sec=5.0)

    def on_pose(self, m):
        c = m.pose.covariance
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y)
        q = m.pose.pose.orientation
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose_stamp = sec(m.header.stamp)
        if not self.path_xy or (self.pose[0] - self.path_xy[-1][0]) ** 2 + (self.pose[1] - self.path_xy[-1][1]) ** 2 > 0.04:
            self.path_xy.append(self.pose)
        self.cov = np.array([[c[0], c[1]], [c[6], c[7]]])

    def on_r(self, m):
        self.R = 0.9 * self.R + 0.1 * float(m.data)

    def on_health(self, m):
        self.health = json.loads(m.data).get('state', 'RELIABLE')

    def on_gaps(self, m):
        self.status = json.loads(m.data)

    def on_debris(self, m):
        try:
            objs, errs = parse_debris(m.data)
            self.new_debris += objs
            for e in errs:
                self._bad('/perception/debris', e)
        except (SchemaError, ValueError) as e:
            self._bad('/perception/debris', e)

    def on_defects(self, m):
        try:
            objs, errs = parse_defects(m.data)
            self.new_defects += objs
            for e in errs:
                self._bad('/perception/defects', e)
        except (SchemaError, ValueError) as e:
            self._bad('/perception/defects', e)

    def on_manip(self, m):
        try:
            self.manip = parse_manipulation(m.data)
        except (SchemaError, ValueError) as e:
            self._bad('/manipulation/status', e)

    def on_disposal(self, m):
        try:
            self.disposal = parse_disposal(m.data)
        except (SchemaError, ValueError) as e:
            self._bad('/disposal/status', e)

    # ------------------------------------------------------------------ loop
    def step(self):
        now_msg = self.get_clock().now().to_msg()
        now = sec(now_msg)
        was_terminal = self.mm.state in TERMINAL
        out = self.mm.tick(now, self.pose, self.pose_stamp, self.cov, self.R, self.health, self.status,
                           self.new_debris, self.new_defects, self.manip, self.disposal, yaw=self.yaw)
        self.new_debris, self.new_defects = [], []
        if out['task'] is not None:
            self.task_pub.publish(String(data=out['task'].to_json()))
            self.get_logger().info(f"task {out['task'].task_id}: {out['task'].type} {out['task'].object_id}")
        if out['route'] is not None and not (was_terminal and not out['route']):
            path = Path()
            path.header.stamp, path.header.frame_id = now_msg, 'map'
            if out['route']:
                RoutePlannerNode.fill_path(path, [np.asarray(p, float) for p in out['route']])
            yaw = out.get('route_yaw')
            self.yaw_pub.publish(Float64(data=float('nan') if yaw is None else float(yaw)))
            cap = out.get('route_vmax')
            self.cap_pub.publish(Float64(data=float('nan') if cap is None else float(cap)))
            self.path_pub.publish(path)
        self.state_pub.publish(String(data=json.dumps(dict(t=now, state=out['state'], reason=out['reason'],
                                                           target=out['target'], localization=self.health))))
        if out['state'] in TERMINAL and not was_terminal:
            self.get_logger().info(f"mission {out['state']}: {out['reason']}")
            self.publish_report()
            self.save_report(now)

    def save_report(self, now):
        """report.json, report.md and map.png under report_dir/<wall-clock time>/."""
        out = os.path.join(self.report_dir, time.strftime('%Y%m%d_%H%M%S'))
        try:
            rep = self.mm.report(now)
            edges = {k: v['state'] for k, v in rep['coverage'].get('edges', {}).items()}
            files = write_report(rep, out, self.graph, edges, self.omap, decimate(self.path_xy))
            self.get_logger().info('mission report written: ' + ', '.join(files))
        except Exception as e:                     # never let reporting take the node down
            self.get_logger().error(f'could not write the mission report to {out}: {e}')

    def publish_view(self):
        """The live map and the markers for RViz (see mission_view.py); never allowed to take the node down."""
        try:
            stamp = self.get_clock().now().to_msg()
            tr = self.mm.explorer.tracker
            cov = tr.summary()
            grid = mv.known_grid(self.omap, self.graph, tr)
            g = OccupancyGrid()
            g.header.stamp, g.header.frame_id = stamp, 'map'
            g.info.resolution, g.info.width, g.info.height = float(self.omap.res), int(self.omap.w), int(self.omap.h)
            g.info.origin.position.x, g.info.origin.position.y = float(self.omap.x0), float(self.omap.y0)
            g.info.origin.orientation.w = 1.0
            g.data = grid.ravel().tolist()
            self.map_pub.publish(g)
            self.expl_pub.publish(String(data=json.dumps(dict(
                t=sec(stamp), state=self.mm.explorer.state, reason=self.mm.explorer.reason,
                coverage=cov.get('coverage'), explored_m=cov.get('explored_m'), accessible_m=cov.get('accessible_m'),
                blocked_m=cov.get('blocked_m'), known_fraction=round(mv.known_fraction(grid), 3)))))
            self.marker_pub.publish(self._markers(stamp, tr, cov))
        except Exception as e:
            self.get_logger().warn(f'view update failed: {e}', throttle_duration_sec=10.0)

    @staticmethod
    def _rgba(c, a=1.0):
        return ColorRGBA(r=float(c[0]), g=float(c[1]), b=float(c[2]), a=float(a))

    def _markers(self, stamp, tr, cov):
        arr = MarkerArray()
        head = lambda mk, ns, i, typ: (setattr(mk.header, 'stamp', stamp), setattr(mk.header, 'frame_id', 'map'),    # noqa: E731
                                       setattr(mk, 'ns', ns), setattr(mk, 'id', i), setattr(mk, 'type', typ),
                                       setattr(mk, 'action', Marker.ADD), setattr(mk.pose.orientation, 'w', 1.0))
        # coverage: every corridor bin coloured by state (explored green, unexplored grey, blocked red, skipped orange)
        for i, (e, segs) in enumerate(mv.bin_segments(self.graph, tr)):
            mk = Marker()
            head(mk, 'coverage', i, Marker.LINE_LIST)
            mk.scale.x = 0.12
            for p0, p1, st in segs:
                for q in (p0, p1):
                    mk.points.append(Point(x=float(q[0]), y=float(q[1]), z=0.03))
                    mk.colors.append(self._rgba(mv.BIN_COLOURS.get(st, (0.3, 0.3, 0.3)), 0.9))
            arr.markers.append(mk)
        # disposal station
        sx, sy = (float(v) for v in self.mm.station_xy)
        mk = Marker()
        head(mk, 'station', 0, Marker.CUBE)
        mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = sx, sy, 0.05
        mk.scale.x = mk.scale.y = 0.3
        mk.scale.z = 0.1
        mk.color = self._rgba((0.2, 0.6, 1.0), 0.8)
        arr.markers.append(mk)
        # current target
        tgt = self.mm.target
        mk = Marker()
        head(mk, 'target', 0, Marker.SPHERE)
        if tgt:
            ax, ay = (float(v) for v in tgt['approach']['xy'])    # the stand-off point (approach = edge, s, yaw, xy)
            mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = ax, ay, 0.1
            mk.scale.x = mk.scale.y = mk.scale.z = 0.2
            mk.color = self._rgba((1.0, 0.9, 0.1), 0.9)
        else:
            mk.action = Marker.DELETE
        arr.markers.append(mk)
        # mission state text above the robot (or the station until a pose is known)
        px, py = self.pose if self.pose is not None else (sx, sy)
        mk = Marker()
        head(mk, 'state', 0, Marker.TEXT_VIEW_FACING)
        mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = float(px), float(py), 1.4
        mk.scale.z = 0.28
        mk.color = self._rgba(mv.state_colour(self.mm.state))
        n_rem, n_fail = len(self.mm.removed), len(self.mm.failed)
        cov_pct = 100.0 * float(cov.get('coverage') or 0.0)
        mk.text = (f'{self.mm.state}\n{(self.mm.reason or "")[:60]}\n'
                   f'covered {cov_pct:.0f} %   removed {n_rem}   failed {n_fail}   health {self.health}')
        arr.markers.append(mk)
        return arr

    def publish_report(self):
        now = sec(self.get_clock().now().to_msg())
        self.report_pub.publish(String(data=json.dumps(self.mm.report(now), default=str)))
        self.cov_pub.publish(String(data=json.dumps(self.mm.explorer.tracker.summary())))


def main():
    rclpy.init()
    node = MissionManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
