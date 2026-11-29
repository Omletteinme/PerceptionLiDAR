"""Tests for the fixes that came out of the first Gazebo run of the integrated mission (no ROS, no Gazebo)."""
import json
import math
import os
import re
import sys

import numpy as np
import pytest
import yaml

import sim2d
from sewer_localization.map_utils import OccupancyMap
from sewer_manipulation.manipulation_bridge import ManipulationBridge
from sewer_perception.debris_detector import DebrisParams, is_sheet
from sewer_perception.object_tracker import DebrisTracker, Track
from sewer_planning import mission_view as mv
from sewer_planning.coverage_tracker import CoverageTracker
from sewer_planning.graph import Graph

GZ = sim2d.GAZEBO_PKG
SCRIPTS = os.path.join(GZ, 'scripts')


def _box(L, W, H, n=400, seed=0):
    r = np.random.default_rng(seed)
    return np.column_stack([r.uniform(-L / 2, L / 2, n) + 5.0, r.uniform(-W / 2, W / 2, n) + 2.0, r.uniform(0.0, H, n)])


# ------------------------------------------------------------------ perception
def test_thin_tall_clusters_are_wall_smear_not_debris():
    p = DebrisParams()
    smear = _box(0.26, 0.019, 0.62)                       # D2 of the first Gazebo run
    assert is_sheet(smear, 0.0, 0.62, p)
    assert not is_sheet(_box(0.06, 0.06, 0.06), 0.0, 0.06, p)       # a can on the floor
    assert not is_sheet(_box(0.50, 0.60, 0.50), 0.0, 0.50, p)       # a debris pile
    assert not is_sheet(_box(0.18, 0.02, 0.04), 0.0, 0.04, p)       # thin but low (a tray rim): handled by the ignore zone


def test_tray_ignore_zone_covers_the_rim_seen_with_pose_error():
    st = yaml.safe_load(open(os.path.join(GZ, 'config', 'inspection_station.yaml')))
    z, tray = st['ignore_zone'], st['tray']
    assert z['y_min'] <= -0.36 + 1e-6 and z['y_max'] >= 0.36 - 1e-6        # D4 of the first run lay at y = -0.31
    assert z['x_min'] < tray['x_min'] - 0.15 and z['x_max'] > tray['x_max'] + 0.15
    sys.path.insert(0, SCRIPTS)
    import gen_inspection_world as gw
    assert {k: round(v, 3) for k, v in gw.station_config()['ignore_zone'].items()} == z      # yaml = generator


def test_merged_tracks_keep_their_old_id_as_an_alias():
    tr = DebrisTracker()
    a = Track(id='D11', first_seen=1.0, last_seen=5.0)
    b = Track(id='D15', first_seen=2.0, last_seen=5.0)
    a.cells[(1, 1)] = [1, 0.05, True]
    b.cells[(5, 5)] = [1, 0.05, True]
    tr.tracks = [a, b]
    tr.absorb(a, b)
    tr.tracks = [t for t in tr.tracks if t.state != 'merged']
    assert tr.aliases_of('D11') == ['D15'] and tr.get('D15') is a and tr.aliases_of('D15') == []


def test_bridge_resolves_a_task_for_an_id_that_was_merged_away():
    b = ManipulationBridge(None, log=lambda s: None)
    b.on_pose((2.0, 0.0, 0.0))
    b.on_debris(json.dumps(dict(frame_id='map', stamp=1.0, objects=[
        dict(id='D11', x=2.5, y=0.28, yaw=0.0, size=[0.06, 0.06, 0.06], stamp=1.0, aliases=['D15'])])))
    # the target position is far from D11 (so the old 'one object within 0.25 m' fallback cannot find it): only the alias can
    o = b.object_in_base('D15', 2.0, target=dict(x=9.0, y=9.0))
    assert o is not None and abs(o['x'] - 0.5) < 1e-6
    assert b.object_in_base('D99', 2.0, target=dict(x=9.0, y=9.0)) is None


def test_arm_status_message_carries_arm_folded_and_unfolded_arm_is_masked():
    from sewer_perception.inspection_core import InspectionCore
    from sewer_perception import interfaces as itf
    assert itf.manipulation_msg('failed', 1.0, arm_folded=False)['arm_folded'] is False
    assert itf.manipulation_msg('idle', 1.0)['arm_folded'] is True
    prior = OccupancyMap.load(os.path.join(GZ, 'maps', 'sewer_map_v2'))
    g = Graph.load(os.path.join(GZ, 'config', 'network_graph_v2.yaml'))
    core = InspectionCore(prior, g.nodes, g.edges)
    assert core.exclusion() is None
    core.on_manipulation(itf.manipulation_msg('failed', 1.0, arm_in_scan_plane=False, arm_folded=False))
    assert core.exclusion() is not None                    # state 'failed' is not a busy state, the unfolded arm still counts
    core.on_manipulation(itf.manipulation_msg('failed', 2.0, arm_in_scan_plane=False, arm_folded=True))
    assert core.exclusion() is None
    core.on_manipulation(itf.manipulation_msg('idle', 3.0, arm_in_scan_plane=True, arm_folded=True))
    assert core.exclusion() is not None
    core.on_manipulation(itf.manipulation_msg('approaching', 4.0, arm_in_scan_plane=False, arm_folded=True))
    assert core.exclusion() is not None                    # every busy state is masked, also while the arm only waits


# ------------------------------------------------------------------ simulated poses
def test_every_debris_model_has_a_pose_publisher_a_bridge_entry_and_a_subscription():
    sys.path.insert(0, SCRIPTS)
    import inspection_scene as sc
    ids = [f"debris_{s['id']}" for s in sc.SMALL_DEBRIS]
    world = open(os.path.join(GZ, 'worlds', 'sewer_inspection.sdf')).read()
    bridge = yaml.safe_load(open(os.path.join(GZ, '..', 'sewer_manipulation', 'config', 'bridge_inspection.yaml')))
    topics = {b['ros_topic_name']: b['gz_topic_name'] for b in bridge}
    for name in ids:
        model = re.search(rf'<model name="{name}">.*?</model>', world, re.S).group(0)
        assert 'gz-sim-pose-publisher-system' in model and '<use_pose_vector_msg>true' in model, name
        assert topics[f'sim/pose/{name}'] == f'/model/{name}/pose', name
    pytest.importorskip('rclpy')
    from sewer_manipulation.manipulation_node import SIM_MODELS
    assert list(SIM_MODELS) == ids


# ------------------------------------------------------------------ live mission view
@pytest.fixture(scope='module')
def net():
    g = Graph.load(os.path.join(GZ, 'config', 'network_graph_v2.yaml'))
    return g, OccupancyMap.load(os.path.join(GZ, 'maps', 'sewer_map_v2'))


def test_the_live_map_is_unknown_until_corridors_are_explored(net):
    g, omap = net
    tr = CoverageTracker(g)
    grid = mv.known_grid(omap, g, tr)
    assert (grid == mv.UNKNOWN).all() and mv.known_fraction(grid) == 0.0
    for x in np.arange(0.0, 6.0, 0.25):                                   # drive from A along the entry corridor
        tr.update_pose(float(x), 0.0, 0.0, True)
    grid = mv.known_grid(omap, g, tr)
    i, j, _ = omap.cells(np.array([3.0]), np.array([0.0]))
    assert grid[j[0], i[0]] == mv.FREE                                    # explored corridor floor: known and free
    i, j, _ = omap.cells(np.array([3.0]), np.array([0.6]))
    assert grid[j[0], i[0]] == mv.OCCUPIED                                # its wall is drawn too
    i, j, _ = omap.cells(np.array([14.0, 3.0]), np.array([6.0, 0.0]))
    assert grid[j[0], i[0]] == mv.UNKNOWN                                 # an unexplored corridor stays unknown
    assert 0.0 < mv.known_fraction(grid) < 0.2
    more = mv.known_fraction(grid)
    for x in np.arange(6.0, 8.0, 0.25):
        tr.update_pose(float(x), 0.0, 0.0, True)
    assert mv.known_fraction(mv.known_grid(omap, g, tr)) > more           # the map keeps filling in


def test_blocked_stretches_are_occupied_and_coverage_segments_cover_every_corridor(net):
    g, omap = net
    tr = CoverageTracker(g)
    status = {'J1-J4': dict(gap=0.0, blocked=True, s_min=3.5, s_max=4.0, offset=0.0, observed=1.0, cells=50)}
    tr.set_status(status)
    grid = mv.known_grid(omap, g, tr)
    blocked = [s for e, segs in mv.bin_segments(g, tr) if Graph.key(e) == 'J1-J4' for _, _, s in segs]
    assert 'blocked' in blocked
    assert (grid == mv.OCCUPIED).any()                                    # the blocked bins are drawn as obstacles
    segs = mv.bin_segments(g, tr)
    assert len(segs) == len(g.edges) and all(len(s) > 0 for _, s in segs)
    assert mv.state_colour('SAFE_STOP')[0] == 1.0 and mv.state_colour('EXPLORE') == mv.DEFAULT_STATE_COLOUR


# ------------------------------------------------------------------ start-up and the short demo mission
def test_mission_manager_waits_for_the_first_pose_instead_of_crashing(net):
    """A short start-up delay (full_mission.launch.py) can start the manager before the localizers publish a pose: it
    crashed in Explorer.observe(None) and the robot never moved (found running the demo)."""
    from sewer_planning.mission_manager import INITIALIZE, MissionManager, MissionParams
    from sewer_planning.route_cost import CostParams, RouteModel
    g, omap = net
    mm = MissionManager(g, RouteModel(g, omap, CostParams()), params=MissionParams(init_timeout=20.0))
    out = mm.tick(1.0, None, None, np.eye(2) * 1e-3, 0.9, 'RELIABLE', {}, [], [], None, None)
    assert out['state'] == INITIALIZE and 'pose' in mm.reason
    out = mm.tick(2.0, (0.0, 0.0), 2.0, np.eye(2) * 1e-3, 0.9, 'RELIABLE', {}, [], [], None, None)   # a pose arrives
    assert out['state'] == INITIALIZE                                                               # still waiting for the manipulator


def test_demo_graph_is_the_entry_corridor_and_the_first_side_corridor():
    g = Graph.load(os.path.join(GZ, 'config', 'network_graph_demo.yaml'))
    assert sorted(g.nodes) == ['A', 'J1', 'J2'] and len(g.edges) == 2 and g.start == 'A'
    full = Graph.load(os.path.join(GZ, 'config', 'network_graph_v2.yaml'))
    assert all(g.nodes[k] == full.nodes[k] for k in g.nodes)                                       # same coordinates as v2
    total = sum(g.length(e) for e in g.edges)
    assert total == pytest.approx(14.0) and total < 0.3 * sum(full.length(e) for e in full.edges)


# ------------------------------------------------------------------ pickup reliability (grasp bench findings)
def _near_cluster(xy, rel=(0.48, 0.0), cam=(1.0, 0.0)):
    from sewer_perception.debris_detector import Cluster
    pts = np.column_stack([xy, np.full(len(xy), 0.05)])
    return Cluster(pts, tuple(pts.mean(0)), 0.0, 0.1, 'depth', rel, cam)


def test_near_view_showing_only_one_side_is_taken_as_deep_as_it_is_wide():
    """An object as tall as the camera shows only its facing side (0.08 x 0.00 m in Gazebo): published square, centred
    behind that side as seen from the camera."""
    face = np.column_stack([np.full(60, 0.30), np.linspace(-0.04, 0.04, 60)])        # a side at x = 0.30, camera at +x
    t = Track(id='D1', first_seen=0.0, last_seen=0.0)
    for k in range(4):
        t.add(_near_cluster(face, cam=(1.0, 0.0)), k * 0.2)
    g = t.geometry()
    assert abs(g['width'] - g['length']) < 1e-6 and 0.07 < g['length'] < 0.09
    assert abs(g['x'] - 0.26) < 0.01 and abs(g['y']) < 0.01


def test_grasp_point_moves_towards_the_end_of_a_long_object_to_clear_the_palm():
    from sewer_manipulation.manipulation_controller import ManipulationController
    c = ManipulationController()
    c.tip, c.heading = np.array(c.geo.stow, float), 0.0
    assert c.request(dict(type='pickup', task_id='T', object_id='D'), 0.0,
                     dict(x=0.45, y=0.0, yaw=0.0, width=0.05, length=0.10, height=0.05))
    grasp = [arg for kind, arg in c.steps if kind == 'move'][1]
    assert abs(grasp[0] - (0.45 - (0.05 - c.p.palm_reach))) < 1e-9 and abs(grasp[1]) < 1e-9      # 1.4 cm back
    c = ManipulationController()
    c.tip, c.heading = np.array(c.geo.stow, float), 0.0
    c.request(dict(type='pickup', task_id='T', object_id='D'), 0.0,
              dict(x=0.45, y=0.0, yaw=0.0, width=0.05, length=0.05, height=0.05))
    assert abs([arg for kind, arg in c.steps if kind == 'move'][1][0] - 0.45) < 1e-9               # short: at its centre


def test_robot_moved_is_judged_by_wheel_odometry_not_by_the_jittering_estimate():
    b = ManipulationBridge(None, log=lambda s: None)
    t = 0.0
    for k in range(30):                                     # the base stands still; the estimate jitters 0.15 rad
        t = k * 0.05
        b.on_odom(t, (1.0, 0.0, 0.0))
        b.on_pose((1.0, 0.0, 0.15 * (k % 2)))
        b._record_pose(t)
    assert b.base_at_rest(t)
    b.work_pose = b._motion_pose(t)
    assert not b.base_moved_while_working(t)
    for k in range(30, 50):                                 # now it really drives
        t = k * 0.05
        b.on_odom(t, (1.0 + 0.01 * (k - 29), 0.0, 0.0))
    assert b.base_moved_while_working(t) and not b.base_at_rest(t)


def test_objects_off_the_loaded_graph_have_no_approach_point():
    from sewer_planning.point_route import approach_points
    g = Graph.load(os.path.join(GZ, 'config', 'network_graph_demo.yaml'))
    assert approach_points(g, 2.5, 0.28, 0.03, 0.36)                   # S1, on the entry corridor
    assert not approach_points(g, 10.0, 6.27, 0.04, 0.36)              # S5: beyond J2, outside the demo graph
    assert not approach_points(g, 8.0, 8.5, 0.04, 0.36)                # far past a corridor's end


def test_release_waits_for_the_camera_to_locate_the_tray():
    """Dropping on the estimated pose alone misses the tray: the release waits for a fresh view, then falls back."""
    b = ManipulationBridge({'tray': dict(x_min=-0.44, x_max=-0.24, y_min=-0.15, y_max=0.15)}, log=lambda s: None)
    b.on_pose((0.05, 0.0, math.pi))
    b.base_at_rest = lambda now: True
    sent = []
    b.ctl.request = lambda task, now, *a, **k: sent.append(now)
    task = dict(task_id='T5', type='release', mission_type='DISPOSE', object_id='D1', target={})
    b.pending = (task, 10.0)
    b.start_pending(10.0)
    b.start_pending(10.0 + b.tray_wait - 0.1)
    assert not sent and b.pending is not None
    b.start_pending(10.0 + b.tray_wait + 0.1)                       # never seen: station configuration
    assert sent and b.pending is None
    sent.clear()
    b.pending, b.tray_seen = (task, 20.0), (20.0, 0.34, 0.0)        # seen just now: no waiting
    b.start_pending(20.0)
    assert sent == [20.0]


def test_follower_takes_up_a_stand_off_point_that_shifts_after_the_arrival():
    """Demo run 2 sat at a stand-off point for 15 minutes: the follower had arrived, the Mission Manager wanted a
    slightly different heading (or point), and neither moved. What counts as arrived must be at least as strict in the
    follower as in the manager."""
    from sewer_planning.pursuit import off_goal
    cfg = yaml.safe_load(open(os.path.join(sim2d.GAZEBO_PKG, '..', 'sewer_planning', 'config', 'mission.yaml')))
    assert not off_goal((2.0, 0.0, 0.50), (2.05, 0.0), 0.52, 0.1, 0.05)
    assert off_goal((2.0, 0.0, 0.50), (2.05, 0.0), 0.60, 0.1, 0.05)          # heading moved
    assert off_goal((2.0, 0.0, 0.50), (2.12, 0.0), 0.50, 0.1, 0.05)          # point moved
    assert not off_goal((2.0, 0.0, 0.50), (2.0, 0.0), None, 0.1, 0.05)
    from sewer_planning.mission_manager import MissionParams

    def find(d, key):
        if key in d:
            return d[key]
        return next((v for v in (find(c, key) for c in d.values() if isinstance(c, dict)) if v is not None), None)
    launch = open(os.path.join(sim2d.GAZEBO_PKG, '..', 'sewer_bringup', 'launch', 'mission_manager.launch.py')).read()
    goal_tol = float(re.search(r"'goal_tol': ([\d.]+)", launch).group(1))
    assert goal_tol < find(cfg, 'arrive_tol') and 0.05 < MissionParams().align_tol      # follower yaw_tol is 0.05

def test_carrying_motion_changes_gradually_even_at_a_corner():
    from sewer_planning.pursuit import ease
    v, w, trace = 0.5, 0.0, []
    for _ in range(40):                                  # corner: pursuit asks for a dead stop and 1 rad/s
        nv, nw = ease(v, w, 0.0, 1.0, 0.05)
        assert v - nv <= 0.6 * 0.05 + 1e-9 and nw - w <= 1.0 * 0.05 + 1e-9 and nw <= 0.6 + 1e-9
        v, w = nv, nw
        trace.append(v)
    assert v == 0.0 and abs(w - 0.6) < 1e-9 and sum(trace) * 0.05 < 0.25      # stops within 25 cm of the corner point
    assert abs(ease(0.0, 0.0, 0.5, 0.0, 0.05)[0] - 0.015) < 1e-9


def test_one_sliver_view_does_not_widen_a_small_object():
    """Demo run: three near views gave 10 x 5 cm, a fourth a 2 cm sliver beside it; pooled they read 13 x 12 cm."""
    rng = np.random.default_rng(0)
    t = Track(id='D1', first_seen=0.0, last_seen=0.0)
    good = [np.column_stack([rng.uniform(-0.025, 0.025, 150) + 2.0, rng.uniform(-0.05, 0.05, 150) + 1.0])
            for _ in range(3)]
    sliver = np.column_stack([rng.uniform(0.0, 0.015, 150) + 2.08, rng.uniform(0.0, 0.015, 150) + 1.03])
    t.recent = good + [sliver]
    t.points = np.column_stack([np.concatenate(t.recent), np.full(600, 0.04)])
    t.cells = {tuple(k): [5, 0.05, True] for k in np.unique(np.floor(t.points[:, :2] / 0.02).astype(int), axis=0)}
    t.hits = 10
    g = t.geometry()
    assert g['width'] < 0.07 and 0.08 < g['length'] < 0.12 and abs(g['x'] - 2.0) < 0.015

