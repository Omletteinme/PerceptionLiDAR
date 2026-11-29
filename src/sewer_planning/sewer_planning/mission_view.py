"""What the mission looks like on a screen: the live map and the markers (pure NumPy, no ROS).

CUSTOM code. mission_manager_node.py turns these results into nav_msgs/OccupancyGrid and visualization_msgs/MarkerArray
for RViz (config/mission.rviz), so the map visibly FILLS IN as the robot explores.

The a-priori corridor map is the known structure of the network. The robot does not 'see' it all at once: a stretch of
corridor becomes known when the coverage tracker marks its bins explored (the robot drove through it with a trusted
pose), and a stretch the blockage detector found blocked is drawn as occupied. Nothing here reads ground truth.
"""
import numpy as np

from .coverage_tracker import BLOCKED, EXPLORED, SKIPPED, UNEXPLORED

UNKNOWN, FREE, OCCUPIED = -1, 0, 100                      # nav_msgs/OccupancyGrid values
BIN_COLOURS = {EXPLORED: (0.2, 0.9, 0.3), UNEXPLORED: (0.6, 0.6, 0.6), BLOCKED: (1.0, 0.2, 0.2),
               SKIPPED: (1.0, 0.6, 0.1)}
STATE_COLOURS = {'MISSION_COMPLETE': (0.2, 1.0, 0.3), 'SAFE_STOP': (1.0, 0.2, 0.2),
                 'LOCALIZATION_RECOVERY': (1.0, 0.75, 0.1), 'PICKUP': (0.3, 0.7, 1.0), 'VERIFY_PICKUP': (0.3, 0.7, 1.0),
                 'DISPOSE': (0.8, 0.5, 1.0), 'VERIFY_DISPOSAL': (0.8, 0.5, 1.0), 'RETURN_TO_DISPOSAL': (0.8, 0.5, 1.0)}
DEFAULT_STATE_COLOUR = (1.0, 1.0, 1.0)


def state_colour(state):
    return STATE_COLOURS.get(state, DEFAULT_STATE_COLOUR)


def bin_segments(graph, tracker):
    """[(edge, [(p0, p1, bin state), ...]), ...]: every coverage bin of every corridor as a 2D segment on its centre
    line, for coloured line markers."""
    out = []
    for e in graph.edges:
        half = 0.5 * graph.length(e) / len(tracker.centres[e])
        segs = [(tuple(graph.point(e, s - half)), tuple(graph.point(e, s + half)), st)
                for s, st in zip(tracker.centres[e], tracker.bin_states(e))]
        out.append((e, segs))
    return out


def known_grid(omap, graph, tracker, wall_pad=0.30):
    """int8 [h, w] occupancy grid on the prior map's grid: UNKNOWN everywhere except around the corridor bins the robot
    has explored (the prior map's free space and walls there: FREE / OCCUPIED) and the bins found BLOCKED (their free space
    becomes OCCUPIED). `wall_pad` widens each bin's rectangle sideways so the corridor walls are drawn too."""
    grid = np.full((omap.h, omap.w), UNKNOWN, np.int8)
    lat = 0.5 * graph.width + wall_pad if hasattr(graph, 'width') else 0.5 + wall_pad
    for e in graph.edges:
        half = 0.5 * graph.length(e) / len(tracker.centres[e])
        for s, st in zip(tracker.centres[e], tracker.bin_states(e)):
            if st not in (EXPLORED, BLOCKED):
                continue
            p0, p1 = graph.point(e, s - half), graph.point(e, s + half)
            horizontal = abs(p1[1] - p0[1]) < abs(p1[0] - p0[0])
            x0, x1 = min(p0[0], p1[0]), max(p0[0], p1[0])
            y0, y1 = min(p0[1], p1[1]), max(p0[1], p1[1])
            if horizontal:
                y0, y1 = y0 - lat, y1 + lat
            else:
                x0, x1 = x0 - lat, x1 + lat
            i0, i1 = int(np.floor((x0 - omap.x0) / omap.res)), int(np.ceil((x1 - omap.x0) / omap.res))
            j0, j1 = int(np.floor((y0 - omap.y0) / omap.res)), int(np.ceil((y1 - omap.y0) / omap.res))
            i0, i1, j0, j1 = max(i0, 0), min(i1, omap.w), max(j0, 0), min(j1, omap.h)
            if i0 >= i1 or j0 >= j1:
                continue
            solid = omap.solid[j0:j1, i0:i1]
            if st == EXPLORED:
                patch = np.where(solid, OCCUPIED, FREE).astype(np.int8)
                grid[j0:j1, i0:i1] = np.where(grid[j0:j1, i0:i1] == OCCUPIED, OCCUPIED, patch)   # never erase a blockage
            else:
                grid[j0:j1, i0:i1] = np.where(solid, OCCUPIED, OCCUPIED).astype(np.int8)
    return grid


def known_fraction(grid):
    """Share of the cells that are known (for the status line and the tests)."""
    return float((grid != UNKNOWN).mean())
