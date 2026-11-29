#!/usr/bin/env python3
"""Build src/sewer_bringup/config/mission.rviz from view_b.rviz (the localization view) for the integrated mission.

Adds the live map (/exploration/map: unknown until explored), the mission markers (coverage, target, station, state text) and
the perception markers (debris boxes, defects); dims the static prior map; hides the clutter (raw scan, baseline particles).
Usage: python3 tests/make_mission_rviz.py      (run from ~/sewer_ws; rewrites the config file)
"""
import copy
import os

import yaml

ROOT = os.path.expanduser('~/sewer_ws/src/sewer_bringup/config')
src = yaml.safe_load(open(os.path.join(ROOT, 'view_b.rviz')))
displays = src['Visualization Manager']['Displays']


def named(prefix):
    return next(d for d in displays if d.get('Name', '').startswith(prefix))


# the prior map becomes a faint backdrop, the live map is drawn over it
prior = named('Prior map')
prior['Name'] = 'Prior map (faint backdrop)'
prior['Alpha'] = 0.25
live = copy.deepcopy(prior)
live.update({'Name': 'LIVE MAP (fills in as the robot explores)', 'Alpha': 1.0, 'Draw Behind': False})
live['Topic'] = dict(prior['Topic'], Value='/exploration/map')
displays.insert(displays.index(prior) + 1, live)

for prefix in ('LiDAR as measured', 'Baseline particles', 'Baseline estimate', 'Baseline status'):
    named(prefix)['Enabled'] = False
    named(prefix)['Value'] = False


def marker_array(name, topic):
    return {'Class': 'rviz_default_plugins/MarkerArray', 'Enabled': True, 'Name': name, 'Namespaces': {},
            'Topic': {'Depth': 5, 'Durability Policy': 'Volatile', 'History Policy': 'Keep Last',
                      'Reliability Policy': 'Reliable', 'Value': topic}, 'Value': True}


displays.append(marker_array('Mission: coverage bins, target, station, state', '/mission/markers'))
displays.append(marker_array('Perception: debris boxes and defects', '/perception/markers'))
src['Visualization Manager']['Views']['Current'] = dict(
    next(v for v in src['Visualization Manager']['Views']['Saved'] if v['Name'].startswith('Overview')))
with open(os.path.join(ROOT, 'mission.rviz'), 'w') as f:
    yaml.safe_dump(src, f, sort_keys=False)
print('wrote', os.path.join(ROOT, 'mission.rviz'), 'with', len(displays), 'displays')
