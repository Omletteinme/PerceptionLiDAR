#!/usr/bin/env python3
"""One row per mission run of tests/demo_batch.sh, with PASS/FAIL against the acceptance criteria (EVALUATION: the
outcome is read from the simulator's object poses).

A run passes when it ends in MISSION_COMPLETE, never entered SAFE_STOP, every graspable object of its route really lies
in the tray, the too-wide slab S3 and the too-heavy beam S6 were never asked to be picked up, and (demo only) it took at
most DEMO_LIMIT seconds from launch.
Usage: batch_summary.py --kind demo|full <run_dir> [<run_dir> ...]
"""
import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'sewer_gazebo', 'scripts'))
import inspection_scene as scene                                     # noqa: E402

TRUTH = {d['id']: (d['x'], d['y']) for d in scene.SMALL_DEBRIS}
EXPECTED = dict(demo=('S1', 'S2', 'S4'), full=('S1', 'S2', 'S4', 'S5'))
FORBIDDEN = ('S3', 'S6')
DEMO_LIMIT = 300                                                     # [s] wall time from launch, headless
MATCH = 0.6                                                          # a target this close to an object's place is it


def name_of(x, y):
    key = min(TRUTH, key=lambda k: math.hypot(x - TRUTH[k][0], y - TRUTH[k][1]))
    return key if math.hypot(x - TRUTH[key][0], y - TRUTH[key][1]) <= MATCH else f'phantom({x:.1f},{y:.1f})'


def load(path, default=None):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return default


def attempts_of(check):
    """{object: [outcome of each PICKUP / DISPOSE request]}, and the set of objects a pickup was requested for."""
    attempts, ids, asked, seen = {}, {}, set(), set()
    for t in check.get('tasks', []):
        if t.get('type') not in ('PICKUP', 'DISPOSE') or t['task_id'] in seen:
            continue
        seen.add(t['task_id'])
        if t['type'] == 'PICKUP':
            key = ids[t.get('object_id')] = name_of(t['target']['x'], t['target']['y'])
            asked.add(key)
            mine = [m for m in check.get('manipulation', []) if m.get('task_id') == t['task_id']]
            failed = [m.get('reason', '') for m in mine if m.get('state') == 'FAILED']
            result = ('held' if any(m.get('state') == 'HOLDING' and m.get('verified') for m in mine)
                      else failed[-1].split(' (')[0] if failed else 'no result')
        else:
            key = ids.get(t.get('object_id'), t.get('object_id'))
            mine = [d for d in check.get('disposal', []) if d.get('task_id') == t['task_id']]
            result = ('disposed' if any(d.get('verified') for d in mine)
                      else 'drop ' + str(mine[-1].get('reason', '')).split(' (')[0] if mine else 'drop: no result')
        attempts.setdefault(key, []).append(result)
    return attempts, asked


def summarize(run, kind):
    check = load(os.path.join(run, 'mission_check.json'))
    try:
        with open(os.path.join(run, 'wall_s.txt')) as f:
            wall = int(f.read())
    except (OSError, ValueError):
        wall = None
    if check is None:
        return dict(run=run, passed=False, state=None, wall=wall, tray=[], why=['no mission_check.json'], attempts={},
                    rejected={})
    tray = [n.replace('debris_', '') for n in check.get('debris_in_tray_sim_state', [])]
    attempts, asked = attempts_of(check)
    why = []
    if check.get('final_state') != 'MISSION_COMPLETE':
        why.append(f"ended in {check.get('final_state')}")
    stops = [reason for state, reason in check.get('states', []) if state == 'SAFE_STOP']
    if stops:
        why.append(f'SAFE_STOP: {stops[0]}')
    for key in EXPECTED[kind]:
        if key not in tray:
            why.append(f"{key} not in tray ({', '.join(attempts.get(key, [])) or 'never attempted'})")
    why += [f'{key} was attempted' for key in FORBIDDEN if key in asked]
    if kind == 'demo' and (wall is None or wall > DEMO_LIMIT):
        why.append(f'time {wall} s > {DEMO_LIMIT} s')
    report = load(os.path.join(run, 'mission_report.json'), {}) or {}
    debris = (load(os.path.join(run, 'final_debris.json'), {}) or {}).get('objects', [])
    place = {o['id']: (o['x'], o['y']) for o in debris}
    rejected = {name_of(*place[r['id']]) if r['id'] in place else r['id']: r['reason']
                for r in (report.get('debris') or {}).get('rejected', [])}
    return dict(run=run, passed=not why, state=check.get('final_state'), wall=wall, tray=tray, why=why,
                attempts=attempts, rejected=rejected)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--kind', choices=sorted(EXPECTED), required=True)
    ap.add_argument('runs', nargs='+')
    a = ap.parse_args()
    rows = [summarize(r, a.kind) for r in a.runs]
    for r in rows:
        print(f"{'PASS' if r['passed'] else 'FAIL'} {os.path.basename(r['run'])}: {r['state']} {r['wall']} s, "
              f"tray {r['tray']}")
        for key in sorted(r['attempts'], key=str):
            print(f"     {key}: {' -> '.join(r['attempts'][key])}")
        if r['why']:
            print(f"     why: {'; '.join(r['why'])}")
            if r['rejected']:
                print(f"     rejected by the planner: {r['rejected']}")
    if len(rows) > 1:
        print(f"{sum(r['passed'] for r in rows)}/{len(rows)} runs passed")


if __name__ == '__main__':
    main()
