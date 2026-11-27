"""Pick / carry / release sequencing with evidence-based verification. CUSTOM code (Account 2), pure Python, no ROS.

This is NOT the mission state machine (that is Account 1's Mission Manager). It executes one requested action at a
time (pickup, release, stow, stop), reports its own status and never moves the robot base. The Mission Manager's
/mission/task types map to it as PICKUP -> pickup, DISPOSE -> release (into the tray), STOP -> stop
(docs/mission_interfaces.md; the translation lives in manipulation_bridge.py).

Verification rules (a command acknowledgement is never treated as success):
  grasp   both finger contact sensors touch the SAME object (not a wall, the floor or the robot) AND the fingers
          stalled at a gap matching the expected object width (they did not close on nothing)
  lift    while lifting and carrying, both contacts and the finger gap persist; if the simulator's object pose is
          available, the object must also have risen by >= 0.08 m (simulated state, allowed by the build plan)
  hold    the fingers close past the object's width, or a finger reports no contact with it for > 1 s, while
          holding -> failed ('dropped'); Gazebo's contact messages flicker, so short gaps are tolerated
  release fingers open and neither finger touches the object for 0.5 s
  disposal released AND robot at the station AND the object is seen in the tray (depth-camera points inside the tray
          increase after the release, a sensor check) or, if available, the simulator's object pose is inside the tray
Objects are never teleported or attached by script: they are held by finger friction in the physics engine.
"""
import math
from dataclasses import dataclass

import numpy as np

from .arm_kinematics import ArmGeometry, FINGERS, JOINTS, fk, grasp_height, ik, radial_heading

IGNORE_CONTACT = ('sewer_robot', 'walls', 'floor', 'ground', 'decor')
# where successive objects go, left/right of the tray centre [m]: dropped on one spot they pile up and topple out
DROP_SLOTS = (0.0, 0.08, -0.08)


@dataclass
class CtlParams:
    speed: float = 0.10              # finger-centre speed [m/s] (0.25 made the real arm time out: its joint controllers lag)
    joint_tol: float = 0.05          # arm joints converged when |q - cmd| < tol [rad]
    palm_reach: float = 0.036        # a long object is held this far from its far end [m]: its other end stays clear of
                                     # the palm, and both columns of the pads' contact points lie on it either side of
                                     # its centre (held at the front column, it slid out during the lift: grasp bench)
    move_margin: float = 10.0        # timeout = path time + margin [s] (a loaded simulator moves the arm slowly)
    above: float = 0.12              # the open gripper is lowered onto the object from this far above it
    lift: float = 0.12
    squeeze: float = 0.02            # close each finger this far past the expected surface (grip force)
    finger_open_margin: float = 0.02
    gap_tol_lo: float = 0.02
    width_slack: float = 0.03        # perception over-estimates a small object's width by 2-4 cm (rotated box, depth smear):
                                     # plan the grasp when the estimate is at most this much over the opening; the fingers
                                     # close until they touch and the real gap is verified
    gap_tol_verify_lo: float = 0.08 # grasp verification: the gap may be this much narrower than perception's width (the
                                     # squeeze after contact takes 2 x 0.012 m, and the fingers sink in a little)
    gap_tol_hi: float = 0.03
    close_timeout: float = 6.0       # the fingers are ramped shut until contact; give up after this long [s]
    close_speed: float = 0.05        # each finger closes at this speed [m/s] (a hard slam pushes light objects away)
    squeeze_contact: float = 0.045  # once both fingers touch the object, command this far inside where they stopped
                                    # (x finger gain 300 N/m = about 13 N). A stiffer finger controller (900 N/m) made
                                    # held objects slip much more often (grasp bench), too little force lets them sag
    contact_settle: float = 1.2      # ... and wait this long for the contacts to settle before verifying [s]; a cube
                                     # pinched at its corners (the gripper is a few degrees off its yaw) turns flat between
                                     # the pads first: lifting at once tipped it out of the fingers (grasp probe)
    stall_vel: float = 0.003         # finger speed below this [m/s] counts as stalled
    stall_time: float = 0.4
    contact_hold: float = 0.5        # a contact counts as present if seen within this time [s]
    verify_hold: float = 1.0         # grasp verification: Gazebo friction contacts flicker, accept contacts this recent [s]
    fold_tol: float = 0.02           # the arm counts as folded when its tip is this close to the stow point [m]
    max_step: float = 0.1             # longest time step the arm path advances in one tick [s]
    shift_tol: float = 0.025         # a held object may settle between the pads' contact points and let the fingers
                                     # this much closer (a can moving to the middle: 13 mm, taken for a drop and let go);
                                     # an object that is really gone lets them shut
    drop_time: float = 1.0           # no contact message from a finger for this long while holding -> lost
    hold_grace: float = 0.3          # a failed hold check must persist this long before it counts
    release_wait: float = 0.8
    min_rise: float = 0.08
    max_width: float = 0.09          # object extent across the fingers (inner opening 0.11 m minus 1 cm each side)


class ManipulationController:
    def __init__(self, geo=None, params=None):
        self.geo = geo or ArmGeometry()
        self.p = params or CtlParams()
        self.state = 'idle'
        self.reason = ''
        self.task_id = None
        self.object_id = None
        self.model = None                 # simulator model name of the held object, learned from the CONTACT sensors
        self.verification = {}
        self.disposal = dict(station_reached=False, object_released=False, disposal_verified=False, reason='')
        self.cmd = {j: 0.0 for j in JOINTS + FINGERS}
        self.tip = None
        self.heading = 0.0
        self.steps = []
        self.step_data = {}
        self.obj = None
        self.t = 0.0
        self._in_retreat = False          # the steps currently queued are a fold-up after a failure
        self.releases = 0                 # objects let go over the tray so far (picks the next drop slot)
        self._q = {}                      # the latest joint positions (for a STOP that freezes at the real pose)

    # ------------------------------------------------------------------ requests
    def request(self, task, t, obj=None, station_reached=False, drop=None):
        """task: dict(type, task_id[, object_id]) with type pickup / release / stow / stop.
        obj (pickup): dict(x, y, yaw, width, length, height) in base_link.
        drop (release): (x, y) in base_link where the object should go (the tray centre); None = straight ahead."""
        typ = task['type']
        self.task_id = task.get('task_id')
        if typ in ('stop', 'abort'):
            # freeze the arm where it is and keep holding whatever is held (Mission Manager SAFE_STOP). The command is
            # pulled back to the joints' ACTUAL positions: at the faster arm speed the command runs ahead of the joints,
            # and the arm would otherwise keep moving to it after the stop.
            self.steps, self.step_data = [], {}
            for j in JOINTS:
                if j in self._q:
                    self.cmd[j] = self._q[j]
            self._in_retreat = False
            if self.state not in ('lifting', 'holding', 'releasing'):
                self.state = 'idle' if self.state != 'failed' else 'failed'
            elif self.state in ('lifting', 'releasing'):
                self.state = 'holding' if self.model is not None else self.state
            self.reason = 'stopped'
            return True
        if typ == 'stow':
            self.state, self.reason = 'idle', 'stowing'
            self.steps = [('move', tuple(self.geo.stow))]
            self.step_data = {}
            self._in_retreat = False
            return True
        if typ == 'pickup':
            if self.state == 'holding':
                self.reason = 'rejected: already_holding'      # keep holding; the request is simply refused
                return False
            if self._in_retreat and self.steps:
                return False        # the arm is still folding up after a failure: never cancel that (bridge waits for it)
            self.object_id = task.get('object_id')
            self.model = None
            self.verification = {}
            return self._plan_pickup(obj)
        if typ == 'release':
            self.disposal = dict(station_reached=bool(station_reached), object_released=False,
                                 disposal_verified=False, reason='')
            return self._plan_release(drop)
        return self._fail(f'unknown task {typ}', retreat=False)

    def folded(self):
        """The arm is at the stow point (out of the LiDAR plane and the camera's view) and not about to move."""
        if self.tip is None:
            return True
        at_stow = float(np.linalg.norm(np.array(self.tip, float) - np.array(self.geo.stow, float))) < self.p.fold_tol
        return at_stow and not any(kind in ('move', 'joint_stow') for kind, _ in self.steps)

    def _joint_stow(self):
        """Last resort when the fold-up itself failed: command the stow pose straight in joint space (no path planning)."""
        sol = ik(self.geo, tuple(self.geo.stow))
        if sol is not None:
            for j, v in zip(JOINTS, sol):
                self.cmd[j] = float(v)
            self.tip = np.array(self.geo.stow, float)
        self.cmd[FINGERS[0]] = self.cmd[FINGERS[1]] = float(self.geo.finger_max)

    def _fail(self, reason, retreat=True):
        """Report the failure (state stays 'failed' with the reason until the next task) and, unless aborted, fold
        the arm safely out of the LiDAR plane: open the fingers, lift, stow. Retries are the Mission Manager's call.

        The arm is NEVER left unfolded after a failure: a planning-time failure (retreat=False) still folds it if it is
        not at the stow point, and a failure during the fold-up itself falls back to a joint-space stow. (Found in the
        first Gazebo mission: an arm left lowered in front of the robot was tracked as debris by the camera, built a
        phantom blockage in the LiDAR and ended the mission.)"""
        retreating = self._in_retreat
        self.state, self.reason = 'failed', reason
        self.step_data = {}
        if reason == 'aborted':
            self.steps, self._in_retreat = [], False        # Mission Manager STOP: freeze where we are
            return False
        if retreating or self.tip is None:
            self.steps, self._in_retreat = [], False
            self._joint_stow()
        elif retreat or not self.folded():
            up = (float(self.tip[0]), float(self.tip[1]), float(self.tip[2]) + self.p.above, self.heading)
            self.steps = [('fingers_to', self.geo.finger_max), ('move', up), ('move', tuple(self.geo.stow))]
            self._in_retreat = True
        else:
            self.steps = []
        return False

    def _plan_pickup(self, obj):
        g, p = self.geo, self.p
        if obj is None:
            return self._fail('no_object_geometry', retreat=False)
        self.obj = dict(obj)
        x, y = obj['x'], obj['y']
        radial = radial_heading(g, (x, y))
        # the fingers point along the gripper heading and close across it: point them along the object's long side
        # (so they squeeze its width) or, if the length fits too, along its short side; prefer the heading closest to
        # straight out from the turret (smallest wrist twist) that the arm can reach
        options = [(obj['yaw'], obj['width'], obj['length']), (obj['yaw'] + math.pi, obj['width'], obj['length']),
                   (obj['yaw'] + math.pi / 2, obj['length'], obj['width']),
                   (obj['yaw'] - math.pi / 2, obj['length'], obj['width'])]      # heading, across, along the fingers
        zg = grasp_height(g, obj['height']) - g.base_z
        best = None
        # Perception over-estimates a small object's width by a few cm, so an estimate slightly over the limit is still
        # tried, but only when no heading fits within the limit itself (the narrow side is always preferred).
        for limit in (p.max_width, p.max_width + p.width_slack):
            for h, w, along in options:
                if w > limit:
                    continue
                h = math.atan2(math.sin(h), math.cos(h))
                twist = abs(math.atan2(math.sin(h - radial), math.cos(h - radial)))
                # The palm sits palm_reach behind the finger centre. An object longer than that along the fingers would be
                # under it, the gripper would land on the object and close over it: grip it that much nearer its end.
                back = max(0.0, along / 2 - p.palm_reach)
                tx, ty = x - back * math.cos(h), y - back * math.sin(h)
                if all(ik(g, (tx, ty, z), h) is not None for z in (zg, zg + p.above, zg + p.lift)):
                    if best is None or twist < best[0]:
                        best = (twist, h, w, tx, ty)
            if best is not None:
                break
        if best is None:
            if min(obj['length'], obj['width']) > p.max_width + p.width_slack:
                return self._fail(f'too_wide_for_gripper ({min(obj["length"], obj["width"]):.3f} m)', retreat=False)
            return self._fail(f'unreachable (no gripper heading reaches the object at x={x:.2f} y={y:.2f} m in base_link; '
                              'the arm reaches x 0.25-0.60 ahead, |y| <= 0.35)', retreat=False)
        _, heading, w, x, y = best                         # (x, y) = where the finger centre goes
        self.obj['grasp_width'] = w
        # squeezing a slightly rotated object usually turns it flat between the fingers, so the gap may end anywhere
        # between its narrow side and the width measured by perception
        self.obj['min_width'] = min(obj['length'], obj['width'], w)
        above = (x, y, zg + p.above, heading)
        grasp = (x, y, zg, heading)
        lift = (x, y, zg + p.lift, heading)
        # open fully: the gripper's 11 cm opening leaves a 3 cm lateral tolerance around a 5 cm object, which matches
        # perception's position error (the old 2 cm margin missed objects by that much in Gazebo). The fingers are then
        # ramped shut until BOTH touch the object (see the 'close' step); q_close is only the floor of that ramp.
        q_open = g.finger_max
        q_close = max(0.0, w / 2 - p.squeeze)
        self.state, self.reason = 'approaching', ''
        self._in_retreat = False
        self.steps = [('fingers_to', q_open), ('move', above), ('move', grasp),
                      ('state', 'grasping'), ('close', q_close), ('verify_grasp', None),
                      ('state', 'lifting'), ('move', lift), ('move', tuple(g.stow)), ('verify_lift', None),
                      ('state', 'holding')]
        self.step_data = {}
        return True

    def _plan_release(self, drop=None):
        g, p = self.geo, self.p
        h = self.obj['height'] if self.obj else 0.06
        zd = 0.04 + h / 2 + 0.03 - g.base_z                # drop with the object's bottom 3 cm above the tray rim
        dx, dy = drop if drop is not None else (g.grasp_x, 0.0)
        side = dy + DROP_SLOTS[self.releases % len(DROP_SLOTS)]
        if ik(g, (dx, side, zd + p.above)) is not None and ik(g, (dx, side, zd)) is not None:
            dy = side
        above, target = (dx, dy, zd + p.above), (dx, dy, zd)
        if ik(g, above) is None or ik(g, target) is None:
            # keep holding and do not move; the Mission Manager may reposition and retry
            self.disposal['reason'] = f'failed: drop point out of reach ({math.hypot(dx, dy):.2f} m)'
            return False
        self.state, self.reason = 'releasing', ''
        self.steps = [('mark_tray', None), ('move', above), ('move', target),
                      # lifted clear before the check: a delivered object may lean on an open finger (taken for stuck)
                      ('fingers_to', g.finger_max), ('wait', p.release_wait), ('move', above), ('verify_release', None),
                      ('state', 'released'), ('move', tuple(g.stow)),
                      ('verify_disposal', None)]
        self.step_data = {}
        return True

    # ------------------------------------------------------------------ helpers
    def _contacts(self, sense, hold=None):
        """Models touched by each finger recently: (set_left, set_right)."""
        t = self.t
        hold = self.p.contact_hold if hold is None else hold
        def recent(d):                                         # noqa: E306
            return {m for m, ts in d.items() if t - ts <= hold and m.split('::')[0] not in IGNORE_CONTACT}
        return recent(sense.get('left', {})), recent(sense.get('right', {}))

    def gap(self, q):
        return q.get(FINGERS[0], 0.0) + q.get(FINGERS[1], 0.0)

    def _arm_converged(self, q):
        return all(abs(q.get(j, 0.0) - self.cmd[j]) < self.p.joint_tol for j in JOINTS)

    def _hold_check(self, q, sense):
        """Is the object still between the fingers? (ok, info)

        Main signal: the finger gap. If the object slips out, the fingers close past its width. Second signal: the
        finger contact sensors. Gazebo only publishes contact messages on steps with contact, and friction contacts
        flicker, so a finger only counts as 'lost' after drop_time without any message naming the object."""
        ages = []
        for side in ('left', 'right'):
            ts = [v for m, v in sense.get(side, {}).items() if self.model is not None and m.split('::')[0] == self.model]
            ages.append(self.t - max(ts) if ts else math.inf)
        w = self.obj['grasp_width'] if self.obj else 0.0
        wmin = self.obj.get('min_width', w) if self.obj else 0.0
        gp = self.gap(q)
        if self.obj and 'held_gap' in self.obj:
            # the gap measured when both fingers touched the object: if the object slips out the fingers close past it
            held = self.obj['held_gap']
            gap_ok = max(0.012, held - self.p.shift_tol) <= gp <= held + 0.02
        else:
            gap_ok = (wmin - self.p.gap_tol_lo) <= gp <= (w + self.p.gap_tol_hi)
        ok = gap_ok and max(ages) <= self.p.drop_time
        info = dict(finger_gap=round(gp, 4), gap_ok=gap_ok, contact_age_left=round(min(ages[0], 99.0), 2),
                    contact_age_right=round(min(ages[1], 99.0), 2))
        return ok, info

    def _hold_failed(self, q, sense, sd, reason):
        """Run the hold check; fail with `reason` (and the evidence) if it has been failing for hold_grace."""
        ok, info = self._hold_check(q, sense)
        if ok:
            sd.pop('bad_since', None)
            return False
        sd.setdefault('bad_since', self.t)
        if self.t - sd['bad_since'] >= self.p.hold_grace:
            self.verification['hold_failure'] = info
            self._fail(reason)
            return True
        return False

    # ------------------------------------------------------------------ tick
    def tick(self, t, q, sense, obj_pose=None, tray_count=None):
        """Advance by one control step.

        q: joint positions (arm + fingers); sense: {'left': {model: last_contact_time}, 'right': {...}};
        obj_pose(model) -> (x, y, z) world or None (simulated state, optional);
        tray_count: number of depth points seen above the tray floor right now, or None.
        Returns the joint command dict.
        """
        self.t = t
        self._q = dict(q)
        if self.tip is None:
            p0 = fk(self.geo, [q.get(j, 0.0) for j in JOINTS])
            self.tip, self.heading = np.array(p0['tip']), p0['heading']
            for j in JOINTS:
                self.cmd[j] = q.get(j, 0.0)
        if self.state == 'holding' and not self.steps:
            if self._hold_failed(q, sense, self.step_data, 'dropped'):
                self.verification['dropped_at'] = round(t, 2)
        while self.steps:
            was_failed = self.state == 'failed'
            n_before = len(self.steps)
            done = self._run_step(self.steps[0], q, sense, obj_pose, tray_count)
            if self.state == 'failed' and not was_failed:
                break                                    # steps were replaced by the safe retreat
            if not done or len(self.steps) != n_before:
                break
            self.steps.pop(0)
            self.step_data = {'last_ok': t}
        if not self.steps:
            self._in_retreat = False
        return dict(self.cmd)

    def _run_step(self, step, q, sense, obj_pose, tray_count):
        kind, arg = step
        p, g, sd, t = self.p, self.geo, self.step_data, self.t
        if kind == 'state':
            self.state = arg
            return True
        if kind == 'fingers_to':
            self.cmd[FINGERS[0]] = self.cmd[FINGERS[1]] = float(arg)
            return True
        if kind == 'wait':
            sd.setdefault('t0', t)
            return t - sd['t0'] >= arg
        if kind == 'joint_stow':                 # fold straight in joint space (the path way was too slow or blocked)
            if 't0' not in sd:
                sd['t0'] = t
                self._joint_stow()
            if self._arm_converged(q):
                return True
            if t - sd['t0'] > p.move_margin:
                return self._fail('controller: arm_timeout (the arm could not be folded)') and False
            return False
        if kind == 'move':
            target = np.array(arg[:3], float)
            h1 = arg[3] if len(arg) > 3 and arg[3] is not None else radial_heading(g, target)
            cx, cy = g.turret_xyz[0], g.turret_xyz[1]
            if 't0' not in sd:
                # move along a path around the turret axis (turret angle, radius and height interpolated together):
                # a straight line from the folded pose to an object beside the robot passes over the turret axis,
                # where the arm cannot reach
                def cyl(v):
                    return math.atan2(v[1] - cy, v[0] - cx), math.hypot(v[0] - cx, v[1] - cy), float(v[2])
                a0, r0, z0 = cyl(self.tip)
                a1, r1, z1 = cyl(target)
                da = a1 - a0                     # no wrap-around: the turret never turns through the back
                sd['cyl'] = (a0, r0, z0, da, r1 - r0, z1 - z0)
                sd['len'] = max(math.sqrt((0.5 * (r0 + r1) * da) ** 2 + (r1 - r0) ** 2 + (z1 - z0) ** 2), 1e-6)
                sd['t0'], sd['s'] = t, 0.0
                sd['timeout'] = sd['len'] / p.speed + p.move_margin
                sd['h0'] = self.heading
                sd['dh'] = math.atan2(math.sin(h1 - self.heading), math.cos(h1 - self.heading))
            if self.state in ('lifting', 'holding') and self._hold_failed(q, sense, sd, 'object_slipped'):
                return False
            # a late tick (loaded machine) must not become a jump of the arm: that shakes a held object loose
            step_len = p.speed * min(max(1e-3, t - sd.get('t_prev', t - 0.05)), p.max_step)
            sd['t_prev'] = t
            sd['s'] = min(sd['len'], sd['s'] + step_len)
            prog = sd['s'] / sd['len']
            a0, r0, z0, da, dr, dz = sd['cyl']
            a, r = a0 + da * prog, r0 + dr * prog
            nxt = target if prog >= 1.0 else np.array([cx + r * math.cos(a), cy + r * math.sin(a), z0 + dz * prog])
            h = sd['h0'] + sd['dh'] * prog                     # turn the gripper smoothly along the way
            sol = ik(g, nxt, h)
            if sol is None:
                return self._fail('path_unreachable') and False
            self.tip, self.heading = nxt, h
            for j, v in zip(JOINTS, sol):
                self.cmd[j] = float(v)
            if prog >= 1.0 and self._arm_converged(q):
                return True
            if t - sd['t0'] > sd['timeout']:
                # Slow to reach a pose while working on an object (a loaded simulator, or the arm blocked by the object or the
                # wall): a retryable pickup failure, the arm folds and the mission goes on. Slow while folding up: first fold
                # straight in joint space; only if that fails too is it a controller fault (the Mission Manager: SAFE_STOP).
                if self._in_retreat or self.state in ('stowing', 'idle'):
                    self.steps, self.step_data = [('joint_stow', None)], {}
                    return False
                return self._fail('arm_timeout (joints did not reach the commanded pose)') and False
            return False
        if kind == 'close':
            # Ramp both fingers shut at close_speed until they BOTH touch the same object (not to a width estimated by
            # perception: a 4 cm width error used to stop the fingers short of the object), then squeeze a little
            # (friction) and let the contacts settle. `arg` is the floor of the ramp (fully closed on nothing).
            f0, f1 = FINGERS
            if 't0' not in sd:
                start = min(q.get(f0, g.finger_max), q.get(f1, g.finger_max))
                sd.update(t0=t, t_prev=t, ramp=start, contact_t=None, floor_t=None)
                self.cmd[f0] = self.cmd[f1] = float(start)
                return False
            dt = max(1e-3, t - sd['t_prev'])
            sd['t_prev'] = t
            L, R = self._contacts(sense)
            common = {m.split('::')[0] for m in L} & {m.split('::')[0] for m in R}
            if common:
                if sd['contact_t'] is None:
                    sd['contact_t'] = t
                    # may lie below the joint's lower limit: the force is gain x distance to the target, and clamped
                    # at 0 a narrow object was gripped weaker than a wide one (the 5 cm offcut crept out as it was lifted)
                    self.cmd[f0] = q.get(f0, 0.0) - p.squeeze_contact
                    self.cmd[f1] = q.get(f1, 0.0) - p.squeeze_contact
                return t - sd['contact_t'] >= p.contact_settle
            sd['ramp'] = max(float(arg), sd['ramp'] - p.close_speed * dt)
            self.cmd[f0] = self.cmd[f1] = float(sd['ramp'])
            if sd['ramp'] <= float(arg) + 1e-6:                 # fully closed: wait for the fingers to stop, then verify
                sd['floor_t'] = sd['floor_t'] if sd['floor_t'] is not None else t
                return t - sd['floor_t'] >= p.stall_time + 0.5
            return t - sd['t0'] >= p.close_timeout
        if kind == 'verify_grasp':
            L, R = self._contacts(sense, p.verify_hold)
            lm = {m.split('::')[0] for m in L}
            rm = {m.split('::')[0] for m in R}
            common = sorted(lm & rm)
            w = self.obj['grasp_width']
            gp = self.gap(q)
            closed_target = 2 * max(self.cmd[FINGERS[0]], 0.0)
            self.verification = dict(contacts_left=sorted(lm), contacts_right=sorted(rm), finger_gap=round(gp, 4),
                                     expected_width=round(w, 4), grasp_verified=False, lift_verified=False,
                                     verification_source='contact+joint')
            if not common:
                return self._fail('no_finger_contact' if not (lm or rm) else 'one_sided_contact') and False
            if gp <= closed_target + 0.004:
                return self._fail('closed_on_nothing') and False
            wmin = self.obj.get('min_width', w)
            # The fingers closed until they touched, so the gap is the object's REAL width: it may not exceed what
            # perception expects, but it may be narrower (perception over-estimates widths by a few cm).
            if not (max(0.012, wmin - p.gap_tol_verify_lo) <= gp <= w + p.gap_tol_hi):
                return self._fail(f'gap_mismatch ({gp:.3f} m, expected {wmin:.3f}-{w:.3f})') and False
            self.obj['held_gap'] = gp
            self.model = common[0]
            self.verification['grasp_verified'] = True
            self.verification['object_model'] = self.model
            if obj_pose is not None:
                pz = obj_pose(self.model)
                if pz is not None:
                    self.verification['object_z_at_grasp'] = round(pz[2], 4)
            return True
        if kind == 'verify_lift':
            ok, info = self._hold_check(q, sense)
            self.verification['hold_at_lift'] = info
            if not ok:
                if self._hold_failed(q, sense, sd, 'object_slipped'):
                    return False
                return False                                   # wait (up to hold_grace) for the check to recover
            if obj_pose is not None and 'object_z_at_grasp' in self.verification:
                pz = obj_pose(self.model)
                if pz is not None:
                    rise = pz[2] - self.verification['object_z_at_grasp']
                    self.verification['object_lift_m'] = round(rise, 4)
                    self.verification['verification_source'] = 'contact+joint+sim_pose'
                    if rise < p.min_rise:
                        return self._fail(f'object_not_lifted ({rise:.3f} m)') and False
            self.verification['lift_verified'] = True
            return True
        if kind == 'mark_tray':
            self.disposal['tray_before'] = tray_count
            return True
        if kind == 'verify_release':
            L, R = self._contacts(sense)
            touching = self.model is not None and any(m.split('::')[0] == self.model for m in L | R)
            if touching:
                sd.setdefault('t0', t)
                if t - sd['t0'] > 3.0:
                    self.disposal['reason'] = 'failed: object still in the gripper'
                    return self._fail('release_failed') and False
                return False
            sd.setdefault('free_since', t)
            if t - sd['free_since'] < p.contact_hold + 0.2:
                return False
            self.disposal['object_released'] = True
            self.verification['release_verified'] = True
            self.releases += 1
            return True
        if kind == 'verify_disposal':
            sd.setdefault('t0', t)
            if t - sd['t0'] < 1.0:                               # let the camera see the tray after the arm folds
                return False
            ev = []
            before = self.disposal.get('tray_before')
            if tray_count is not None and before is not None and tray_count - before >= 20:
                ev.append('camera_tray_points')
            sim_outside = False
            if obj_pose is not None and self.model is not None:
                pz = obj_pose(self.model)
                if pz is not None and self._in_tray(pz):
                    ev.append('sim_pose_in_tray')
                elif pz is not None:
                    sim_outside = True                       # the simulator says it is NOT in the tray: never verify
            self.disposal['evidence'] = ev
            self.disposal['tray_after'] = tray_count
            if not self.disposal['station_reached']:
                self.disposal['reason'] = 'failed: released away from the station'
            elif sim_outside:
                self.disposal['reason'] = 'failed: object landed outside the tray (simulated object pose)'
            elif not ev:
                self.disposal['reason'] = 'failed: no evidence the object is in the tray'
            else:
                self.disposal['disposal_verified'] = True
            self.model = None
            return True
        raise ValueError(kind)

    tray = None                                              # (x_min, x_max, y_min, y_max) world, set by the node

    def _in_tray(self, pz):
        if self.tray is None:
            return False
        x0, x1, y0, y1 = self.tray
        return x0 <= pz[0] <= x1 and y0 <= pz[1] <= y1 and pz[2] < 0.25      # it may rest on an earlier object

    def finger_q(self):
        return max(self.cmd[FINGERS[0]], 0.0)

    def status(self):
        q = [self.cmd[j] for j in JOINTS]
        from .arm_kinematics import crosses_scan_plane
        held = self.obj if self.state in ('lifting', 'holding', 'releasing') else None
        return dict(state=self.state, task_id=self.task_id, object_id=self.object_id, reason=self.reason,
                    verification=dict(self.verification),
                    arm_in_scan_plane=crosses_scan_plane(self.geo, q, self.finger_q(), held),
                    arm_folded=self.folded())
