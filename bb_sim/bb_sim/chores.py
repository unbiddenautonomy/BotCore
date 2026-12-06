"""
Plan living-area chores in a simulated home, with the real arm model.

Three moves, besides the picks that manipulation.py plans:
    press    a wall switch: park, put the closed hand's tip on the rocker with the gripper
             pointing into the wall, push it in a few millimetres, back off;
    wipe     a spill with the held cloth, in overlapping rows: on a table the base parks
             and the arm strokes; on the floor, where the hand reaches only a narrow band,
             the arm holds the cloth down and the base makes each stroke by reversing;
    release  a held thing over an open bin or a sink: park, hold it over the opening and
             let go.
Each is checked with the arm clear of the chassis, the floor, the walls and the furniture.
This is a geometric plan for CI and for choosing poses: it knows no forces. OperateFixture
presses and the Wipe skill still answer UNSUPPORTED until their servers land.

    python3 -m bb_sim.chores              # every chore plan for the living room
    python3 -m bb_sim.chores --markdown   # the tables in docs/living_area_chores.md

Switch positions, spills and containers come from the items file (living_room_items.yaml),
so a measured room changes only that file.
"""
import argparse
import math

from bb_sim import manipulation as M
import numpy as np
import yaml

HOME = 'living_room.yaml'
ITEMS = 'living_room_items.yaml'

PRESS_TILT = math.radians(25.0)   # Gripper axis error accepted against the wall's normal.
PRE_PRESS = 0.05      # m out from the switch face where the tip starts and ends.
PRESS_DEPTH = 0.005   # m a rocker moves in.
WIPE_TILT = math.radians(20.0)    # Gripper axis error from straight down while wiping.
# The cloth is pinched at its middle and bunched under the jaws, which stay above the 4 to
# 5 cm the arm keeps off the floor pointing down.
CLOTH = 0.05          # m from the jaw tips down to the cloth's wiping face.
CLOTH_WIDTH = 0.10    # m one stroke wipes.
OVERLAP = 0.03        # m each row overlaps the last.
STROKE_STEP = 0.03    # m between checked points along a stroke.
HELD_DROP = 0.10      # m a held thing hangs below the jaw tips.
RANK_MIN_HEIGHT = 0.05  # m. Below this the quick reach table misses poses that do reach.
FLOOR_PITCH = 0.06    # m between floor rows: a whole number of the 1 cm sideways offsets.
_GEOMETRY = yaml.safe_load(M.ROBOT_YAML.read_text())['geometry']
WHEEL_TRACK = float(_GEOMETRY['wheel_track'])
WHEEL_CONTACT = (0.06, 0.04)   # m, along and across, where a wheel meets the floor.
WHEEL_GAP = 0.02      # m the wheels keep from a wet patch.
RELEASE_TILT = math.radians(20.0)


class Chores:
    """A scene with its switchboards, spills and containers."""

    def __init__(self, scene, items):
        self.scene = scene
        self.switches = [(board, switch) for board in items.get('switchboards', [])
                         for switch in board['switches']]
        self.spills = list(items.get('spills', []))
        self.containers = list(items.get('containers', []))

    @classmethod
    def load(cls, home=HOME, items=ITEMS):
        data = yaml.safe_load((M.HOMES / items).read_text())
        return cls(M.Scene(M.Home.load(M.HOMES / home), data), data)

    def surface_top(self, name):
        return 0.0 if name == 'floor' else float(self.scene.boxes[name]['z'][1])


def _ranked_poses(scene, point, facing, near=0.3, far=0.85):
    """Return parked poses that can work on a point, most square-on and nearest 0.45 m first."""
    poses = M._facing_poses(scene, point, near=near, far=far)

    def cost(pose):
        distance = math.hypot(point[0] - pose[0], point[1] - pose[1])
        turn = 0.0 if facing is None else abs(math.remainder(pose[2] - facing, 2 * math.pi))
        return turn + 2.0 * abs(distance - 0.45)
    return sorted(poses, key=cost)


HAND_LINKS = ('gripper_link', 'moving_jaw_so101_v1_link')


def _clear(scene, arm, pose, solved, ignore=(), support=None, hand_ignores=()):
    """Name what the arm meets, if anything; the hand alone may touch hand_ignores."""
    points = {link: M.to_map(pose, p) for link, p in arm.points(*solved).items()}
    if hand_ignores:
        hand = {link: p for link, p in points.items() if link in HAND_LINKS}
        rest = {link: p for link, p in points.items() if link not in HAND_LINKS}
        return (scene.arm_hits(rest, ignore=ignore, support=support)
                or scene.arm_hits(hand, ignore=set(ignore) | set(hand_ignores),
                                  support=support))
    return scene.arm_hits(points, ignore=ignore, support=support)


def _wall_behind(scene, point, normal):
    """Name the wall a switch is on: the nearest one behind its face."""
    behind = np.asarray(point[:2]) - np.asarray(normal[:2]) * 0.1
    best, name = math.inf, None
    for i, (x1, y1, x2, y2) in enumerate(scene.home.walls):
        gap = M._point_segments(behind[None], np.array([[x1, y1]]), np.array([[x2, y2]]))[0, 0]
        if gap < best:
            best, name = gap, f'wall_{i}'
    return name


# ---------------------------------------------------------------------------------------
# Pressing a switch


def plan_press(chores, arm, board, switch, tries=40):
    """
    Plan a switch press: {'status', 'reason', 'base', 'lift', 'q'}.

    The tip goes from PRE_PRESS out to PRESS_DEPTH in along the wall's normal with the
    carriage still. When nothing reaches, the reason gives the highest switch the hand
    could press at that spot.
    """
    scene = chores.scene
    point = np.array(switch['at'], dtype=float)
    normal = np.array([*board['normal'], 0.0], dtype=float)
    normal /= np.linalg.norm(normal)
    axis = -normal
    facing = math.atan2(axis[1], axis[0])
    wall = _wall_behind(scene, point, normal)
    why = ''
    for pose in _ranked_poses(scene, point, facing)[:tries * 4]:
        target, local_axis = M.to_base(pose, point), M.dir_to_base(pose, axis)
        if not arm.reachable(target, local_axis, PRESS_TILT):
            continue
        solved = arm.solve(target, local_axis, PRESS_TILT, seeds=3)
        if solved is None:
            continue
        lift = solved[1]
        stages = [solved]
        for offset in (PRE_PRESS, -PRESS_DEPTH):
            more = arm.solve(M.to_base(pose, point + normal * offset), local_axis,
                             PRESS_TILT, lifts=lift, seeds=2)
            if more is None:
                break
            stages.append(more)
        if len(stages) < 3:
            why = why or 'the push or the back-off is out of reach'
            continue
        # Out at the start the arm touches nothing; on the switch the hand touches its wall.
        hit = _clear(scene, arm, pose, stages[1]) or next(
            (h for h in (_clear(scene, arm, pose, s, hand_ignores=(wall,))
                         for s in (stages[0], stages[2])) if h), None)
        if hit:
            why = why or f'arm meets {hit}'
            continue
        q, lift = solved
        return {'status': 'press', 'reason': '', 'base': tuple(float(v) for v in pose),
                'lift': round(float(lift), 3), 'q': [round(float(v), 3) for v in q],
                'height': float(point[2])}
    ceiling = press_ceiling(chores, arm, board, switch)
    reason = why or 'no arm pose reaches it'
    if ceiling is not None and ceiling < point[2]:
        reason = f'{point[2]:.2f} m up; the hand presses up to {ceiling:.2f} m here'
    elif ceiling is None:
        reason = 'nowhere to park in front of it'
    return {'status': 'out of reach', 'reason': reason, 'height': float(point[2])}


def press_ceiling(chores, arm, board, switch, low=0.3, high=2.0, step=0.01):
    """Return the highest height a switch at this spot on the wall could be pressed, or None."""
    normal = np.array([*board['normal'], 0.0], dtype=float)
    normal /= np.linalg.norm(normal)
    axis = -normal
    facing = math.atan2(axis[1], axis[0])
    base_point = np.array(switch['at'], dtype=float)
    poses = _ranked_poses(chores.scene, base_point, facing)[:60]
    if not poses:
        return None
    best = None
    for z in np.arange(low, high + 1e-9, step):
        point = np.array([base_point[0], base_point[1], z])
        if any(arm.reachable(M.to_base(p, point), M.dir_to_base(p, axis), PRESS_TILT)
               for p in poses):
            best = round(float(z), 2)
    return best


# ---------------------------------------------------------------------------------------
# Wiping a spill


def wipe_path(chores, spill):
    """Return the cloth's points (N, 3) in the map: rows across the patch, back and forth."""
    length, width = (float(v) for v in spill['size'])
    yaw = float(spill.get('yaw', 0.0))
    z = chores.surface_top(spill['surface']) + CLOTH
    pitch = CLOTH_WIDTH - OVERLAP
    rows = max(1, math.ceil((width - CLOTH_WIDTH) / pitch) + 1)
    vs = np.linspace(-(width - CLOTH_WIDTH) / 2, (width - CLOTH_WIDTH) / 2, rows) \
        if rows > 1 else [0.0]
    us = np.linspace(-length / 2, length / 2, max(2, math.ceil(length / STROKE_STEP) + 1))
    c, s = math.cos(yaw), math.sin(yaw)
    points = []
    for i, v in enumerate(vs):
        for u in (us if i % 2 == 0 else us[::-1]):
            points.append((spill['at'][0] + c * u - s * v, spill['at'][1] + s * u + c * v, z))
    return np.array(points)


def plan_wipe(chores, arm, spill, tries=6, max_stands=6):
    """
    Plan a wipe: {'status', 'reason', 'stands', 'covered'}.

    Each stand parks once and keeps the carriage still while the cloth strokes every path
    point it reaches with the arm clear; the next stand takes the points left. On the floor
    the hand reaches only a narrow band ahead of the base, so a patch takes a few stands.
    covered is the share of the path's points wiped. status is wipe when it is all of them
    within max_stands, partly when half or more.
    """
    scene = chores.scene
    path = wipe_path(chores, spill)
    support = None if spill['surface'] == 'floor' else spill['surface']
    down = np.array([0.0, 0.0, -1.0])
    lifts = np.arange(0.0, arm.travel + 1e-9, 0.025)
    centre = (spill['at'][0], spill['at'][1], path[0, 2])
    # The quick reach table is coarse near the floor: rank on points a little higher, and
    # let the exact solves decide.
    ranking = path.copy()
    ranking[:, 2] = np.maximum(ranking[:, 2], RANK_MIN_HEIGHT)
    poses = _ranked_poses(scene, centre, None)
    remaining = list(range(len(path)))
    stands = []
    while remaining and len(stands) < max_stands:
        ranked = []
        for pose in poses:
            ok = arm.quick_lifts(np.array([M.to_base(pose, ranking[i]) for i in remaining]),
                                 np.tile(M.dir_to_base(pose, down), (len(remaining), 1)),
                                 WIPE_TILT, lifts)
            counts = ok.sum(axis=1)
            best = int(np.argmax(counts))
            if counts[best]:
                ranked.append((int(counts[best]), -float(lifts[best]), pose, float(lifts[best])))
        ranked.sort(key=lambda item: item[:2], reverse=True)
        chosen = None
        for _, _, pose, lift in ranked[:tries]:
            done, used = _wipe_stand(scene, arm, pose, lift, path, remaining, support)
            if done and (chosen is None or len(done) > len(chosen[0])):
                chosen = (done, pose, used)
                if len(done) == len(remaining):
                    break
        if chosen is None:
            break
        done, pose, used = chosen
        stands.append({'base': tuple(float(v) for v in pose), 'lift': round(float(used), 3),
                       'points': len(done)})
        remaining = [i for i in remaining if i not in done]
    covered = round(1.0 - len(remaining) / len(path), 3)
    if not stands:
        return {'status': 'out of reach', 'reason': 'no parked pose reaches the patch',
                'stands': [], 'covered': 0.0}
    status = 'wipe' if not remaining else 'partly' if covered >= 0.5 else 'out of reach'
    reason = '' if status == 'wipe' else f'{len(stands)} stands reach {covered:.0%} of it'
    return {'status': status, 'reason': reason, 'stands': stands, 'covered': covered,
            'base': stands[0]['base'], 'lift': stands[0]['lift']}


def plan_floor_wipe(chores, arm, spill, headings=16):
    """
    Plan a floor wipe made by driving: {'status', 'reason', 'lines', 'covered'}.

    Pointing down, the hand reaches the floor only in a narrow band ahead of the base, so on
    the floor the arm holds the cloth still and the base makes each stroke by driving
    slowly forward, the cloth leading. Each line is one straight drive, through the patch
    so that the wheels run either side of it and never touch the wet floor; between passes
    on the same line the base backs up and the arm shifts the cloth sideways. The footprint
    is checked clear of the furniture all along each line, the wheels clear of the patch,
    and the arm clear at both ends.
    """
    scene = chores.scene
    offsets = floor_offsets(arm)
    if not offsets:
        return {'status': 'out of reach', 'reason': 'the cloth cannot reach the floor',
                'lines': [], 'covered': 0.0}
    corners = M.footprint((spill['at'][0], spill['at'][1], float(spill.get('yaw', 0.0))),
                          float(spill['size'][0]), float(spill['size'][1]))
    pitch = FLOOR_PITCH
    best, why = None, 'no straight drive clear of the furniture'
    for heading in np.arange(headings) * 2 * math.pi / headings:
        u_dir = np.array([math.cos(heading), math.sin(heading)])
        v_dir = np.array([-u_dir[1], u_dir[0]])
        us = [float(np.dot(c, u_dir)) for c in corners]
        vs = [float(np.dot(c, v_dir)) for c in corners]
        span = max(vs) - min(vs)
        count = max(1, math.ceil((span - CLOTH_WIDTH) / pitch) + 1)
        middle = (min(vs) + max(vs)) / 2
        rows = [middle + (k - (count - 1) / 2) * pitch for k in range(count)]
        lines = _drive_lines(scene, arm, offsets, heading, u_dir, v_dir, rows,
                             min(us) - STROKE_STEP, max(us) + STROKE_STEP, corners)
        if lines is None:
            continue
        cost = (len(lines), sum(len(line['passes']) for line in lines),
                sum(line['drive'] for line in lines))
        if best is None or cost < best[0]:
            best = (cost, lines)
    if best is None:
        return {'status': 'out of reach', 'reason': why, 'lines': [], 'covered': 0.0}
    lines = best[1]
    return {'status': 'wipe', 'reason': '', 'mode': 'drive', 'lines': lines, 'covered': 1.0,
            'base': lines[0]['start'], 'lift': lines[0]['passes'][0]['lift']}


_FLOOR_OFFSETS = {}


def floor_offsets(arm):
    """Return the cloth points on the floor the arm holds, sideways offset first: dicts."""
    key = id(arm)
    if key not in _FLOOR_OFFSETS:
        down = np.array([0.0, 0.0, -1.0])
        found = []
        for side in np.arange(-0.15, 0.15 + 1e-9, 0.01):
            for ahead in np.arange(0.36, 0.50 + 1e-9, 0.02):
                solved = arm.solve(np.array([ahead, side, CLOTH]), down, WIPE_TILT, seeds=2)
                if solved is not None:
                    found.append({'ahead': round(float(ahead), 3), 'side': round(float(side), 3),
                                  'lift': round(float(solved[1]), 3), 'q': solved[0]})
                    break
        _FLOOR_OFFSETS[key] = found
    return _FLOOR_OFFSETS[key]


def _drive_lines(scene, arm, offsets, heading, u_dir, v_dir, rows, u_near, u_far, patch):
    """Group rows into straight drives the base can make; None when one row has no clear drive."""
    lines, left = [], list(rows)
    while left:
        row = left[0]
        options = []
        for offset in offsets:
            line_v = row - offset['side']           # where the base centre runs
            passes = [o for r in left for o in offsets
                      if abs((line_v + o['side']) - r) < 0.004]
            start = _base_at(u_near, line_v, offset, heading, u_dir, v_dir)
            end = _base_at(u_far, line_v, offset, heading, u_dir, v_dir)
            if _line_clear(scene, arm, start, end, passes, patch):
                options.append((len(passes), offset['side'] == 0.0, line_v, start, end, passes))
        if not options:
            return None
        options.sort(key=lambda item: item[:2], reverse=True)
        _, _, line_v, start, end, passes = options[0]
        done = [r for r in left if any(abs((line_v + o['side']) - r) < 0.004 for o in passes)]
        lines.append({'start': start, 'end': end,
                      'drive': round(float(np.hypot(end[0] - start[0], end[1] - start[1])), 3),
                      'passes': [{'side': o['side'], 'ahead': o['ahead'], 'lift': o['lift']}
                                 for o in passes]})
        left = [r for r in left if r not in done]
    return lines


def _base_at(u, line_v, offset, heading, u_dir, v_dir):
    """Return the base pose that puts the cloth (held at offset) on floor point (u, row)."""
    cloth = u * u_dir + (line_v + offset['side']) * v_dir
    base = cloth - offset['ahead'] * u_dir - offset['side'] * v_dir
    return (round(float(base[0]), 3), round(float(base[1]), 3), float(heading))


def wheels(pose):
    """Return the two wheels' contact patches on the floor, as outlines."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    half = WHEEL_TRACK / 2
    return [M.footprint((pose[0] - s * side, pose[1] + c * side, pose[2]), WHEEL_CONTACT[0],
                        WHEEL_CONTACT[1]) for side in (half, -half)]


def _line_clear(scene, arm, start, end, passes, patch):
    length = math.hypot(end[0] - start[0], end[1] - start[1])
    for t in np.linspace(0.0, 1.0, max(2, int(length / 0.05) + 1)):
        pose = (start[0] + t * (end[0] - start[0]), start[1] + t * (end[1] - start[1]), start[2])
        if not scene.base_clear(pose)[0]:
            return False
        if any(M.polygon_gap(wheel, patch) < WHEEL_GAP for wheel in wheels(pose)):
            return False
    for offset in passes:
        for pose in (start, end):
            if _clear(scene, arm, pose, (offset['q'], offset['lift'])):
                return False
    return True


def _wipe_stand(scene, arm, pose, lift, path, indices, support):
    """Return (path indices the cloth reaches from this stand, carriage height)."""
    local_axis = M.dir_to_base(pose, np.array([0.0, 0.0, -1.0]))
    near = np.arange(max(0.0, lift - 0.075), min(arm.travel, lift + 0.075) + 1e-9, 0.025)
    used = None
    for i in indices:
        solved = arm.solve(M.to_base(pose, path[i]), local_axis, WIPE_TILT, lifts=near, seeds=3)
        if solved is not None:
            used = solved[1]
            break
    if used is None:
        return set(), lift
    done = set()
    for i in indices:
        solved = arm.solve(M.to_base(pose, path[i]), local_axis, WIPE_TILT, lifts=used, seeds=2)
        if solved is not None and _clear(scene, arm, pose, solved, support=support) is None:
            done.add(i)
    return done, used


# ---------------------------------------------------------------------------------------
# Letting go over a bin or a sink


def plan_release(chores, arm, container, tries=40):
    """Plan letting go of a held thing over a container: {'status', 'reason', 'base', 'lift'}."""
    scene = chores.scene
    box = scene.boxes[container['box']]
    x, y = container.get('release_at') or container.get('at') or box['centre']
    top = float(box['z'][1])
    point = np.array([x, y, top + float(container['release_above']) + HELD_DROP])
    down = np.array([0.0, 0.0, -1.0])
    why = ''
    for pose in _ranked_poses(scene, point, None)[:tries * 4]:
        target, local_axis = M.to_base(pose, point), M.dir_to_base(pose, down)
        if not arm.reachable(target, local_axis, RELEASE_TILT):
            continue
        solved = arm.solve(target, local_axis, RELEASE_TILT, seeds=3)
        if solved is None:
            continue
        hit = _clear(scene, arm, pose, solved)
        if hit:
            why = why or f'arm meets {hit}'
            continue
        q, lift = solved
        return {'status': 'release', 'reason': '', 'base': tuple(float(v) for v in pose),
                'lift': round(float(lift), 3), 'q': [round(float(v), 3) for v in q],
                'height': round(float(point[2]), 3)}
    return {'status': 'out of reach', 'reason': why or 'no arm pose reaches over it'}


# ---------------------------------------------------------------------------------------
# Report


def plan_all(chores=None, arm=None):
    chores = chores or Chores.load()
    arm = arm or M.Arm()
    picks = {obj['name']: M.plan_pick(chores.scene, arm, obj) for obj in chores.scene.objects}
    presses = {switch['name']: plan_press(chores, arm, board, switch)
               for board, switch in chores.switches}
    wipes = {spill['name']: (plan_floor_wipe(chores, arm, spill) if spill['surface'] == 'floor'
                             else plan_wipe(chores, arm, spill)) for spill in chores.spills}
    releases = {c['name']: plan_release(chores, arm, c) for c in chores.containers}
    ceilings = {board['name']: press_ceiling(chores, arm, board, board['switches'][0])
                for board in {b['name']: b for b, _ in chores.switches}.values()}
    return chores, picks, presses, wipes, releases, ceilings


def markdown(chores, picks, presses, wipes, releases, ceilings):
    lines = ['## Picks', '', '| Object | Mass | Outcome | Base | Carriage |',
             '|---|---|---|---|---|']
    for obj in chores.scene.objects:
        plan = picks[obj['name']]
        outcome = plan['status'] + (f': {plan["reason"]}' if plan.get('reason') else '')
        lift = '' if plan.get('lift') is None else f'{plan["lift"]:.2f} m'
        lines.append(f'| {obj["name"]} | {obj["mass"]:.2f} kg | {outcome} | '
                     f'{M._pose_text(plan.get("base"))} | {lift} |')
    lines += ['', '## Switches', '',
              '| Board | Switch | Runs | Height | Outcome | Base | Carriage |',
              '|---|---|---|---|---|---|---|']
    for board, switch in chores.switches:
        plan = presses[switch['name']]
        outcome = plan['status'] + (f': {plan["reason"]}' if plan.get('reason') else '')
        lift = '' if plan.get('lift') is None else f'{plan["lift"]:.2f} m'
        lines.append(f'| {board["name"]} | {switch["name"]} | {switch["controls"]} | '
                     f'{switch["at"][2]:.2f} m | {outcome} | {M._pose_text(plan.get("base"))} '
                     f'| {lift} |')
    lines += ['', 'Highest switch the hand presses at each board: ' + ', '.join(
        f'{name} {value:.2f} m' if value is not None else f'{name}: nowhere to park'
        for name, value in ceilings.items()) + '.']
    lines += ['', '## Spills', '', '| Spill | On | Size | Outcome | How |',
              '|---|---|---|---|---|']
    for spill in chores.spills:
        plan = wipes[spill['name']]
        outcome = plan['status'] + (f': {plan["reason"]}' if plan.get('reason') else '')
        if plan.get('mode') == 'drive':
            stands = '; '.join(
                f'reverse {line["drive"]:.2f} m from {M._pose_text(line["start"])}, '
                f'{len(line["passes"])} passes at {line["passes"][0]["lift"]:.2f} m'
                for line in plan['lines'])
        else:
            stands = '; '.join(f'park at {M._pose_text(st["base"])}, carriage '
                               f'{st["lift"]:.2f} m' for st in plan.get('stands', []))
        lines.append(f'| {spill["name"]} | {spill["surface"]} | '
                     f'{spill["size"][0] * 100:.0f} x {spill["size"][1] * 100:.0f} cm | '
                     f'{outcome} | {stands} |')
    lines += ['', '## Containers', '', '| Container | Outcome | Hand at | Base | Carriage |',
              '|---|---|---|---|---|']
    for container in chores.containers:
        plan = releases[container['name']]
        outcome = plan['status'] + (f': {plan["reason"]}' if plan.get('reason') else '')
        height = '' if plan.get('height') is None else f'{plan["height"]:.2f} m'
        lift = '' if plan.get('lift') is None else f'{plan["lift"]:.2f} m'
        lines.append(f'| {container["name"]} | {outcome} | {height} | '
                     f'{M._pose_text(plan.get("base"))} | {lift} |')
    return '\n'.join(lines) + '\n'


def main():
    parser = argparse.ArgumentParser(description='Plan living-area chores.')
    parser.add_argument('--markdown', action='store_true', help='print the docs tables')
    args = parser.parse_args()
    result = plan_all()
    if args.markdown:
        print(markdown(*result), end='')
        return
    chores, picks, presses, wipes, releases, ceilings = result
    for title, plans in (('picks', picks), ('presses', presses), ('wipes', wipes),
                         ('releases', releases)):
        print(f'# {title}')
        for name, plan in plans.items():
            print(f'{name}: {plan["status"]} {plan.get("reason", "")} '
                  f'{M._pose_text(plan.get("base"))} lift={plan.get("lift")} '
                  f'covered={plan.get("covered", "")}')
    print('# ceilings', ceilings)


if __name__ == '__main__':
    main()
