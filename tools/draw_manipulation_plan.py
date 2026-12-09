#!/usr/bin/env python3
"""
Draw the pick plans for the bedroom suite as a top-down picture, cluster by cluster.

    python3 tools/draw_manipulation_plan.py docs/picking_and_opening.png

Needs Pillow and the source tree (it imports bb_sim from it). Not run in CI.
"""
import math
from pathlib import Path
import sys

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'bb_sim'))
from bb_sim import manipulation  # noqa: E402, I100
from bb_sim.home import box_corners  # noqa: E402, I100

SCALE = 140          # pixels per metre
MARGIN = 0.4         # m round the walls
COLOURS = {'pick': (34, 139, 34), 'too heavy': (230, 140, 0), 'no grasp': (200, 30, 30),
           'out of reach': (200, 30, 30), 'no base pose': (200, 30, 30)}
LATER = (0, 150, 160)
BLOCKED = (130, 60, 170)


def outcomes(scene, arm):
    """Each object's result once its cluster is cleared: (status, round, plan)."""
    out = {}
    for names in manipulation.clusters(scene).values():
        rounds, left = manipulation.clear_cluster(scene, arm, names)
        for number, picked in enumerate(rounds, start=1):
            for name, plan in picked:
                out[name] = ('pick', number, plan)
        for name, plan in left.items():
            out[name] = (plan['status'], None, plan)
    for obj in scene.objects:
        if obj['name'] not in out:
            plan = manipulation.plan_pick(scene, arm, obj)
            out[obj['name']] = (plan['status'], 1 if plan['status'] == 'pick' else None, plan)
    return out


def main(out):
    scene = manipulation.Scene.load()
    arm = manipulation.Arm()
    results = outcomes(scene, arm)
    walls = list(scene.home.walls)
    xs = [v for w in walls for v in (w[0], w[2])]
    ys = [v for w in walls for v in (w[1], w[3])]
    lo = (min(xs) - MARGIN, min(ys) - MARGIN)
    hi = (max(xs) + MARGIN + 3.2, max(ys) + MARGIN)
    size = (int((hi[0] - lo[0]) * SCALE), int((hi[1] - lo[1]) * SCALE))
    image = Image.new('RGB', size, 'white')
    draw = ImageDraw.Draw(image)
    try:
        font = ImageFont.truetype('DejaVuSans.ttf', 17)
        small = ImageFont.truetype('DejaVuSans.ttf', 14)
    except OSError:
        font = small = ImageFont.load_default()

    def px(point):
        return ((point[0] - lo[0]) * SCALE, (hi[1] - point[1]) * SCALE)

    for zone in scene.home.keepout:
        draw.polygon([px(p) for p in zone['polygon']], fill=(235, 235, 250))
    for box in scene.home.boxes:
        draw.polygon([px(p) for p in box_corners(box)], fill=(238, 222, 200),
                     outline=(170, 140, 110))
    for x1, y1, x2, y2 in walls:
        draw.line([px((x1, y1)), px((x2, y2))], fill=(40, 40, 40),
                  width=int(scene.home.wall_thickness * SCALE))

    # Objects, lowest first so stacks show their top, coloured by result. A line runs from
    # the arm's base to the grasp, and later rounds carry their number.
    for obj in sorted(scene.objects, key=lambda o: o['z']):
        status, number, plan = results[obj['name']]
        colour = colour_of(status, number)
        if status == 'pick':
            base = plan['base']
            shoulder = (base[0] + 0.21 * math.cos(base[2]), base[1] + 0.21 * math.sin(base[2]))
            draw.line([px(shoulder), px(plan['grasp']['position'])], fill=colour, width=2)
        draw.polygon([px(p) for p in scene.outline(obj)], fill=colour, outline='white')
        if number and number > 1:
            draw.text(px(obj['at']), str(number), fill='white', font=small, anchor='mm')

    x0 = size[0] - 3.1 * SCALE
    y = 20
    for text, colour in (('picked in the first round', COLOURS['pick']),
                         ('picked once a neighbour is gone (round)', LATER),
                         ('still blocked', BLOCKED),
                         ('reaches, too heavy', COLOURS['too heavy']),
                         ('no grasp, or out of reach', COLOURS['no grasp'])):
        draw.rectangle([x0, y + 3, x0 + 14, y + 17], fill=colour)
        draw.text((x0 + 22, y), text, fill='black', font=font)
        y += 26
    y += 14
    for cluster, names in list(manipulation.clusters(scene).items()) + [
            ('alone', [o['name'] for o in scene.objects if not o.get('cluster')])]:
        draw.text((x0, y), cluster, fill='black', font=font)
        y += 22
        for name in names:
            status, number, plan = results[name]
            label = f'  {name}: ' + (f'round {number}' if status == 'pick' else status)
            draw.text((x0, y), label, fill=colour_of(status, number), font=small)
            y += 18
        y += 6
    image.save(out)
    print(f'wrote {out}')


def colour_of(status, number):
    if status == 'pick':
        return COLOURS['pick'] if number == 1 else LATER
    if status == 'blocked':
        return BLOCKED
    return COLOURS.get(status, (200, 30, 30))


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else 'picking_and_opening.png')
