#!/usr/bin/env python3
"""
Draw the pick and opening plans for the bedroom suite as a top-down picture.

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
from bb_sim.home import box_corners, footprint  # noqa: E402, I100

SCALE = 140          # pixels per metre
MARGIN = 0.4         # m round the walls
COLOURS = {'pick': (34, 139, 34), 'too heavy': (230, 140, 0), 'no grasp': (200, 30, 30),
           'out of reach': (200, 30, 30), 'no base pose': (200, 30, 30)}
STAGE = (40, 90, 200)


def main(out):
    scene, picks, opens = manipulation.plan_all()
    walls = [w for w in scene.home.walls]
    xs = [v for w in walls for v in (w[0], w[2])]
    ys = [v for w in walls for v in (w[1], w[3])]
    lo = (min(xs) - MARGIN, min(ys) - MARGIN)
    hi = (max(xs) + MARGIN + 2.6, max(ys) + MARGIN)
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

    # Openings: the leaf at each stage end, and each stage's base outline, numbered.
    for fixture in scene.fixtures:
        plan = opens[fixture['name']]
        motion = manipulation.MOTIONS[fixture['kind']](fixture)
        for value in [0.0] + [stage['to'] for stage in plan['stages']]:
            for part in motion.parts(value):
                draw.line([px(part[0]), px(part[1])], fill=STAGE, width=3)
        for i, stage in enumerate(plan['stages']):
            corners = footprint(stage['base'], scene.length, scene.width)
            draw.polygon([px(c) for c in corners], outline=STAGE)
            centre = px(stage['base'][:2])
            draw.text(centre, str(i + 1), fill=STAGE, font=small, anchor='mm')
        if fixture['kind'] == 'sliding':
            start, end = motion.handle(0.0)[0], motion.handle(motion.end)[0]
            draw.line([px(start), px(end)], fill=STAGE, width=5)
        label = motion.handle(0.0)[0]
        draw.text(px(label), fixture['name'], fill=(20, 40, 120), font=small)

    # Objects, coloured by result, with a line from the base that picks them.
    for obj in scene.objects:
        plan = picks[obj['name']]
        colour = COLOURS.get(plan['status'], (200, 30, 30))
        if 'base' in plan:
            base = plan['base']
            arm = (base[0] + 0.21 * math.cos(base[2]), base[1] + 0.21 * math.sin(base[2]))
            draw.line([px(arm), px(plan['grasp']['position'])], fill=colour, width=2)
            draw.ellipse([px((base[0] - 0.03, base[1] + 0.03)),
                          px((base[0] + 0.03, base[1] - 0.03))], fill=colour)
        draw.polygon([px(p) for p in scene.outline(obj)], fill=colour)

    # Legend and the list of objects.
    x0 = size[0] - 2.5 * SCALE
    y = 20
    for text, colour in (('picked', COLOURS['pick']), ('reaches, too heavy', COLOURS['too heavy']),
                         ('no grasp (flat or wide)', COLOURS['no grasp']),
                         ('door, drawer: leaf at each stage end,', STAGE),
                         ('  base outline numbered by stage', STAGE)):
        draw.rectangle([x0, y + 3, x0 + 14, y + 17], fill=colour)
        draw.text((x0 + 22, y), text, fill='black', font=font)
        y += 26
    y += 14
    for obj in scene.objects:
        plan = picks[obj['name']]
        colour = COLOURS.get(plan['status'], (200, 30, 30))
        draw.text((x0, y), f'{obj["name"]} ({obj["surface"]})', fill=colour, font=small)
        y += 20
    image.save(out)
    print(f'wrote {out}')


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else 'picking_and_opening.png')
