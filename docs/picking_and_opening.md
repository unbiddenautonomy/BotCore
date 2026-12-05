# Picking and opening in the bedroom suite

This plans, on the real arm model, how Bhidu would pick 25 typical household things and open the 10 doors, drawers and the sliding door in the simulated copy of the bedroom suite (`bb_sim/homes/bedroom_suite.yaml`). It is geometry only: where the base parks, how high the carriage goes, the grasp, and arm joints that reach it with every arm part clear of the chassis, the floor, the walls and the furniture. It knows no forces.

- Objects and fixtures: `bb_sim/homes/bedroom_suite_items.yaml`. The room file is unchanged.
- Planner: `bb_sim/bb_sim/manipulation.py`. `python3 -m bb_sim.manipulation --markdown` prints the tables below, and `--yaml plans.yaml` writes every plan with its joint values.
- Grasp rule: `bb_perception/bb_perception/grasp_rule.py`, the narrowest-side rule from the perception part of the module plan, with no camera and no ROS.
- CI: `bb_sim/test/test_bedroom_items.py` checks that every object rests on its surface, and that each pick and opening comes out as the items file expects. `bb_perception/test/test_grasp_rule.py` checks the rule.
- Picture: `tools/draw_manipulation_plan.py` draws `picking_and_opening.png` (below).

![Plan](picking_and_opening.png)

## What it found

- **18 of 25 objects can be picked.** 3 more are in reach but heavier than the 0.25 kg payload placeholder: a full copper bottle, a full steel bottle and the bucket. 4 have no grasp: a phone and a medicine strip lying flat (under 1.5 cm high, so the jaws would scrape the surface; slide them to an edge first, or ask), a stack of bedsheets and a round steel dabba (wider than the 9 cm jaws).
- **The TV bench is near the top of the carriage.** Picking from its 0.85 m top needs the carriage at 0.58 to 0.64 m of its 0.75 m travel. The top of the fridge (1.17 m) only works with a level grasp from the side, at 0.61 m. Nothing higher is reachable.
- **Floor picks work ahead of the base**, as `arm_reach.md` found: chappals by the strap, the mug by its rim and a shirt by a fold, with the carriage at the bottom.
- **Every door needs re-grasps.** With the base still, the hand opens a pull door only 25 to 40° before the leaf would come within 3 cm of the base or the hand runs out of reach. The planner then parks again and carries on, pulling the handle or pushing the leaf with the closed hand. The bedroom door takes 4 stages, the fridge and the wardrobe doors 3, the bathroom door 6 (it opens away from the robot and the last stage is inside the bathroom), and the glass door to the dressing area reaches 85° of 90°. Drawers come out in one or two stages, and the sliding door in three.

## Objects

| Object | On | Result | Base (x, y, heading) | Grasp | Carriage | Note |
|---|---|---|---|---|---|---|
| steel_tumbler | bedside_table | pick | (1.52, 10.20, 180°) | top, 8.5 cm open, tool at 0.54 m | 0.27 m |  |
| copper_bottle | bedside_table | too heavy | (1.51, 10.14, 180°) | side, 9.0 cm open, tool at 0.58 m | 0.10 m | too heavy: 1.00 kg over the 0.25 kg payload |
| spectacles_case | bedside_table | pick | (1.51, 10.12, 180°) | top, 7.0 cm open, tool at 0.49 m | 0.26 m |  |
| medicine_strip | bedside_table | no grasp |  |  |  | too flat to pinch (0.6 cm): slide it to an edge first |
| steel_water_bottle | bench | too heavy | (1.44, 6.00, 180°) | side, 8.0 cm open, tool at 0.55 m | 0.00 m | too heavy: 0.75 kg over the 0.25 kg payload |
| folded_dupatta | bench | pick | (1.43, 6.60, 180°) | edge, 2.0 cm open, tool at 0.47 m | 0.20 m |  |
| steel_thali | bench | pick | (1.43, 7.25, 180°) | rim, 2.0 cm open, tool at 0.47 m | 0.20 m |  |
| bedsheet_stack | bench | no grasp |  |  |  | narrowest side 35 cm is wider than the jaws; 35 cm wide from the arm's side |
| phone | bed | no grasp |  |  |  | too flat to pinch (0.9 cm): slide it to an edge first |
| hand_towel | bed | pick | (3.16, 8.40, 180°) | edge, 2.0 cm open, tool at 0.64 m | 0.36 m |  |
| tv_remote | tv_unit_front | pick | (3.88, 8.30, 0°) | top, 5.5 cm open, tool at 0.86 m | 0.58 m |  |
| ac_remote | tv_unit_front | pick | (3.88, 8.65, 0°) | top, 6.0 cm open, tool at 0.86 m | 0.59 m |  |
| parle_g_packet | tv_unit_front | pick | (3.88, 7.90, 0°) | top, 6.0 cm open, tool at 0.86 m | 0.59 m |  |
| house_keys | tv_unit_front | pick | (3.88, 9.70, 0°) | top, 5.0 cm open, tool at 0.86 m | 0.59 m |  |
| brass_diya | tv_unit_front | pick | (3.88, 10.00, 0°) | top, 9.0 cm open, tool at 0.87 m | 0.64 m |  |
| agarbatti_stand | tv_unit_front | pick | (3.88, 10.20, 0°) | top, 4.0 cm open, tool at 0.86 m | 0.59 m |  |
| steel_dabba | fridge | no grasp |  |  |  | narrowest side 12 cm is wider than the jaws; 12 cm wide from the arm's side |
| masala_tin | fridge | pick | (5.28, 4.48, -90°) | side, 6.5 cm open, tool at 1.20 m | 0.61 m |  |
| toothpaste | vanity | pick | (3.37, 1.54, -90°) | top, 5.0 cm open, tool at 0.79 m | 0.58 m |  |
| soap_in_dish | vanity | pick | (1.85, 1.00, 0°) | rim, 2.0 cm open, tool at 0.79 m | 0.51 m |  |
| chappal_left | floor | pick | (2.00, 10.45, 0°) | handle, 2.0 cm open, tool at 0.03 m | 0.00 m |  |
| chappal_right | floor | pick | (2.00, 10.62, 0°) | handle, 2.0 cm open, tool at 0.03 m | 0.00 m |  |
| plastic_bucket | floor | too heavy | (4.48, 3.70, 0°) | handle, 2.0 cm open, tool at 0.38 m | 0.11 m | too heavy: 0.60 kg over the 0.25 kg payload |
| plastic_mug | floor | pick | (4.59, 4.15, 0°) | rim, 2.0 cm open, tool at 0.10 m | 0.03 m |  |
| dirty_shirt | floor | pick | (2.22, 6.43, 90°) | edge, 2.0 cm open, tool at 0.01 m | 0.00 m |  |

Grasp kinds: **top** comes straight down with the jaws across the narrowest side; **side** comes level along the line from the shoulder; **rim**, **edge** and **handle** pinch a dish's rim, a fold of cloth or a strap at the near side (a hint in the items file). Carriage is the lift joint position, 0 at the bottom. Heading 0° is east (+x), 90° north.

## Doors, drawers and the sliding door

| Fixture | Result | Stages: what the hand does, from where (x, y, heading), carriage | Note |
|---|---|---|---|
| bedroom_door | open | 1. handle 0° to 25° from (4.04, 7.11, 22°), 0.54 m<br>2. handle 25° to 50° from (3.87, 6.79, 45°), 0.54 m<br>3. handle 50° to 75° from (3.77, 6.49, 44°), 0.49 m<br>4. handle 75° to 90° from (3.79, 6.26, 55°), 0.36 m |  |
| fridge_door | open | 1. handle 0° to 35° from (5.50, 4.80, -116°), 0.33 m<br>2. handle 35° to 70° from (5.86, 4.95, -125°), 0.38 m<br>3. handle 70° to 100° from (6.21, 4.59, 155°), 0.27 m |  |
| wardrobe_door_3 | open | 1. handle 0° to 35° from (5.33, 2.17, -90°), 0.66 m<br>2. handle 35° to 70° from (4.91, 2.05, -30°), 0.45 m<br>3. handle 70° to 95° from (4.59, 1.97, -5°), 0.43 m |  |
| wardrobe_door_4 | open | 1. handle 0° to 40° from (5.95, 2.02, -140°), 0.51 m<br>2. handle 40° to 75° from (6.32, 2.16, -134°), 0.67 m<br>3. handle 75° to 95° from (6.50, 1.90, 177°), 0.41 m |  |
| tall_cabinet_door | open | 1. handle 0° to 40° from (1.74, 10.71, -154°), 0.43 m<br>2. handle 40° to 60° from (1.87, 10.79, 175°), 0.31 m<br>3. push 60° to 80° from (1.59, 10.24, 122°), 0.35 m<br>4. push 80° to 95° from (1.51, 10.46, 86°), 0.31 m |  |
| bathroom_door | open | 1. handle 0° to 10° from (4.08, 1.82, -105°), 0.40 m<br>2. push middle 10° to 30° from (4.13, 1.82, -158°), 0.43 m<br>3. push middle 30° to 45° from (3.98, 1.85, -143°), 0.42 m<br>4. push middle 45° to 55° from (3.80, 1.84, -139°), 0.41 m<br>5. push middle 55° to 70° from (3.75, 1.75, -177°), 0.40 m<br>6. handle 70° to 90° from (3.12, 1.60, 86°), 0.40 m |  |
| glass_door_dressing | partly open, 85° of 90° | 1. handle 0° to 35° from (4.42, 4.04, -116°), 0.48 m<br>2. handle 35° to 65° from (4.63, 4.28, -95°), 0.51 m<br>3. push 65° to 85° from (4.11, 3.89, 4°), 0.38 m |  |
| bedside_drawer | open | 1. handle 0 cm to 30 cm from (1.86, 10.09, 178°), 0.00 m |  |
| tv_unit_drawer | open | 1. handle 0 cm to 28 cm from (3.56, 9.57, 2°), 0.00 m<br>2. handle 28 cm to 35 cm from (3.29, 9.35, 37°), 0.00 m |  |
| alcove_sliding_door | open | 1. handle 0 cm to 40 cm from (6.72, 4.80, 39°), 0.65 m<br>2. handle 40 cm to 80 cm from (6.32, 4.80, 39°), 0.65 m<br>3. handle 80 cm to 100 cm from (6.37, 4.88, 126°), 0.38 m |  |

Angles are from closed. **handle** grips the handle and pulls or pushes it; **push** and **push middle** press the leaf with the closed hand near its free edge or 60% of the way along it, on the face the leaf moves away from. Every stage starts where the one before stopped, and the first always takes the handle, to work the latch or the fridge's seal.

## Limits

- **No forces.** With the first build's coarse effort, `OperateFixture` still returns UNSUPPORTED (`docs/contracts.md`). These poses are ready for when the stronger arm and torque sensing come. Lever turning and the fridge seal are not modelled.
- **A re-grasp assumes the leaf stays where it was let go.** A fridge door that swings shut on its own below about 20° would need the base to hold it with the hand while it re-parks, which needs whole-body motion.
- **The drive between stages is not checked.** Each stage's parked pose is clear of the furniture, the floor objects, the shower keep-out and the moving leaf, and indoors; Nav2 plans the way between them, with the leaf as an obstacle.
- **Placeholders.** The jaw opening (9 cm, measured on the model's jaw tips), the payload (0.25 kg) and the object sizes and masses are typical, not measured. Hinge sides, handle heights and drawer travel are guesses from the photos, marked in the items file.

## For the door thread

The draft `Fixture` type has one `park_pose`. Every hinged door here needs 3 to 6 parked poses, so a fixture profile should store either the hinge, the free edge, the side it swings to and the handle (as the items file does), letting the skill plan its stages on the spot, or a list of stages.
