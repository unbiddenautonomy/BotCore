# Picking objects in the bedroom suite

This plans, on the real arm model, how Bhidu would pick 50 typical Indian household things in the simulated copy of the bedroom suite (`bb_sim/homes/bedroom_suite.yaml`), and how it would clear a cluster of them one by one. It is geometry only: where the base parks, how high the carriage goes, the grasp, and arm joints that reach it with every arm part clear of the chassis, the floor, the walls, the furniture and the other objects. It knows no forces.

- Objects: `bb_sim/homes/bedroom_suite_items.yaml`. Each object names the surface it rests on (furniture, the floor, or another object for stacks), a cluster, and what the planner is expected to find. The room file is unchanged.
- Gripper: `bb_description/config/robot.yaml`, block `gripper:` (jaw opening, payload, finger and palm size). These are placeholders; when the real gripper arrives, change the numbers there and rerun. Nothing else needs editing.
- Planner: `bb_sim/bb_sim/manipulation.py`. `python3 -m bb_sim.manipulation --markdown` prints the tables below, and `--yaml plans.yaml` writes every plan with its joint values.
- Grasp rule: `bb_perception/bb_perception/grasp_rule.py`, the narrowest-side rule, with no camera and no ROS.
- CI: `bb_sim/test/test_bedroom_items.py` checks that every object rests on what it stands on, that each pick comes out as the items file expects, that the blocking cases block for the right reason, and that clearing a cluster frees them. `bb_perception/test/test_grasp_rule.py` checks the rule.
- Picture: `tools/draw_manipulation_plan.py` draws `picking_and_opening.png` (below): green is picked in the first round, teal in a later round (with its number), purple still blocked, orange too heavy, red no grasp or out of reach.

![Plan](picking_and_opening.png)

## What it found

- **25 of 50 objects can be picked with everything else in place, and 29 once the clusters are cleared.** 7 more are reachable or nearly so but over the 0.25 kg payload placeholder (full bottles, a bucket, a backpack, a brass Ganesh, the bags on the TV bench). 7 have no grasp: flat things (phone, medicine strip, comb, pen) that need sliding to an edge first, and things wider than the 9 cm jaws (steel dabba, flower vase, plastic jar). 2 are out of reach on the vanity and the bedside table.
- **Objects block each other in three ways**, and the planner names the blocker:
  - **a finger or the palm would hit a neighbour** on the way down or in: the toothpaste behind the toothbrush holder;
  - **floor clutter where the base must park**: a sock on the floor in front of the bedside table blocks the tumbler, the spectacles case and the charger;
  - **something rests on it**: the set-top box under the TV remote, the shoe boxes under folded trousers, the bedsheets under a pillow.
- **Clearing a cluster** picks what it can, then plans again with those gone, round by round. The bedside cluster takes two rounds (trousers and sock, then the three on the table), the vanity two (holder and face wash, then the toothpaste), and the rest one. What is left is listed with its own reason: too heavy, no grasp, or still under something that cannot be lifted (the pillow has nowhere clear to park facing it, so the bedsheets stay).
- **The TV bench is near the top of the carriage.** Picking from its 0.85 m top needs the carriage at 0.58 to 0.66 m of its 0.75 m travel. The top of the fridge (1.17 m) only works with a level grasp from the side. Floor picks work ahead of the base, with the carriage at the bottom.

## Clusters

| Cluster | Round 1 | Later rounds | Left, and why |
|---|---|---|---|
| bedside | folded_trousers, sock | 2: phone_charger, spectacles_case, steel_tumbler | medicine_strip: too flat to pinch (0.6 cm): slide it to an edge first<br>alarm_clock: top grasp out of reach<br>shoe_box_bottom: under shoe_box_top<br>shoe_box_top: narrowest side 21 cm is wider than the jaws; 34 cm wide from the arm's side<br>backpack: too heavy: 1.50 kg over the 0.25 kg payload |
| bench_bedding | folded_dupatta, crumpled_kurta |  | bedsheet_stack: under pillow<br>pillow: no clear place to park facing it |
| bench_bottles | hair_clips, small_tin, face_cream, glass_jar |  | plastic_jar: narrowest side 9 cm is wider than the jaws; 9 cm wide from the arm's side<br>pen: too flat to pinch (1.2 cm): slide it to an edge first<br>steel_water_bottle: too heavy: 0.75 kg over the 0.25 kg payload<br>copper_bottle: too heavy: 1.00 kg over the 0.25 kg payload |
| tv_bench_middle | parle_g_packet |  | plastic_bag: too heavy: 0.30 kg over the 0.25 kg payload<br>sling_bag: too heavy: 0.40 kg over the 0.25 kg payload |
| tv_bench_remotes | house_keys, tv_remote, ac_remote |  | set_top_box: narrowest side 15 cm is wider than the jaws; 22 cm wide from the arm's side |
| tv_bench_pooja | agarbatti_stand, matchbox, brass_diya |  | flower_vase: narrowest side 10 cm is wider than the jaws; 10 cm wide from the arm's side<br>ganesh_idol: too heavy: 0.30 kg over the 0.25 kg payload |
| vanity_toiletries | face_wash, toothbrush_holder | 2: toothpaste | soap_dispenser: side grasp out of reach<br>comb: too flat to pinch (1.2 cm): slide it to an edge first |

## Objects, with everything in place

| Object | On | Result | Base (x, y, heading) | Grasp | Carriage | Note |
|---|---|---|---|---|---|---|
| steel_tumbler | bedside_table | blocked |  |  |  | no room to park: sock in the way |
| spectacles_case | bedside_table | blocked |  |  |  | no room to park: sock in the way |
| medicine_strip | bedside_table | no grasp |  |  |  | too flat to pinch (0.6 cm): slide it to an edge first |
| alarm_clock | bedside_table | out of reach |  |  |  | top grasp out of reach |
| phone_charger | bedside_table | blocked |  |  |  | no room to park: sock in the way |
| bedsheet_stack | bench | blocked |  |  |  | under pillow |
| pillow | bedsheet_stack | no base pose |  |  |  | no clear place to park facing it |
| folded_dupatta | bench | pick | (1.43, 5.00, 180°) | edge, 2.0 cm open, tool at 0.47 m | 0.20 m |  |
| crumpled_kurta | bench | pick | (1.43, 5.34, 180°) | edge, 2.0 cm open, tool at 0.47 m | 0.20 m |  |
| steel_thali | bench | pick | (1.43, 6.30, 180°) | rim, 2.0 cm open, tool at 0.47 m | 0.20 m |  |
| plastic_jar | bench | no grasp |  |  |  | narrowest side 9 cm is wider than the jaws; 9 cm wide from the arm's side |
| face_cream | bench | pick | (1.43, 7.26, 180°) | top, 7.0 cm open, tool at 0.47 m | 0.20 m |  |
| hair_clips | bench | pick | (1.43, 7.27, 180°) | top, 5.0 cm open, tool at 0.46 m | 0.23 m |  |
| pen | bench | no grasp |  |  |  | too flat to pinch (1.2 cm): slide it to an edge first |
| glass_jar | bench | pick | (1.43, 7.40, 180°) | top, 7.5 cm open, tool at 0.50 m | 0.22 m |  |
| steel_water_bottle | bench | too heavy |  |  |  | too heavy: 0.75 kg over the 0.25 kg payload |
| copper_bottle | bench | too heavy | (1.43, 7.52, 180°) | side, 9.0 cm open, tool at 0.56 m | 0.09 m | too heavy: 1.00 kg over the 0.25 kg payload |
| small_tin | bench | pick | (1.44, 7.48, 180°) | top, 6.0 cm open, tool at 0.48 m | 0.21 m |  |
| phone | bed | no grasp |  |  |  | too flat to pinch (0.9 cm): slide it to an edge first |
| hand_towel | bed | pick | (3.16, 8.40, 180°) | edge, 2.0 cm open, tool at 0.64 m | 0.36 m |  |
| plastic_bag | tv_unit_front | too heavy | (3.88, 8.00, 0°) | handle, 2.0 cm open, tool at 0.96 m | 0.69 m | too heavy: 0.30 kg over the 0.25 kg payload |
| parle_g_packet | tv_unit_front | pick | (3.88, 8.22, 0°) | top, 6.0 cm open, tool at 0.86 m | 0.59 m |  |
| sling_bag | tv_unit_front | too heavy | (3.88, 8.42, 0°) | handle, 2.0 cm open, tool at 1.01 m | 0.73 m | too heavy: 0.40 kg over the 0.25 kg payload |
| set_top_box | tv_unit_front | blocked |  |  |  | under tv_remote |
| tv_remote | set_top_box | pick | (3.88, 9.30, 0°) | top, 5.5 cm open, tool at 0.90 m | 0.62 m |  |
| ac_remote | tv_unit_front | pick | (3.88, 9.47, 0°) | top, 6.0 cm open, tool at 0.86 m | 0.59 m |  |
| house_keys | tv_unit_front | pick | (3.88, 9.10, 0°) | top, 5.0 cm open, tool at 0.86 m | 0.59 m |  |
| flower_vase | tv_unit_front | no grasp |  |  |  | narrowest side 10 cm is wider than the jaws; 10 cm wide from the arm's side |
| brass_diya | tv_unit_front | pick | (3.88, 10.07, 0°) | top, 9.0 cm open, tool at 0.87 m | 0.60 m |  |
| ganesh_idol | tv_unit_front | too heavy | (3.88, 10.10, 0°) | top, 8.0 cm open, tool at 0.92 m | 0.66 m | too heavy: 0.30 kg over the 0.25 kg payload |
| agarbatti_stand | tv_unit_front | pick | (3.88, 10.20, 0°) | top, 4.0 cm open, tool at 0.86 m | 0.59 m |  |
| matchbox | tv_unit_front | pick | (3.88, 9.92, 0°) | top, 4.5 cm open, tool at 0.86 m | 0.59 m |  |
| steel_dabba | fridge | no grasp |  |  |  | narrowest side 12 cm is wider than the jaws; 12 cm wide from the arm's side |
| masala_tin | fridge | pick | (5.28, 4.48, -90°) | side, 6.5 cm open, tool at 1.20 m | 0.61 m |  |
| toothpaste | vanity | blocked |  |  |  | top grasp: fingers meet toothbrush_holder |
| toothbrush_holder | vanity | pick | (3.38, 1.54, -90°) | top, 8.0 cm open, tool at 0.85 m | 0.68 m |  |
| face_wash | vanity | pick | (3.40, 1.54, -90°) | side, 7.4 cm open, tool at 0.83 m | 0.29 m |  |
| soap_dispenser | vanity | out of reach |  |  |  | side grasp out of reach |
| comb | vanity | no grasp |  |  |  | too flat to pinch (1.2 cm): slide it to an edge first |
| soap_in_dish | vanity | pick | (1.85, 1.00, 0°) | rim, 2.0 cm open, tool at 0.79 m | 0.51 m |  |
| shoe_box_bottom | floor | blocked |  |  |  | under shoe_box_top |
| shoe_box_top | shoe_box_bottom | blocked |  |  |  | under folded_trousers |
| folded_trousers | shoe_box_top | pick | (2.04, 10.11, 90°) | edge, 2.0 cm open, tool at 0.26 m | 0.00 m |  |
| sock | floor | pick | (1.95, 10.12, 180°) | edge, 2.0 cm open, tool at 0.01 m | 0.00 m |  |
| backpack | floor | too heavy |  |  |  | too heavy: 1.50 kg over the 0.25 kg payload |
| chappal_left | floor | pick | (2.97, 10.08, 158°) | handle, 2.0 cm open, tool at 0.03 m | 0.00 m |  |
| chappal_right | floor | pick | (2.60, 10.78, -90°) | handle, 2.0 cm open, tool at 0.03 m | 0.00 m |  |
| plastic_bucket | floor | too heavy | (4.48, 3.70, 0°) | handle, 2.0 cm open, tool at 0.38 m | 0.11 m | too heavy: 0.60 kg over the 0.25 kg payload |
| plastic_mug | floor | pick | (4.59, 4.15, 0°) | rim, 2.0 cm open, tool at 0.10 m | 0.03 m |  |
| dirty_shirt | floor | pick | (2.22, 6.43, 90°) | edge, 2.0 cm open, tool at 0.01 m | 0.00 m |  |

Grasp kinds: **top** comes straight down with the jaws across the narrowest side (or across the wide side, ranked lower, if that fits the jaws); **side** comes level along the line from the shoulder; **rim**, **edge** and **handle** pinch a dish's rim, a fold of cloth or a strap at the near side (a hint in the items file). Carriage is the lift joint position, 0 at the bottom. Heading 0° is east (+x), 90° north.

## Doors are on hold

The robot cannot work doors yet, so doors, drawers and the sliding door are no longer checked in CI or drawn. The fixture profiles stay in the items file and `python3 -m bb_sim.manipulation --markdown --doors` still plans them (every hinged door needed 3 to 6 re-grasps when last checked).

## Limits

- **No forces.** Sliding a flat object to an edge, pushing a neighbour aside, or lifting a stack as one are not planned; the robot asks or leaves it.
- **Placing is not planned.** A picked object is assumed gone; where it is put down is the next step.
- **The drive between poses is not checked.** Each parked pose is clear of the furniture, the floor objects and the shower keep-out, and indoors; Nav2 plans the way between them.
- **Placeholders.** The gripper numbers in `robot.yaml`, and the object sizes and masses, are typical, not measured.
