# Living-area chores

Plans for the chores Bhidu would do in a living room, on the DEMO room in `bb_sim/homes/living_room.yaml` and its objects, spills, switchboards and containers in `living_room_items.yaml`. Nothing in the room is measured yet. When the real room is scanned and its switches measured, only those two files change; the planners and the tests stay.

`bb_sim/chores.py` plans the three moves the picks don't cover, with the same arm model and clearance checks as `bb_sim/manipulation.py`:

- **Press** a wall switch: park, put the closed hand's tip on the rocker with the gripper pointing into the wall, push 5 mm, back off. Only the hand may touch the wall.
- **Wipe** a spill with the held cloth, pinched at its middle and bunched under the jaws. On a table the base parks and the arm strokes overlapping rows with the carriage still. On the floor the hand reaches only a narrow band ahead of the base, so the arm holds the cloth down and the base makes each stroke by driving slowly forward, with the wheels either side of the patch.
- **Release** a held thing over an open container: the dustbin, or the near side of the sink (the arm can't reach far over a counter).

These are geometric plans: they know no forces. The skills that run them (`OperateFixture` press, `Wipe`, `Place` on a container) still answer UNSUPPORTED. `bb_sim/test/test_living_room.py` checks every outcome below in CI.

What the body allows, from these plans:

- Plates: steel thalis (220 g) are picked by the rim; a ceramic plate (450 g) is over the 250 g payload.
- Shoes: kids' shoes and slippers are fine; an adult sneaker is wider than the jaws open, and heavier than the arm lifts.
- Switches: up to about 1.44 m. The demo board by the sofa is at 1.20 m; one by the door at 1.60 m is out of reach.
- Flat things (a wrapper, a newspaper) can't be pinched off a hard surface.

Regenerate the tables with `python3 -m bb_sim.chores --markdown`.

## Picks

| Object | Mass | Outcome | Base | Carriage |
|---|---|---|---|---|
| steel_thali_1 | 0.22 kg | pick | (3.99, 2.89, 90°) | 0.52 m |
| steel_thali_2 | 0.22 kg | pick | (4.29, 2.89, 90°) | 0.52 m |
| steel_thali_3 | 0.22 kg | pick | (4.59, 2.89, 90°) | 0.52 m |
| ceramic_plate | 0.45 kg | too heavy: too heavy: 0.45 kg over the 0.25 kg payload | (4.88, 2.89, 90°) | 0.51 m |
| steel_glass | 0.10 kg | pick | (5.44, 3.82, 180°) | 0.33 m |
| paper_ball | 0.01 kg | pick | (1.50, 2.46, 90°) | 0.18 m |
| juice_box | 0.02 kg | pick | (1.72, 2.46, 90°) | 0.22 m |
| chips_wrapper | 0.01 kg | no grasp: too flat to pinch (0.8 cm): slide it to an edge first |  |  |
| tv_remote | 0.12 kg | pick | (2.15, 2.46, 90°) | 0.15 m |
| newspaper | 0.10 kg | no grasp: too flat to pinch (1.0 cm): slide it to an edge first |  |  |
| kids_shoe_left | 0.15 kg | pick | (0.77, 2.30, 180°) | 0.21 m |
| kids_shoe_right | 0.15 kg | pick | (0.77, 2.40, 180°) | 0.21 m |
| sneaker_left | 0.35 kg | no grasp: narrowest side 10 cm is wider than the jaws; 28 cm wide from the arm's side |  |  |
| slipper_left | 0.12 kg | pick | (0.62, 1.44, 90°) | 0.00 m |
| slipper_right | 0.12 kg | pick | (0.85, 2.29, -112°) | 0.00 m |
| duster | 0.05 kg | pick | (4.98, 1.45, 0°) | 0.60 m |

## Switches

| Board | Switch | Runs | Height | Outcome | Base | Carriage |
|---|---|---|---|---|---|---|
| board_sofa | main_light | tube_light | 1.20 m | press | (3.21, 4.01, 87°) | 0.56 m |
| board_sofa | fan | ceiling_fan | 1.20 m | press | (3.27, 4.01, 87°) | 0.56 m |
| board_sofa | lamp | corner_lamp | 1.20 m | press | (3.24, 4.01, 78°) | 0.57 m |
| board_sofa | tv_socket | television | 1.20 m | press | (3.29, 4.01, 78°) | 0.57 m |
| board_door | entrance_light | entrance_light | 1.60 m | out of reach: 1.60 m up; the hand presses up to 1.44 m here |  |  |

Highest switch the hand presses at each board: board_sofa 1.44 m, board_door 1.44 m.

## Spills

| Spill | On | Size | Outcome | How |
|---|---|---|---|---|
| floor_by_sofa | floor | 25 x 25 cm | wipe | reverse 0.31 m from (2.79, 2.08, 90°), 4 passes at 0.04 m |
| dining_table_end | dining_table | 16 x 12 cm | wipe | park at (3.73, 2.87, 87°), carriage 0.47 m |

## Containers

| Container | Outcome | Hand at | Base | Carriage |
|---|---|---|---|---|
| dustbin | release | 0.62 m | (4.83, 0.75, -87°) | 0.30 m |
| kitchen_sink | release | 1.01 m | (4.96, 2.42, 3°) | 0.67 m |
