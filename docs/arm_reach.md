# Floor reach of the SO-101 on the carriage

The hardware plan asks for this check before the rails are cut in phase 5: with the carriage at the bottom, can the hand reach the floor over the deck edge?

It uses the public SO-101 model in `bb_description` (collision hulls that enclose every part), and counts a floor point as reached when the tool point is 2 cm above the floor, the gripper points down within 30° of vertical, and no arm part is inside the chassis (with 1 cm to spare) or below the floor. `bb_description/scripts/reach.py` prints the table for any `robot.yaml`, and `test/test_reach.py` checks it in CI.

## Result

| Arm base plate above the floor, carriage at the bottom | Lowest tool point ahead of the deck edge |
|---|---|
| 0.25 m (the old placeholder) | 2.5 to 3.4 cm. The hand can't reach a small object lying on the floor. |
| **0.23 m (now in robot.yaml)** | **0.7 to 1.4 cm, from 3 to 19 cm past the front edge** |
| 0.18 to 0.20 m (plate stands out past the deck edge and drops below it) | About 1 cm, over the same span |

- **Ahead of the base: yes, if the arm base plate sits 1 cm above the deck (0.23 m).** At 0.25 m the shoulder runs out of range about 2.5 cm above the floor. Dropping the plate below deck level, as the plan suggests if needed, gains almost nothing more, because the gripper jaw then meets the floor first.
- **Beside the base: no, at any height checked.** The arm is at the front, so a point beside the base is 0.25 m or more from the shoulder, and the deck is in the way. Floor picks must be ahead of the base: the robot drives until the object is 5 to 15 cm ahead of the deck edge, not beside it.
- **Mounting.** The arm base plate sticks out 6.5 cm ahead of the SO-101's base origin and 3.1 cm behind it. For the stowed arm to stay inside the footprint, the origin sits at `arm_base_x: 0.21` (plate front 5 mm inside the deck edge), and the mast moves back to `mast_x: 0.15` so the plate clears it. Both are placeholders until the build.
- **Stow pose.** Raised and folded over the deck to the left: `[-1.885, 0.087, 0.175, 1.222, 0.0]`. Every arm part and the wrist camera stay inside the footprint at every carriage height, at least 2.5 cm from the deck, the mast and the arm's own base.

## Limits of the check

- The SO-101 joint limits are the model's, not measured on the kit.
- Payload and grip strength are not modelled; the plan measures them at the phase 6 gate.
- Objects taller than about 4 cm are easier: the grasp point rises with them.
