# bb_perception

Object finder, grasp planner, fixture finder, people detector and world memory, with CPU backends.

`bb_testing/stub_servers` answers for every server below that is not written yet. Place memory is written.

| Server | Name | Stub answers |
|---|---|---|
| FindObjects | `/perceive/find_objects` | UNSUPPORTED |
| PlanGrasps | `/perceive/plan_grasps` | UNSUPPORTED |
| GetPlace | `/perceive/get_place` | Real: `place_memory` |
| GetFixture | `/perceive/get_fixture` | NOT_FOUND |
| SaveFixture | `/perceive/save_fixture` | UNSUPPORTED |

The first build has no depth camera. The object finder places detections on a known plane: the floor, seen from the fixed head camera. It returns UNSUPPORTED only when it has neither depth nor a known plane. Backends are pluginlib choices named in `bb_bringup/config/slots.yaml`.

## Place memory

`place_memory` serves `/perceive/get_place` from the YAML file in its `places_file` parameter. Each entry under `places:` is `[x, y, yaw]` in the map frame, or `{pose: [x, y, yaw], height_preset: table}`. A simulated home file works as a places file, and the mock robot uses it that way. On the robot, save the places next to the map. An unknown name answers NOT_FOUND and lists the known names.

## Grasp rule

`bb_perception/grasp_rule.py` is the grasp planner's narrowest-side rule, with no ROS: a box or upright cylinder on a surface gets a top grasp across its narrowest side and a level grasp along the line from the arm's shoulder, ranked, or a reason it gets none (too flat to pinch, wider than the jaws). Hints in the object's description add a rim, cloth-fold or handle grasp. `bb_sim/manipulation.py` uses it to plan picks and clear clusters in the simulated bedroom suite, with the jaw size from the `gripper:` block of `bb_description/config/robot.yaml` (`docs/picking_and_opening.md`). The `PlanGrasps` server will wrap it once the object finder gives it detections.
