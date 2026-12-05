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
