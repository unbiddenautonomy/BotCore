# bb_perception

Object finder, grasp planner, fixture finder, people detector and world memory, with CPU backends.

Empty for now. `bb_testing/stub_servers` answers for it.

| Server | Name | Stub answers |
|---|---|---|
| FindObjects | `/perceive/find_objects` | UNSUPPORTED |
| PlanGrasps | `/perceive/plan_grasps` | UNSUPPORTED |
| GetPlace | `/perceive/get_place` | NOT_FOUND |
| GetFixture | `/perceive/get_fixture` | NOT_FOUND |
| SaveFixture | `/perceive/save_fixture` | UNSUPPORTED |

The first build has no depth camera. The object finder places detections on a known plane: the floor, seen from the fixed head camera. It returns UNSUPPORTED only when it has neither depth nor a known plane. Backends are pluginlib choices named in `bb_bringup/config/slots.yaml`.
