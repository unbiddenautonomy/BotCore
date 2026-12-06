# bb_skills

Skill action servers, the motion arbiter, and the collision monitor configuration.

`bb_testing/stub_servers` answers UNSUPPORTED for every skill that has no real server yet.

**Written so far:** `arm_skills` serves `/act/set_height`, `/act/stow` and `/act/perform` (see the module docstring). Their contract tests run on the whole mock robot, in `bb_bringup/test/test_arm_skills.py` and `test_arm_skills_no_lift.py`.

Python nodes go in `bb_skills/<module>.py`, with a two-line launcher in `scripts/` listed in `CMakeLists.txt`.

| Skill | Name | Arrives with |
|---|---|---|
| GoToPlace | `/act/go_to_place` | base driving |
| SetHeight, Stow | `/act/set_height`, `/act/stow` | arm and lift |
| Perform (dance, wave, namaste) | `/act/perform` | voice commands |
| Pick, Place, TrayTransfer, Give | `/act/pick`, `/act/place`, `/act/tray_transfer`, `/act/give` | perception and picking |
| OperateFixture | `/act/operate_fixture` | door handling |

Every skill is a list of phases. When motion enable drops it stops and holds, when it returns it replans the current phase, and after 30 s without it the skill returns SAFETY_STOP. Each skill declares its expected contact before it touches anything.

The base command chain is fixed, and each topic has exactly one publisher:

```
/act/cmd_vel/teleop  \
/act/cmd_vel/skill    >  arbiter  ->  /act/cmd_vel/arbitrated  ->  collision monitor  ->  /act/cmd_vel/safe  ->  drive controller
/act/cmd_vel/nav     /
```

The arbiter's priority is teleop, then skill, then Nav2, and it outputs zero when motion enable is false or silent.

`launch/motion_chain.launch.py` starts the chain below the command sources: the motion arbiter, the range memory and the collision monitor (`config/collision_monitor.yaml`), with the footprint from `robot.yaml`.

### Motion arbiter

`motion_arbiter` replaces `twist_mux`. `twist_mux`'s lock does fail closed on silence (a lock whose topic times out counts as locked), but a locked `twist_mux` publishes nothing rather than zero, and its lock means stop where motion enable means go. The arbiter sends at 50 Hz, and its output is zero within 0.2 s of motion enable going false or silent.

### Range memory

The range sensors are rows of 25° cones 0.18 m apart. A shape between two rows, such as a chair seat, is seen by the spread beam from about 0.4 m away, and lost as the base nears it: up close the beam passes under or over the edge and meets the seat's underside well behind it. `range_memory` keeps each sighting in the `odom` frame until the same row looks through that spot from beyond 0.4 m, until it is 3 m behind, or for 60 s, and publishes it as a point cloud for the collision monitor. Without it, the sim drives the base into the seat of a chair whose legs are set back.

### Collision monitor

The `approach` zone is the footprint grown by 6 cm. The base slows so that the zone never meets an obstacle within 1.2 s, which brings it to rest about 6 cm short, and it can always drive away. A silent source (`/scan` or `/perceive/range_memory`) for 0.5 s stops it.

### GoToPlace

`go_to_place` looks the place up with GetPlace, then sends Nav2 a NavigateToPose goal. When motion enable drops it cancels the Nav2 goal and the base holds. When enable returns it sends the goal again, and Nav2 plans from where the base is. After 30 s without enable it returns SAFETY_STOP. It returns UNREACHABLE when Nav2 finds no path, as for a place in a keep-out zone, BLOCKED when Nav2 cannot follow its path, and UNSUPPORTED when Nav2 is not running. `bb_bringup/test/test_navigation.py` checks each of these except BLOCKED and TIMEOUT.

The place's `height_preset` is not acted on yet. The task executive can call SetHeight after arriving.
