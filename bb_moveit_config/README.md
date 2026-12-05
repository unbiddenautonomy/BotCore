# bb_moveit_config

MoveIt for the SO-101 arm and the lift carriage.

- **Planning:** OMPL, with pick_ik as the IK solver. The arm has five joints, so it cannot reach every orientation; pick_ik weighs position over orientation (`config/kinematics.yaml`).
- **Groups:** `arm` (arm_base_link to tcp), `gripper`, `lift`. Named poses `stow` (from `robot.yaml`), `ready`, `open`, `closed` and `travel`.
- **Execution:** the same `arm_controller` and `lift_controller` the skills use. The gripper is driven by skills on `/gripper_controller/gripper_cmd` (`control_msgs/ParallelGripperCommand`).
- **Jogging:** MoveIt Servo (`servo:=true`) publishes straight to `/arm_controller/joint_trajectory`. No controller switching is needed: to stop a jog, stop sending commands, and the controller holds.

```
ros2 launch bb_bringup mock_robot.launch.py control:=auto
ros2 launch bb_moveit_config move_group.launch.py servo:=true
```

The CI test (`test/test_floor_reach_plan.py`) asks pick_ik for a reach to the floor 6 cm past the deck edge with the gripper pointing down, plans and runs it on the mock robot, then plans and runs the stow pose.
