# BotCore

The shared core of the Bhidu home robot: everything up to and including manual mode. With BotCore alone the robot can be driven, mapped and used by glove, safely. The [Bhidu repository](https://github.com/unbiddenautonomy/bhidu) adds autonomy on top.

It is one ROS 2 Jazzy workspace on Ubuntu 24.04.

## Layout

| Package | Holds | State |
|---|---|---|
| `bb_interfaces` | Every custom message, service and action | 9 messages, 5 services, 12 actions |
| `bb_description` | Robot description with `arm:=` and `lift:=` arguments, the capability flags, `robot.yaml` | First build, with the public SO-101 arm (Apache-2.0 meshes) and the floor reach check |
| `bb_bringup` | Launch files, `slots.yaml`, controller, Nav2 and slam_toolbox config, the mock robot for CI | One bring-up with each part real or mock, navigation, mapping |
| `bb_moveit_config` | MoveIt: OMPL, pick_ik for the five-joint arm, MoveIt Servo for jogging | Plans on the mock robot |
| `bb_sim` | The simulated home and the light sensor simulator | Sample home, obstacle course, lidar, 3D range-sensor cones, map export |
| `bb_testing` | Stub servers, the mock safety bridge and the contract table, for tests only | Complete |
| `bb_bench` | Bench tools that run on the simulated base and the real one | Odometry calibration against the lidar, base acceptance checks |
| `bb_hardware` | ros2_control plugins: base, arm with gripper, lift | Base plugin for the RMCS-2303 drives (Modbus ASCII), tested against a simulated drive |
| `bb_safety` | Safety bridge, contact monitor, supervisor, session recorder | Supervisor |
| `bb_teleop` | Hand input adapters, teleop mapper | Teleop mapper, game-controller adapter |
| `bb_skills` | Skill servers, motion arbiter, collision monitor config | Arbiter, range memory, collision monitor, GoToPlace, SetHeight, Stow |
| `bb_perception` | Object finder, grasp planner, fixture finder, people detector, world memory | Place memory |
| `bb_hmi` | HMI hub, phone page, mode light, glove screen plugin | Empty |
| `firmware/safety`, `firmware/glove` | Microcontroller firmware | Empty |

Each empty package has a README with the contract it must meet. [docs/contracts.md](docs/contracts.md) lists every name, type and time limit. [docs/room_mapping.md](docs/room_mapping.md) shows how to map a real room with only the lidar and a laptop, before the base exists. [docs/when_parts_arrive.md](docs/when_parts_arrive.md) says how to swap each real part in, the bench tools that check the base, and every placeholder value with what settles it.

## Build and test

```bash
mkdir -p ~/bhidu_ws/src && cd ~/bhidu_ws
git clone https://github.com/unbiddenautonomy/botcore src/botcore
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
colcon test --executor sequential && colcon test-result --verbose
```

## Run the mock robot

```bash
ros2 launch bb_bringup mock_robot.launch.py
```

This starts every seam of the stack with no hardware: ros2_control on mock hardware, a simulated lidar and range-sensor grid in the sample home, the supervisor with a mock safety bridge, the base command chain with its collision monitor, and a stub for every action and service that is not written yet. Add `nav:=true` for Nav2 and GoToPlace, or `slam:=true` to map the simulated home with slam_toolbox.

To drive it, plug in a game controller and run `ros2 launch bb_teleop game_controller.launch.py`, then hold the left shoulder button. Or, in autonomous mode, publish as a skill would; the collision monitor still stops the base short of obstacles:

```bash
ros2 launch bb_bringup mock_robot.launch.py control:=auto
ros2 topic pub -r 20 /act/cmd_vel/skill geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.1}}}"
```

Nothing but the collision monitor may publish `/act/cmd_vel/safe`.

## Map the home and drive to places

```bash
ros2 launch bb_bringup mapping.launch.py          # drive round, then save as its doc string says
ros2 launch bb_bringup localization.launch.py posegraph:=$HOME/bhidu_maps/home
ros2 launch bb_bringup navigation.launch.py map:=$HOME/bhidu_maps/home.yaml keepout_mask:=$HOME/bhidu_maps/keepout.yaml
ros2 action send_goal /act/go_to_place bb_interfaces/action/GoToPlace "{place: kitchen}"
```

A keep-out mask is a map image whose black cells the base must never enter, such as the top of a stair. `ros2 run bb_sim map_export` writes a map and a mask from a home file.

## Two files per build

`bb_description/config/robot.yaml` has the capability flags, geometry and calibration of the body. `bb_bringup/config/slots.yaml` has the backend chosen for each model slot. Swapping a part means editing those two files and nothing else.

## Simulation

`bb_sim/homes/sample_home.yaml` describes a home as boxes that each occupy a height band, so a table top is invisible to the lidar slice and visible to the range sensors above it. `home_sim` ray-casts `/scan` and the range sensors from it and runs in CI. `ros2 run bb_sim sdf_export <home.yaml> <world.sdf>` writes the same home as a Gazebo world. Physics simulation of the arm (MuJoCo) and of the base (Gazebo) is not set up yet.

## CI

One workflow, on Ubuntu runners only, builds the workspace and runs unit tests and the mock robot test on each pull request.
