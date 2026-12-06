# Mapping a room with only the lidar

You can test SLAM in a real room before the base exists. You need the RPLIDAR C1 (the phase 3 lidar) and a laptop running Ubuntu 24.04 with ROS 2 Jazzy. The lidar stands in for the whole robot. You carry it, and `rf2o_laser_odometry` works out how it moved by comparing one scan with the next, in place of wheel odometry. `slam_toolbox` then builds the map with the same settings the robot uses (`bb_bringup/config/slam_toolbox.yaml`).

## Set up once

```bash
# ROS 2 Jazzy desktop (for RViz): https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html
sudo apt install ros-jazzy-desktop python3-vcstool python3-colcon-common-extensions python3-rosdep

mkdir -p ~/bhidu_ws/src && cd ~/bhidu_ws/src
git clone https://github.com/unbiddenautonomy/BotCore.git botcore
vcs import . < botcore/tools/room_mapping.repos   # lidar driver and rf2o, from source
cd ~/bhidu_ws
sudo rosdep init 2>/dev/null; rosdep update
rosdep install --from-paths src --ignore-src -y --skip-keys cmake_modules
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
```

Let your user read the lidar's serial port, then log out and back in:

```bash
sudo usermod -aG dialout $USER
```

## Map the room

1. Plug in the lidar. It shows up as `/dev/ttyUSB0`; check with `ls /dev/ttyUSB*`.
2. Start everything:

   ```bash
   source ~/bhidu_ws/install/setup.bash
   ros2 launch bb_bringup room_mapping.launch.py serial_port:=/dev/ttyUSB0
   ```

3. In a second terminal, run `rviz2`. Set the fixed frame to `map`, then add a Map display on `/map` and a LaserScan display on `/scan`.
4. Fix the lidar flat on a board or a stool at about the robot's lidar height (0.15 m), with the laptop riding along. Push it slowly around the room, at walking pace or slower, and avoid sudden turns. Go round the furniture and come back to where you started, so that slam_toolbox can close the loop.
5. Save the map and the pose graph:

   ```bash
   mkdir -p ~/bhidu_maps
   ros2 run nav2_map_server map_saver_cli -f ~/bhidu_maps/room
   ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
       "{filename: '$HOME/bhidu_maps/room'}"
   ```

   You get `room.pgm` and `room.yaml` for Nav2, and `room.posegraph` and `room.data` for slam_toolbox's localisation mode.

## What to expect

- Laser odometry gets lost in long bare corridors and when the lidar tilts. Keep the lidar level and the speed low. If the map smears, start again more slowly.
- The C1 sees one slice of the room at its own height. Table tops and chair seats above that slice do not appear, just as on the robot.
- The map frame starts where the lidar was when you launched.
- On the robot, wheel odometry from the base replaces rf2o: `mapping.launch.py` runs beside the robot bring-up, with the same slam_toolbox settings.

## A virtual room from a RoomPlan scan

Before the lidar arrives you can map a copy of the room in simulation. Scan the room with Apple's RoomPlan (for example the free 3D Scanner App, or any app that exports RoomPlan's USDZ), then turn the scan into a home file:

```bash
pip install usd-core numpy
python3 tools/roomplan_to_home.py RoomMap.usdz bb_sim/homes/my_room.yaml
```

The output is a draft. RoomPlan misses glass and draws furniture that floats off the floor (a wall-hung TV unit, a bed on an inset plinth) as solid down to it, so correct the draft against photos of the room. `bb_sim/homes/bedroom_suite.yaml` is a corrected file, with notes at the top on what changed. Add a `tour:` of waypoints the robot can drive.

Then drive the tour with slam_toolbox mapping. `odom_error:=true` makes the true motion drift from the wheel odometry (2 % on distance, 4 % on turns, plus slip), as on a real base, and `lidar_noise:=0.01` adds 1 cm of range noise, so SLAM has real work to do:

```bash
ros2 launch bb_bringup mock_robot.launch.py home:=$PWD/bb_sim/homes/my_room.yaml \
    slam:=true control:=auto odom_error:=true lidar_noise:=0.01
ros2 run bb_sim room_tour map bb_sim/homes/my_room.yaml tour/map 2   # two laps
```

`tour/map/overlay.png` shows the SLAM map in the room: black walls are what SLAM drew, red ones are walls it never saw, and blue is the robot's path. `result.json` scores it:

- `precision`: the share of SLAM walls that sit on a real wall.
- `areas`: per area, the share of the walls the lidar could see from the path that SLAM drew.
- `pose_error`: how far slam_toolbox's pose for the robot was from the true one, beside how far wheel odometry alone drifted (`odom_max_m`), overall and per lap.

The run also saves the pose graph. To check that the robot keeps its place in that map on an ordinary day, add a `<room>_clutter.yaml` that `extends:` the room with things on the floor and lists `visits:`, then localise and drive:

```bash
ros2 launch bb_bringup mock_robot.launch.py home:=$PWD/bb_sim/homes/my_room_clutter.yaml \
    nav:=true control:=auto odom_error:=true lidar_noise:=0.01 \
    map:=$PWD/tour/map/nav_map.yaml keepout_mask:=$PWD/tour/map/keepout.yaml \
    places:=$PWD/tour/map/slam_places.yaml posegraph:=$PWD/tour/map/room
ros2 run bb_sim room_tour localize bb_sim/homes/my_room_clutter.yaml tour/localize
```

Nav2 plans on `nav_map.yaml`: the SLAM map with the overhangs drawn in (furniture whose underside is above the lidar, such as a bed on a plinth or a wall-hung TV bench). The lidar sees under them, so SLAM leaves them out, and the range sensors alone see them too late and too wide to plan round. On the robot you mark them once on the saved map. GoToPlace visits each place in turn. `localize.png` shows the true path in blue and where the robot thought it was in orange. The pass marks are the home's `tour_checks:`. The **Simulated room tour** workflow runs both steps in CI and uploads the results.
