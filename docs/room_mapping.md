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
