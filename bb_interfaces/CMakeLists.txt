cmake_minimum_required(VERSION 3.8)
project(bb_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ContactWindow.msg"
  "msg/Fixture.msg"
  "msg/GraspCandidate.msg"
  "msg/Heard.msg"
  "msg/Mode.msg"
  "msg/Place.msg"
  "msg/SafetyState.msg"
  "msg/SkillCode.msg"
  "msg/TeleopIntent.msg"
  "msg/TrayState.msg"
  "srv/DeclareContact.srv"
  "srv/GetFixture.srv"
  "srv/GetPlace.srv"
  "srv/SaveFixture.srv"
  "srv/SetControlMode.srv"
  "action/AskUser.action"
  "action/FindObjects.action"
  "action/Give.action"
  "action/GoToPlace.action"
  "action/OperateFixture.action"
  "action/Perform.action"
  "action/Wipe.action"
  "action/Pick.action"
  "action/Place.action"
  "action/PlanGrasps.action"
  "action/RunTask.action"
  "action/SetHeight.action"
  "action/Stow.action"
  "action/TrayTransfer.action"
  DEPENDENCIES builtin_interfaces std_msgs geometry_msgs sensor_msgs vision_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
