cmake_minimum_required(VERSION 3.8)
project(bb_moveit_config)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_floor_reach_plan.py TIMEOUT 300)
endif()

ament_package()
