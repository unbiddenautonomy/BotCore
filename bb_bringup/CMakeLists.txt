cmake_minimum_required(VERSION 3.8)
project(bb_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config behavior_trees DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_pytest_test(test_bringup_parts test/test_bringup_parts.py)
  add_launch_test(test/test_mock_robot.py TIMEOUT 300)
  add_launch_test(test/test_arm_skills.py TIMEOUT 450)
  add_launch_test(test/test_arm_skills_no_lift.py TIMEOUT 200)
  add_launch_test(test/test_base_driving.py TIMEOUT 600)
  add_launch_test(test/test_navigation.py TIMEOUT 600)
  add_launch_test(test/test_mapping.py TIMEOUT 300)
endif()

ament_package()
