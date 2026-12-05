cmake_minimum_required(VERSION 3.8)
project(bb_skills)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(bb_interfaces REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS
  scripts/arm_skills
  scripts/go_to_place
  scripts/motion_arbiter
  scripts/range_memory
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_pytest_test(test_arbiter_logic test/test_arbiter_logic.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR})
  ament_add_pytest_test(test_go_to_place_logic test/test_go_to_place_logic.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR})
  ament_add_pytest_test(test_range_memory_logic test/test_range_memory_logic.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR})
  ament_add_pytest_test(test_flake8 test/test_flake8.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
  add_launch_test(test/test_motion_arbiter.py TIMEOUT 120)
endif()

ament_package()
