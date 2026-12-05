cmake_minimum_required(VERSION 3.8)
project(bb_skills)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(bb_interfaces REQUIRED)

# Python nodes live in bb_skills/<module>.py, with a launcher in scripts/.
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS
  scripts/arm_skills
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_flake8 REQUIRED)
  ament_flake8()
  # The skills' contract tests run on the whole mock robot, so they live in
  # bb_bringup/test (bb_bringup already depends on this package).
endif()

ament_package()
