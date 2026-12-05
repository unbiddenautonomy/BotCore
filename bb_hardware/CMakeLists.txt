cmake_minimum_required(VERSION 3.8)
project(bb_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

# The drive protocol and serial line, free of ROS so they can be tested alone.
add_library(rmcs2303_protocol STATIC
  src/modbus_ascii.cpp
  src/serial_port.cpp
  src/rmcs2303.cpp)
target_compile_features(rmcs2303_protocol PUBLIC cxx_std_17)
set_target_properties(rmcs2303_protocol PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(rmcs2303_protocol PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

# The ros2_control plugins.
add_library(bb_hardware SHARED src/rmcs2303_base.cpp)
target_compile_features(bb_hardware PUBLIC cxx_std_17)
target_link_libraries(bb_hardware PUBLIC
  rmcs2303_protocol
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle)
pluginlib_export_plugin_description_file(hardware_interface bb_hardware.xml)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS bb_hardware rmcs2303_protocol
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_modbus_ascii test/test_modbus_ascii.cpp)
  target_link_libraries(test_modbus_ascii rmcs2303_protocol)
  ament_add_gtest(test_rmcs2303 test/test_rmcs2303.cpp)
  target_link_libraries(test_rmcs2303 rmcs2303_protocol util)
  ament_add_gtest(test_rmcs2303_base test/test_rmcs2303_base.cpp)
  target_link_libraries(test_rmcs2303_base bb_hardware util)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle)
ament_package()
