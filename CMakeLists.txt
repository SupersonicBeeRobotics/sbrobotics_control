cmake_minimum_required(VERSION 3.10)
project(sbrobotics_control)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)

add_library(sbrobotics_control SHARED
  src/can_socket.cpp
  src/io_board_client.cpp
  src/io_board_system.cpp
)
target_include_directories(sbrobotics_control PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(sbrobotics_control PUBLIC
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  ${std_msgs_TARGETS}
)
pluginlib_export_plugin_description_file(hardware_interface sbrobotics_control_plugins.xml)

install(TARGETS sbrobotics_control
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(io_board_client_test test/io_board_client_test.cpp)
  target_link_libraries(io_board_client_test sbrobotics_control)
endif()

ament_package()
