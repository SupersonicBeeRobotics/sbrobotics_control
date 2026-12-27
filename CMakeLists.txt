cmake_minimum_required(VERSION 3.10)
project(sbrobotics_control)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  # can_packt.h: packed bit-field offsets only differ from GCC older than 4.4.
  add_compile_options(-Wno-packed-bitfield-compat)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sbrobotics_interfaces REQUIRED)

# ── can_msg_wrapper library ──────────────────────────────────────────────────
add_library(can_msg_wrapper src/can_msg_wrapper.cpp)
target_include_directories(can_msg_wrapper PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(can_msg_wrapper PUBLIC
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  ${sbrobotics_interfaces_TARGETS}
)

# ── hardware_interface node ──────────────────────────────────────────────────
add_executable(hardware_interface src/hardware_interface.cpp)
target_include_directories(hardware_interface PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(hardware_interface PUBLIC
  can_msg_wrapper
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  ${sbrobotics_interfaces_TARGETS}
)

# ── install targets ──────────────────────────────────────────────────────────
install(
  TARGETS
    can_msg_wrapper
    hardware_interface
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(can_msg_wrapper_test test/can_msg_wrapper_test.cpp)
  target_link_libraries(can_msg_wrapper_test can_msg_wrapper)
endif()

ament_package()
