cmake_minimum_required(VERSION 3.16)
project(arm_pilot_redemption)

# One package for the whole arm: the Python nodes (teleop, manual driver, simulator, mode manager), the ros2_control
# hardware plugin (C++), the URDF and the MoveIt configuration.

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

# The firmware's protocol library, compiled into the plugin so the PC and the ESP32s share one implementation.
set(ARM_CORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../firmware_arm/lib/arm_core/src")
if(NOT EXISTS "${ARM_CORE_DIR}/arm_core.cpp")
  message(FATAL_ERROR "arm_core not found at ${ARM_CORE_DIR}: build from the rover_pilot_remastered checkout")
endif()

add_library(arm_system SHARED hardware/src/arm_system.cpp "${ARM_CORE_DIR}/arm_core.cpp")
target_compile_features(arm_system PUBLIC cxx_std_17)
target_compile_options(arm_system PRIVATE -Wall -Wextra)
target_include_directories(arm_system PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/hardware/include>
  $<BUILD_INTERFACE:${ARM_CORE_DIR}>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(arm_system hardware_interface pluginlib rclcpp rclcpp_lifecycle std_msgs std_srvs)
pluginlib_export_plugin_description_file(hardware_interface arm_system_plugin.xml)

install(TARGETS arm_system ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/arm_driver scripts/arm_teleop scripts/fake_arm scripts/arm_mode_manager
        DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config description moveit DESTINATION share/${PROJECT_NAME})

ament_package()
