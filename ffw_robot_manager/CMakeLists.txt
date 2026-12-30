cmake_minimum_required(VERSION 3.16)
project(ffw_robot_manager)

find_package(ros2_control_cmake REQUIRED)
set_compiler_options()
export_windows_symbols()

set(THIS_PACKAGE_INCLUDE_DEPENDS
  rclcpp
  controller_interface
  controller_manager_msgs
  lifecycle_msgs
  hardware_interface
  pluginlib
  diagnostic_msgs
  robotis_interfaces
  std_msgs
  sensor_msgs
  generate_parameter_library
)

find_package(ament_cmake REQUIRED)
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

generate_parameter_library(ffw_robot_manager_parameters
  src/ffw_robot_manager_parameters.yaml
)

add_library(ffw_robot_manager SHARED
  src/ffw_robot_manager.cpp
  src/bringup_readiness.cpp
  src/battery_model.cpp
  src/ubetter_battery_model.cpp
  src/robot_type.cpp
)
target_compile_features(ffw_robot_manager PUBLIC cxx_std_17)
target_include_directories(ffw_robot_manager PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/ffw_robot_manager>
)

target_link_libraries(ffw_robot_manager PUBLIC
  controller_interface::controller_interface
  ffw_robot_manager_parameters
  pluginlib::pluginlib
  rclcpp::rclcpp
  ${controller_manager_msgs_TARGETS}
  ${lifecycle_msgs_TARGETS}
  ${diagnostic_msgs_TARGETS}
  ${robotis_interfaces_TARGETS}
  ${std_msgs_TARGETS}
  hardware_interface::hardware_interface
  ${sensor_msgs_TARGETS}
)

pluginlib_export_plugin_description_file(controller_interface ffw_robot_manager_plugin.xml)

install(
  TARGETS ffw_robot_manager
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include/ffw_robot_manager
)
install(
  TARGETS
    ffw_robot_manager
    ffw_robot_manager_parameters
  EXPORT export_ffw_robot_manager
  RUNTIME DESTINATION bin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_arm_watchdog test/test_arm_watchdog.cpp)
  target_include_directories(test_arm_watchdog PRIVATE src)
  target_compile_features(test_arm_watchdog PRIVATE cxx_std_17)
  target_link_libraries(test_arm_watchdog ${diagnostic_msgs_TARGETS})

  ament_add_gtest(test_bringup_readiness test/test_bringup_readiness.cpp)
  target_include_directories(test_bringup_readiness PRIVATE src)
  target_link_libraries(test_bringup_readiness ffw_robot_manager)

  ament_add_gtest(test_head_led test/test_head_led.cpp)
  target_include_directories(test_head_led PRIVATE include)
  target_compile_features(test_head_led PRIVATE cxx_std_17)
  target_link_libraries(test_head_led ${robotis_interfaces_TARGETS})
endif()

ament_export_targets(export_ffw_robot_manager HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})
ament_package()
