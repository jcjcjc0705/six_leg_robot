cmake_minimum_required(VERSION 3.8)
project(cmp10a_imu_hardware)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(DEPENDENCIES hardware_interface pluginlib rclcpp rclcpp_lifecycle)
find_package(ament_cmake REQUIRED)
find_package(hw_transport REQUIRED)
foreach(dependency IN ITEMS ${DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

add_library(cmp10a_imu_hardware SHARED src/cmp10a_imu.cpp)
target_compile_features(cmp10a_imu_hardware PUBLIC cxx_std_17)
target_include_directories(cmp10a_imu_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(cmp10a_imu_hardware hw_transport::hw_transport)
ament_target_dependencies(cmp10a_imu_hardware ${DEPENDENCIES})
pluginlib_export_plugin_description_file(hardware_interface cmp10a_imu_hardware.xml)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY urdf DESTINATION share/${PROJECT_NAME})
# Tools: ros2 run cmp10a_imu_hardware <script>
install(PROGRAMS tools/cmp10a.py tools/cmp10a_ui.py DESTINATION lib/${PROJECT_NAME})
install(TARGETS cmp10a_imu_hardware LIBRARY DESTINATION lib)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_protocol test/test_protocol.cpp)
  target_include_directories(test_protocol PRIVATE include)
  target_compile_features(test_protocol PRIVATE cxx_std_17)
endif()

ament_package()
