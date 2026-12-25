cmake_minimum_required(VERSION 3.16)
project(uuv_control LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(actuator_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(GAZEBO REQUIRED IMPORTED_TARGET gz-sim8 gz-plugin2)

add_library(uuv_allocation src/allocation.cpp)
target_include_directories(uuv_allocation PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(uuv_allocation PUBLIC Eigen3::Eigen)
target_compile_features(uuv_allocation PUBLIC cxx_std_17)
target_compile_options(uuv_allocation PRIVATE -Wall -Wextra -Wpedantic)

add_library(uuv_stabilization src/stabilization.cpp)
target_link_libraries(uuv_stabilization PUBLIC uuv_allocation)
target_compile_options(uuv_stabilization PRIVATE -Wall -Wextra -Wpedantic)

add_executable(stabilization_node src/stabilization_node.cpp)
target_link_libraries(stabilization_node uuv_stabilization)
ament_target_dependencies(stabilization_node rclcpp nav_msgs geometry_msgs std_msgs actuator_msgs)
target_compile_options(stabilization_node PRIVATE -Wall -Wextra -Wpedantic)
install(TARGETS stabilization_node DESTINATION lib/${PROJECT_NAME})

add_library(ClosedLoopPlant SHARED src/closed_loop_plant.cpp)
target_link_libraries(ClosedLoopPlant PRIVATE PkgConfig::GAZEBO)
target_compile_options(ClosedLoopPlant PRIVATE -Wall -Wextra -Wpedantic)
add_library(uuv_sim_thruster_system SHARED src/sim_thruster_system.cpp)
ament_target_dependencies(uuv_sim_thruster_system hardware_interface pluginlib rclcpp actuator_msgs std_msgs)
target_compile_options(uuv_sim_thruster_system PRIVATE -Wall -Wextra -Wpedantic)
pluginlib_export_plugin_description_file(hardware_interface sim_thruster_plugins.xml)
install(TARGETS uuv_sim_thruster_system LIBRARY DESTINATION lib)

install(TARGETS ClosedLoopPlant LIBRARY DESTINATION lib)
install(DIRECTORY config launch worlds DESTINATION share/${PROJECT_NAME})

install(TARGETS uuv_allocation uuv_stabilization EXPORT uuv_control_targets ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_allocation test/test_allocation.cpp)
  target_link_libraries(test_allocation uuv_allocation)
  target_compile_options(test_allocation PRIVATE -Wall -Wextra -Wpedantic)
  ament_add_gtest(test_stabilization test/test_stabilization.cpp)
  target_link_libraries(test_stabilization uuv_stabilization)
  target_compile_options(test_stabilization PRIVATE -Wall -Wextra -Wpedantic)
endif()

ament_export_targets(uuv_control_targets HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)
ament_package()
