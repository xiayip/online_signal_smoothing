cmake_minimum_required(VERSION 3.8)
project(online_signal_smoothing)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(pluginlib REQUIRED)
find_package(moveit_core REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(osqp_vendor REQUIRED)
find_package(osqp REQUIRED)
find_package(ruckig REQUIRED)

# Base class library
add_library(smoothing_base SHARED src/smoothing_base_class.cpp)
target_include_directories(
  smoothing_base
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include>)
ament_target_dependencies(smoothing_base 
  rclcpp 
  moveit_core)

# Butterworth filter plugin library
add_library(butterworth_filter SHARED src/butterworth_filter.cpp)
target_include_directories(
  butterworth_filter
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include>)
target_link_libraries(butterworth_filter smoothing_base)
ament_target_dependencies(butterworth_filter 
  rclcpp 
  pluginlib 
  moveit_core)

# Acceleration filter plugin library
add_library(acceleration_filter SHARED src/acceleration_filter.cpp)
target_include_directories(
  acceleration_filter
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include>)
target_link_libraries(acceleration_filter smoothing_base osqp::osqp)
ament_target_dependencies(acceleration_filter 
  rclcpp 
  pluginlib 
  moveit_core
  Eigen3)

# Ruckig filter plugin library
add_library(ruckig_filter SHARED src/ruckig_filter.cpp)
target_include_directories(
  ruckig_filter
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include>)
target_link_libraries(ruckig_filter smoothing_base ruckig::ruckig)
ament_target_dependencies(ruckig_filter 
  rclcpp 
  pluginlib 
  moveit_core)

# Export plugins
pluginlib_export_plugin_description_file(online_signal_smoothing filter_plugin_butterworth.xml)
pluginlib_export_plugin_description_file(online_signal_smoothing filter_plugin_acceleration.xml)
pluginlib_export_plugin_description_file(online_signal_smoothing filter_plugin_ruckig.xml)

# Installation
install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS smoothing_base butterworth_filter acceleration_filter ruckig_filter
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

# Export targets
ament_export_include_directories(include)
ament_export_libraries(smoothing_base butterworth_filter acceleration_filter ruckig_filter)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp pluginlib moveit_core Eigen3 osqp_vendor ruckig)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
