cmake_minimum_required(VERSION 3.10)
project(rviz_vdb_plugins)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)  # the extraction loops need optimisation
endif()

find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_rendering REQUIRED)
find_package(rviz_ogre_vendor REQUIRED)
find_package(vdb_msgs REQUIRED)
# vdb_ros' config also finds TBB (config) and OpenVDB (find module)
find_package(vdb_ros REQUIRED)
find_package(Qt6 REQUIRED COMPONENTS Widgets)

set(CMAKE_AUTOMOC ON)

# rviz-independent core: label styles, filtering, voxel extraction
add_library(vdb_voxel_extraction STATIC src/voxel_extraction.cpp)
set_target_properties(vdb_voxel_extraction PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(vdb_voxel_extraction PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(vdb_voxel_extraction PUBLIC OpenVDB::openvdb TBB::tbb)

add_library(${PROJECT_NAME} SHARED
  src/vdb_grid_display.cpp
  include/rviz_vdb_plugins/vdb_grid_display.hpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME} PRIVATE
  vdb_voxel_extraction
  vdb_ros::vdb_ros
  ${vdb_msgs_TARGETS}
  pluginlib::pluginlib
  rclcpp::rclcpp
  rviz_common::rviz_common
  rviz_rendering::rviz_rendering
  rviz_ogre_vendor::OgreMain
  Qt6::Widgets)
target_compile_definitions(${PROJECT_NAME} PRIVATE QT_NO_KEYWORDS)

pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)

add_executable(vdb_test_publisher src/vdb_test_publisher.cpp)
target_link_libraries(vdb_test_publisher vdb_ros::vdb_ros ${vdb_msgs_TARGETS} rclcpp::rclcpp)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS vdb_test_publisher DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY icons rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_voxel_extraction test/test_voxel_extraction.cpp TIMEOUT 300)
  target_link_libraries(test_voxel_extraction vdb_voxel_extraction vdb_ros::vdb_ros)
endif()

ament_package()
