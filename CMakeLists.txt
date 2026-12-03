cmake_minimum_required(VERSION 3.10)
project(raliloc2)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

add_compile_options(-Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  nav_msgs
  pcl_conversions
  pcl_ros
  roscpp
  sensor_msgs
  std_msgs
)

find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters kdtree)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS
    geometry_msgs
    nav_msgs
    pcl_conversions
    pcl_ros
    roscpp
    sensor_msgs
    std_msgs
)

# NOTE: do not put src/ on the include path; it contains a stale duplicate of
# map_manager.h that used to shadow the real header in include/.
include_directories(
  ${catkin_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${EIGEN3_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)

add_definitions(${PCL_DEFINITIONS})

add_executable(world_frame_cloud_merger_icp_node
  src/world_frame_cloud_merger_icp.cpp
  src/ros_interface.cpp
  src/raliloc2_common.cpp
  src/planarity_analyzer.cpp
  src/robust_point_to_plane_icp.cpp
  src/pointwise_correction.cpp
  src/icp_optimization_pipeline.cpp
  src/alignment_evaluator.cpp
  src/degeneracy_analyzer.cpp
  src/map_manager.cpp
  src/candidate_evaluator.cpp
)

target_compile_features(world_frame_cloud_merger_icp_node PRIVATE cxx_std_14)

target_link_libraries(world_frame_cloud_merger_icp_node
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)

install(TARGETS world_frame_cloud_merger_icp_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)



install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)
