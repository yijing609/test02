cmake_minimum_required(VERSION 3.0.2)
project(autonomous_navigation)

## Compile as C++14
add_compile_options(-std=c++14)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  message_generation
  move_base
  nav_core
  costmap_2d
  base_local_planner
  global_planner
  dwa_local_planner
  octomap_msgs
  octomap_ros
  pcl_ros
  pcl_conversions
  gazebo_ros
  dynamic_reconfigure
  pluginlib
  actionlib
  actionlib_msgs
  move_base_msgs
)

## Find PCL
find_package(PCL REQUIRED)

## Find Octomap
find_package(octomap REQUIRED)

## Find Eigen3
find_package(Eigen3 REQUIRED)

## Generate messages in the 'msg' folder
add_message_files(
  FILES
  MapConverterStatus.msg
  PlannerStatus.msg
  StanleyStatus.msg
)

## Generate services in the 'srv' folder
add_service_files(
  FILES
  ConvertMap.srv
  GetPath.srv
  SetGoal.srv
)

## Generate added messages and services
generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
)

## Generate dynamic reconfigure parameters
generate_dynamic_reconfigure_options(
  cfg/MapConverter.cfg
  cfg/GlobalPlanner.cfg
  cfg/LocalPlanner.cfg
  cfg/StanleyController.cfg
)

###################################
## catkin specific configuration ##
###################################
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES 
    map_converter
    astar_global_planner
    dijkstra_global_planner
    dwa_local_planner_custom
    stanley_controller
  CATKIN_DEPENDS 
    roscpp 
    rospy 
    std_msgs 
    geometry_msgs 
    nav_msgs 
    sensor_msgs
    visualization_msgs
    tf2 
    tf2_ros 
    tf2_geometry_msgs
    message_runtime
    move_base
    nav_core
    costmap_2d
    base_local_planner
    global_planner
    dwa_local_planner
    octomap_msgs
    octomap_ros
    pcl_ros
    pcl_conversions
    dynamic_reconfigure
    pluginlib
    actionlib
    actionlib_msgs
    move_base_msgs
  DEPENDS 
    PCL
    OCTOMAP
    EIGEN3
)

###########
## Build ##
###########

## Include directories
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${OCTOMAP_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

link_directories(
  ${PCL_LIBRARY_DIRS}
)

add_definitions(${PCL_DEFINITIONS})

#############################################
## Map Converter Library and Node          ##
#############################################

## Map Converter Library
add_library(map_converter
  src/map_converter/map_converter.cpp
)
target_link_libraries(map_converter
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
  ${OCTOMAP_LIBRARIES}
)
add_dependencies(map_converter 
  ${${PROJECT_NAME}_EXPORTED_TARGETS} 
  ${catkin_EXPORTED_TARGETS}
)

## Map Converter Node
add_executable(map_converter_node
  src/map_converter/map_converter_node.cpp
)
target_link_libraries(map_converter_node
  map_converter
  ${catkin_LIBRARIES}
)
add_dependencies(map_converter_node 
  ${${PROJECT_NAME}_EXPORTED_TARGETS} 
  ${catkin_EXPORTED_TARGETS}
)

#############################################
## Global Planner Libraries and Node       ##
#############################################

## A* Global Planner Library (Plugin)
add_library(astar_global_planner
  src/path_planner/global_planner/astar_planner.cpp
)
target_link_libraries(astar_global_planner
  ${catkin_LIBRARIES}
)
add_dependencies(astar_global_planner 
  ${${PROJECT_NAME}_EXPORTED_TARGETS} 
  ${catkin_EXPORTED_TARGETS}
)

## Dijkstra Global Planner Library (Plugin)
add_library(dijkstra_global_planner
  src/path_planner/global_planner/dijkstra_planner.cpp
)
target_link_libraries(dijkstra_global_planner
  ${catkin_LIBRARIES}
)
add_dependencies(dijkstra_global_planner 
  ${${PROJECT_NAME}_EXPORTED_TARGETS} 
  ${catkin_EXPORTED_TARGETS}
)

## Global Planner Node
add_executable(global_planner_node
  src/path_planner/global_planner/global_planner_node.cpp
)
target_link_libraries(global_planner_node
  astar_global_planner
  dijkstra_global_planner
  ${catkin_LIBRARIES}
)
add_dependencies(global_planner_node 
  ${${PROJECT_NAME}_EXPORTED_TARGETS} 
  ${catkin_EXPORTED_TARGETS}
)

#############################################
## Local Planner Libraries and Node        ##
#############################################

## DWA Local Planner Library (Plugin)
add_library(dwa_local_planner_custom
  src/path_planner/local_planner/dwa_planner.cpp
)
target_link_libraries(dwa_local_planner_custom
  ${catkin_LIBRARIES}
)
add_dependencies(dwa_local_planner_custom 
  ${${PROJECT_NAME}_EXPORTED_TARGETS} 
  ${catkin_EXPORTED_TARGETS}
)

## Local Planner Node
add_executable(local_planner_node
  src/path_planner/local_planner/local_planner_node.cpp
)
target_link_libraries(local_planner_node
  dwa_local_planner_custom
  ${catkin_LIBRARIES}
)
add_dependencies(local_planner_node 
  ${${PROJECT_NAME}_EXPORTED_TARGETS} 
  ${catkin_EXPORTED_TARGETS}
)

#############################################
## Stanley Controller Library and Node     ##
#############################################

## Stanley Controller Library (Plugin)
add_library(stanley_controller
  src/trajectory_tracker/stanley_controller.cpp
)
target_link_libraries(stanley_controller
  ${catkin_LIBRARIES}
)
add_dependencies(stanley_controller 
  ${${PROJECT_NAME}_EXPORTED_TARGETS} 
  ${catkin_EXPORTED_TARGETS}
)

## Stanley Controller Node
add_executable(stanley_controller_node
  src/trajectory_tracker/stanley_controller_node.cpp
)
target_link_libraries(stanley_controller_node
  stanley_controller
  ${catkin_LIBRARIES}
)
add_dependencies(stanley_controller_node 
  ${${PROJECT_NAME}_EXPORTED_TARGETS} 
  ${catkin_EXPORTED_TARGETS}
)

#############################################
## Integration Node                        ##
#############################################

## Navigation Integration Node
add_executable(navigation_integration_node
  src/navigation_integration_node.cpp
)
target_link_libraries(navigation_integration_node
  map_converter
  astar_global_planner
  dijkstra_global_planner
  dwa_local_planner_custom
  stanley_controller
  ${catkin_LIBRARIES}
)
add_dependencies(navigation_integration_node 
  ${${PROJECT_NAME}_EXPORTED_TARGETS} 
  ${catkin_EXPORTED_TARGETS}
)

#############
## Install ##
#############

## Mark executables and/or libraries for installation
install(TARGETS 
  map_converter
  astar_global_planner
  dijkstra_global_planner
  dwa_local_planner_custom
  stanley_controller
  map_converter_node
  global_planner_node
  local_planner_node
  stanley_controller_node
  navigation_integration_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

## Mark cpp header files for installation
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
  PATTERN ".svn" EXCLUDE
)

## Mark launch files for installation
install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
  PATTERN ".svn" EXCLUDE
)

## Mark config files for installation
install(DIRECTORY config/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
  PATTERN ".svn" EXCLUDE
)

## Mark plugin description files for installation
install(FILES 
  global_planner_plugins.xml
  local_planner_plugins.xml
  stanley_controller_plugins.xml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

#############
## Testing ##
#############

## Add gtest based cpp test target
if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  
  ## Map Converter Tests
  catkin_add_gtest(test_map_converter test/test_map_converter.cpp)
  target_link_libraries(test_map_converter 
    map_converter 
    ${catkin_LIBRARIES}
    ${GTEST_LIBRARIES}
  )
  
  ## Global Planner Tests
  catkin_add_gtest(test_global_planner test/test_global_planner.cpp)
  target_link_libraries(test_global_planner 
    astar_global_planner
    dijkstra_global_planner
    ${catkin_LIBRARIES}
    ${GTEST_LIBRARIES}
  )
  
  ## Local Planner Tests
  catkin_add_gtest(test_local_planner test/test_local_planner.cpp)
  target_link_libraries(test_local_planner 
    dwa_local_planner_custom
    ${catkin_LIBRARIES}
    ${GTEST_LIBRARIES}
  )
  
  ## Stanley Controller Tests
  catkin_add_gtest(test_stanley_controller test/test_stanley_controller.cpp)
  target_link_libraries(test_stanley_controller 
    stanley_controller
    ${catkin_LIBRARIES}
    ${GTEST_LIBRARIES}
  )
  
  ## Integration Tests
  add_rostest_gtest(test_integration 
    test/integration_test.launch 
    test/test_integration.cpp
  )
  target_link_libraries(test_integration 
    map_converter
    astar_global_planner
    dijkstra_global_planner
    dwa_local_planner_custom
    stanley_controller
    ${catkin_LIBRARIES}
    ${GTEST_LIBRARIES}
  )
endif()
