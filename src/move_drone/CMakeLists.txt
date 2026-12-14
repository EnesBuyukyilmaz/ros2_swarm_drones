cmake_minimum_required(VERSION 3.8)
project(move_drone)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED ) 
find_package(OpenCV REQUIRED)
find_package(std_msgs REQUIRED)
find_package(apriltag_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(swarm_interfaces REQUIRED)

add_executable(sensor_fusion src/vehicleLocalPositionSensorFusion.cpp) 
target_include_directories(sensor_fusion PUBLIC ${OpenCV_INCLUDE_DIRS})
ament_target_dependencies(sensor_fusion rclcpp tf2 tf2_ros  geometry_msgs )
target_link_libraries(sensor_fusion ${OpenCV_LIBS})

add_executable(gimbal_gazebo_node src/gimbal_gazebo_node.cpp)
ament_target_dependencies(gimbal_gazebo_node rclcpp px4_msgs std_msgs)
install(TARGETS gimbal_gazebo_node DESTINATION lib/${PROJECT_NAME})


add_executable(pidControl src/pidControl.cpp) 
ament_target_dependencies(pidControl rclcpp tf2 tf2_ros  geometry_msgs px4_msgs std_msgs apriltag_msgs nav_msgs) 

add_executable(gimbal src/gimbal.cpp) 
ament_target_dependencies(gimbal rclcpp tf2 tf2_ros  geometry_msgs px4_msgs std_msgs apriltag_msgs) 

add_executable(pose_transform src/poseTransformationFromNode.cpp)
ament_target_dependencies(pose_transform rclcpp tf2 tf2_ros  geometry_msgs)



add_executable(move_drone src/moveDrone.cpp)
ament_target_dependencies(move_drone rclcpp px4_msgs std_msgs )

add_executable(drone_tf_publisher src/droneTfPublisher.cpp)
ament_target_dependencies(drone_tf_publisher rclcpp px4_msgs tf2 tf2_ros geometry_msgs)

add_executable(drone_mission src/droneMission.cpp)
ament_target_dependencies(drone_mission rclcpp rclcpp_action px4_msgs std_msgs sensor_msgs nav_msgs nav2_msgs geometry_msgs action_msgs trajectory_msgs rosgraph_msgs apriltag_msgs swarm_interfaces)
target_include_directories(drone_mission PRIVATE include)

add_executable(formation_agent src/formationAgent.cpp)
ament_target_dependencies(formation_agent rclcpp px4_msgs std_msgs geometry_msgs rosgraph_msgs swarm_interfaces nav_msgs sensor_msgs)
target_include_directories(formation_agent PRIVATE include)

add_executable(ugv_formation_agent src/ugvFormationAgent.cpp)
ament_target_dependencies(ugv_formation_agent rclcpp nav_msgs geometry_msgs std_msgs swarm_interfaces)

add_executable(trajectory_tracking src/trajectoryTracking.cpp)
ament_target_dependencies(trajectory_tracking rclcpp px4_msgs)

find_package(yaml-cpp REQUIRED)
add_executable(gps_waypoint_follower src/gpsWaypointFollower.cpp)
ament_target_dependencies(gps_waypoint_follower rclcpp rclcpp_action nav2_msgs geometry_msgs std_msgs)
target_link_libraries(gps_waypoint_follower ${YAML_CPP_LIBRARIES})

install(TARGETS move_drone pose_transform sensor_fusion pidControl gimbal gimbal_gazebo_node gps_waypoint_follower trajectory_tracking drone_tf_publisher drone_mission formation_agent ugv_formation_agent DESTINATION lib/${PROJECT_NAME})


install(DIRECTORY launch config rviz maps behavior_trees DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/harita_bekci.py scripts/tag_secici.py scripts/egim_bekci.py DESTINATION lib/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
