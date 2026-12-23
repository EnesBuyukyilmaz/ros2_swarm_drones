cmake_minimum_required(VERSION 3.8)
project(ugv_formasyon_panel)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(pluginlib REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(swarm_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

set(CMAKE_AUTOMOC ON)

add_library(${PROJECT_NAME} SHARED
  src/ugv_formasyon_panel.cpp
  include/ugv_formasyon_panel/ugv_formasyon_panel.hpp
  src/suru_gorev_panel.cpp
  include/ugv_formasyon_panel/suru_gorev_panel.hpp
  src/suru_formasyon_panel.cpp
  include/ugv_formasyon_panel/suru_formasyon_panel.hpp
  src/demo_panel.cpp
  include/ugv_formasyon_panel/demo_panel.hpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} Qt5::Widgets)
ament_target_dependencies(${PROJECT_NAME} rclcpp rviz_common pluginlib nav_msgs geometry_msgs swarm_interfaces std_msgs sensor_msgs)

pluginlib_export_plugin_description_file(rviz_common plugins_description.xml)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

# hesap mantigi (sekiller, carpisma kontrolu, atama) icin kucuk deneme programi (kurulmaz)
add_executable(formasyon_hesap_deneme test/formasyon_hesap_deneme.cpp)
target_include_directories(formasyon_hesap_deneme PRIVATE include)

ament_package()
