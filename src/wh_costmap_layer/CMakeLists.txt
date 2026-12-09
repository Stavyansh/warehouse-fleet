cmake_minimum_required(VERSION 3.8)
project(wh_costmap_layer)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# Plain C++ core (no ROS): path -> costs on a grid.
add_library(path_cost STATIC src/path_cost.cpp)
target_include_directories(path_cost PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
set_target_properties(path_cost PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(path_cost PUBLIC cxx_std_17)

# Nav2 plugin: thin wrapper around the core.
add_library(${PROJECT_NAME} SHARED src/robot_path_layer.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME} path_cost
  nav2_costmap_2d::nav2_costmap_2d_core nav2_costmap_2d::layers
  ${nav_msgs_TARGETS} pluginlib::pluginlib rclcpp::rclcpp tf2::tf2 tf2_ros::tf2_ros)

pluginlib_export_plugin_description_file(nav2_costmap_2d plugins.xml)

install(TARGETS ${PROJECT_NAME} path_cost
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_path_cost test/test_path_cost.cpp)
  target_link_libraries(test_path_cost path_cost)
endif()

ament_package()
