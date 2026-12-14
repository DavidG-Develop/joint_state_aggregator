cmake_minimum_required(VERSION 3.16)
project(joint_state_aggregator)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(urdfdom REQUIRED)

add_library(joint_state_aggregator_component SHARED src/aggregator.cpp)
target_compile_features(joint_state_aggregator_component PUBLIC cxx_std_17)
target_compile_options(joint_state_aggregator_component PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(joint_state_aggregator_component PUBLIC include)
target_link_libraries(joint_state_aggregator_component PUBLIC
  rclcpp::rclcpp
  rclcpp_components::component
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  urdfdom::urdfdom_model)
rclcpp_components_register_node(joint_state_aggregator_component
  PLUGIN "joint_state_aggregator::Aggregator"
  EXECUTABLE joint_state_aggregator)
install(TARGETS joint_state_aggregator_component LIBRARY DESTINATION lib)
install(DIRECTORY config docs DESTINATION share/${PROJECT_NAME})
install(FILES README.md LICENSE DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_aggregator test/test_aggregator.cpp)
  target_link_libraries(test_aggregator joint_state_aggregator_component)
endif()
ament_package()
