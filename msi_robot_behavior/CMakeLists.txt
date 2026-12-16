cmake_minimum_required(VERSION 3.8)
project(msi_robot_behavior)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(msi_robot_behavior_interfaces REQUIRED)

# ---- MoveTo action server ----
add_executable(behavior_move_to_target src/behavior_move_to_target.cpp)
target_compile_features(behavior_move_to_target PUBLIC cxx_std_17)
target_link_libraries(behavior_move_to_target
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${ackermann_msgs_TARGETS}
  ${msi_robot_behavior_interfaces_TARGETS}
)

# ---- PathFollow action server ----
add_executable(behavior_path_follow src/behavior_path_follow.cpp)
target_compile_features(behavior_path_follow PUBLIC cxx_std_17)
target_link_libraries(behavior_path_follow
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${ackermann_msgs_TARGETS}
  ${msi_robot_behavior_interfaces_TARGETS}
)

# ---- Task dispatcher (GUI command -> behavior) ----
add_executable(algorithm_task src/algorithm_task.cpp)
target_compile_features(algorithm_task PUBLIC cxx_std_17)
target_link_libraries(algorithm_task
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${msi_robot_behavior_interfaces_TARGETS}
)

install(TARGETS behavior_move_to_target behavior_path_follow algorithm_task DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
