cmake_minimum_required(VERSION 3.16)
project(ffw_topdown_init)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(geometric_shapes REQUIRED)
find_package(urdf REQUIRED)
find_package(srdfdom REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(ompl REQUIRED)

add_executable(find_init src/find_init.cpp src/return_path.cpp)
target_compile_features(find_init PRIVATE cxx_std_17)
target_link_libraries(find_init PRIVATE
  ${sensor_msgs_TARGETS} ${trajectory_msgs_TARGETS}
  rclcpp::rclcpp ament_index_cpp::ament_index_cpp
  moveit_core::moveit_planning_scene moveit_core::moveit_robot_state
  moveit_core::moveit_robot_model geometric_shapes::geometric_shapes
  urdf::urdf srdfdom::srdfdom Eigen3::Eigen ompl::ompl)

install(TARGETS find_init DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})
ament_package()
