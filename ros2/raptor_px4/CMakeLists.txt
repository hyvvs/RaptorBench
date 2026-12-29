cmake_minimum_required(VERSION 3.16)
project(raptor_px4 LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(px4_ros2_cpp REQUIRED)

add_executable(raptor_px4_bridge src/bridge.cpp)
target_compile_features(raptor_px4_bridge PRIVATE cxx_std_17)
target_link_libraries(raptor_px4_bridge PRIVATE
  Eigen3::Eigen px4_ros2_cpp::px4_ros2_cpp rclcpp::rclcpp ${px4_msgs_TARGETS})
install(TARGETS raptor_px4_bridge DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_executable(raptor_px4_test test/test_guidance.cpp)
  target_compile_features(raptor_px4_test PRIVATE cxx_std_17)
  add_test(NAME raptor_px4_test COMMAND raptor_px4_test)
endif()

ament_package()
