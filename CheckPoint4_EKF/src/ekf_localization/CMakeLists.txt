cmake_minimum_required(VERSION 3.8)
project(ekf_localization)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)          # ADD

# ADD everything below
add_executable(ekf_node
  src/ekf_node.cpp
  src/data_association.cpp
)

target_include_directories(ekf_node PUBLIC
  include
  ${EIGEN3_INCLUDE_DIRS}
)

ament_target_dependencies(ekf_node
  rclcpp
  std_msgs
  sensor_msgs
  visualization_msgs
  geometry_msgs
)

target_link_libraries(ekf_node
  Eigen3::Eigen
)

install(TARGETS ekf_node
  DESTINATION lib/${PROJECT_NAME}
)
# END ADD

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
