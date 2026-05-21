cmake_minimum_required(VERSION 3.0.2)
project(mppi_controller)

set(CMAKE_CXX_STANDARD 17)
add_compile_options(-O3 -fopenmp)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  nav_msgs
  trajectory_msgs
  geometry_msgs
  visualization_msgs
)

find_package(Eigen3 REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp nav_msgs trajectory_msgs geometry_msgs visualization_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

add_executable(mppi_node
  src/mppi_node.cpp
  src/mppi_controller.cpp
)

target_link_libraries(mppi_node
  ${catkin_LIBRARIES}
  gomp
)
