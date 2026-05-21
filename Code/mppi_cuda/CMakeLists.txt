cmake_minimum_required(VERSION 3.10)
project(mppi_cuda)

set(CMAKE_CXX_STANDARD 17)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  nav_msgs
  trajectory_msgs
  geometry_msgs
  visualization_msgs
)

find_package(Eigen3 REQUIRED)
find_package(CUDA REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp nav_msgs trajectory_msgs geometry_msgs visualization_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${CUDA_INCLUDE_DIRS}
)

# sm_86 is the highest architecture supported by CUDA 11.4
# For newer GPUs with CUDA 12+ you can use sm_89 or sm_120
set(CUDA_NVCC_FLAGS
  ${CUDA_NVCC_FLAGS}
  -O3
  -arch=sm_86
  --expt-relaxed-constexpr
  -std=c++14
)

cuda_add_executable(mppi_cuda_node
  src/mppi_cuda_node.cpp
  src/mppi_cuda.cu
)

target_link_libraries(mppi_cuda_node
  ${catkin_LIBRARIES}
  ${CUDA_LIBRARIES}
)
