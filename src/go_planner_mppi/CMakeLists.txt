cmake_minimum_required(VERSION 3.0.2)
project(go_planner_mppi)
find_package(catkin REQUIRED COMPONENTS go_planner_common go_planner_perception)
find_package(CUDA 11.8 REQUIRED)
catkin_package(INCLUDE_DIRS include LIBRARIES go_planner_mppi
  CATKIN_DEPENDS go_planner_common go_planner_perception)
include_directories(include ${catkin_INCLUDE_DIRS} ${CUDA_INCLUDE_DIRS})
set(CUDA_NVCC_FLAGS ${CUDA_NVCC_FLAGS} -O3 --use_fast_math -std=c++17
  -gencode=arch=compute_87,code=sm_87 -gencode=arch=compute_89,code=sm_89)
cuda_add_library(go_planner_mppi src/spline_dial_mppi.cu)
set_target_properties(go_planner_mppi PROPERTIES CUDA_SEPARABLE_COMPILATION ON)
target_link_libraries(go_planner_mppi ${catkin_LIBRARIES} ${CUDA_LIBRARIES})
if(CATKIN_ENABLE_TESTING)
  find_package(GTest REQUIRED)
  find_package(Threads REQUIRED)
  catkin_add_gtest(test_mppi tests/test_mppi.cpp)
  target_compile_features(test_mppi PRIVATE cxx_std_17)
  target_compile_definitions(test_mppi PRIVATE
    GO_PLANNER_TEST_PAYLOADS="${CMAKE_CURRENT_SOURCE_DIR}/../third_party/go_local_description/config/payloads.yaml")
  target_link_libraries(test_mppi go_planner_mppi ${catkin_LIBRARIES}
    ${CUDA_LIBRARIES} Threads::Threads)
endif()
