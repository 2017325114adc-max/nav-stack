cmake_minimum_required(VERSION 3.16)

project(Demo)

set(CMAKE_BUILD_TYPE Debug)

find_package(Eigen3 REQUIRED)

add_executable(wudi src/hello.cpp)
add_executable(meiren src/imu_statistics.cpp)
add_executable(Eigen src/eigen_demo.cpp)
add_executable(buffer src/imu_buffer_demo.cpp)
add_executable(thread src/thread_demo.cpp)
add_executable(pipeline src/imu_pipeline.cpp)
add_executable(spsc src/spsc_queue_demo.cpp)
add_executable(gdb src/gdb_demo.cpp)

target_include_directories(buffer PRIVATE ${PROJECT_SOURCE_DIR}/include)
target_include_directories(pipeline PRIVATE ${PROJECT_SOURCE_DIR}/include)
target_include_directories(spsc PRIVATE ${PROJECT_SOURCE_DIR}/include)
  
target_link_libraries(Eigen PRIVATE Eigen3::Eigen)
target_link_libraries(meiren PRIVATE Eigen3::Eigen)
target_link_libraries(buffer PRIVATE Eigen3::Eigen)
target_link_libraries(pipeline PRIVATE Eigen3::Eigen)
