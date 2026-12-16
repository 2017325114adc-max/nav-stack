cmake_minimum_required(VERSION 3.16)

project(Demo)

set(CMAKE_BUILD_TYPE Debug)

find_package(Eigen3 REQUIRED)
find_package(OpenCV QUIET COMPONENTS core imgproc imgcodecs video)

if(OpenCV_FOUND)
    add_executable(visual_frontend src/visual_frontend.cpp)
    target_include_directories(visual_frontend PRIVATE ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(visual_frontend PRIVATE ${OpenCV_LIBS})
endif()

add_executable(wudi src/hello.cpp)
add_executable(meiren src/imu_statistics.cpp)
add_executable(Eigen src/eigen_demo.cpp)
add_executable(buffer src/imu_buffer_demo.cpp)
add_executable(thread src/thread_demo.cpp)
add_executable(pipeline src/imu_pipeline.cpp)
add_executable(spsc src/spsc_queue_demo.cpp)
add_executable(gdb src/gdb_demo.cpp)
add_executable(imu_camera_check src/imu_camera_check.cpp)

target_include_directories(buffer PRIVATE ${PROJECT_SOURCE_DIR}/include)
target_include_directories(pipeline PRIVATE ${PROJECT_SOURCE_DIR}/include)
target_include_directories(spsc PRIVATE ${PROJECT_SOURCE_DIR}/include)
target_include_directories(imu_camera_check PRIVATE ${PROJECT_SOURCE_DIR}/include)
  
target_link_libraries(Eigen PRIVATE Eigen3::Eigen)
target_link_libraries(meiren PRIVATE Eigen3::Eigen)
target_link_libraries(buffer PRIVATE Eigen3::Eigen)
target_link_libraries(pipeline PRIVATE Eigen3::Eigen)
target_link_libraries(imu_camera_check PRIVATE Eigen3::Eigen)
