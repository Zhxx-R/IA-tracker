cmake_minimum_required(VERSION 3.0.2)
project(ia_tracker)

set(REAL_WORLD FALSE)

# Compile as C++14, enable O3 optimization
add_compile_options(-std=c++14)
set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall")

# Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
    geometry_msgs
    sensor_msgs
    nav_msgs
    std_msgs
    tf2_ros
    roscpp
    tf
)

# System dependencies are found with CMake's conventions
find_package(OpenCV REQUIRED)
find_package(OpenMP REQUIRED)
if(${REAL_WORLD})
    find_package(CUDA REQUIRED)
    find_package(realsense2 REQUIRED)
endif()

# Catkin specific configuration
catkin_package()

# Specify additional locations of header files
if(${REAL_WORLD})
    include_directories(
        include
        ${catkin_INCLUDE_DIRS}
        ${OpenCV_INCLUDE_DIRS}
        ${realsense2_INCLUDE_DIRS}
        /usr/local/cuda/include
        /usr/include/aarch64-linux-gnu
    )
else()
    include_directories(
        include
        ${catkin_INCLUDE_DIRS}
    )
endif()

# Declare C++ executables
add_executable(mapping
    src/mapping.cpp
    src/mapping/map.cpp
)
target_compile_options(mapping PRIVATE ${OpenMP_CXX_FLAGS})
add_executable(tracking
    src/tracking.cpp
    src/tracking/map.cpp
    src/tracking/mpc.cpp
    src/tracking/astar.cpp
)
target_compile_options(tracking PRIVATE ${OpenMP_CXX_FLAGS})
add_executable(prediction 
    src/prediction.cpp
)
if(${REAL_WORLD})
    add_executable(perception 
        src/perception.cpp
        src/perception/nn.cpp
        src/perception/camera.cpp
        src/perception/detection.cpp
    )
    target_compile_options(perception PRIVATE ${OpenMP_CXX_FLAGS})
endif()


# Specify libraries to link executables target against
target_link_libraries(mapping PRIVATE ${OpenMP_CXX_LIBRARIES}
    ${catkin_LIBRARIES}
    ${OpenCV_LIBRARIES}
)
target_link_libraries(tracking PRIVATE ${OpenMP_CXX_LIBRARIES}
    ${catkin_LIBRARIES}
    ${OpenCV_LIBRARIES}
)
target_link_libraries(prediction
    ${catkin_LIBRARIES}
)

if(${REAL_WORLD})
    target_link_libraries(perception PRIVATE ${OpenMP_CXX_LIBRARIES}
        ${catkin_LIBRARIES}
        ${OpenCV_LIBRARIES}
        librealsense2.so

        # For CUDA inference
        cudart
        nvinfer
        libnvinfer_plugin.so
    )
endif()

if(CATKIN_ENABLE_TESTING)
    catkin_add_gtest(rollout_test test/rollout_test.cpp src/tracking/map.cpp src/tracking/astar.cpp)
    if(TARGET rollout_test)
        target_compile_options(rollout_test PRIVATE ${OpenMP_CXX_FLAGS})
        target_link_libraries(rollout_test ${OpenMP_CXX_LIBRARIES} ${OpenCV_LIBRARIES})
    endif()
endif()
