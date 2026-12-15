cmake_minimum_required(VERSION 3.0.2)
project(simulator)

# Compile as C++14, enable O3 optimization
add_compile_options(-std=c++14)
set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall")

# Find CUDA
find_package(CUDA REQUIRED)

# Enable CUDA language
enable_language(CUDA)

# Find OpenCV
find_package(OpenCV REQUIRED)

# Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
    pcl_conversions
    geometry_msgs
    sensor_msgs
    nav_msgs
    roscpp
    tf
)

# Catkin specific configuration
catkin_package(
    INCLUDE_DIRS include
    LIBRARIES ${PROJECT_NAME}
    DEPENDS CUDA
)

# Specify additional locations of header files
include_directories(
    include
    ${catkin_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS}
    ${CUDA_INCLUDE_DIRS}
)

# Declare C++ executable
add_executable(simulator
    src/lidar.cu
    src/planner.cpp
    src/simulation.cpp
)

# Set CUDA properties
set_target_properties(simulator PROPERTIES
    CUDA_ARCHITECTURES "75"
    CUDA_SEPARABLE_COMPILATION ON
)
target_compile_options(simulator PRIVATE 
    $<$<COMPILE_LANGUAGE:CUDA>:-diag-suppress 20012,20013,20014,20015>
)
target_compile_definitions(simulator PRIVATE 
    $<$<COMPILE_LANGUAGE:CUDA>:EIGEN_IGNORE_DEFAULT_HOST_DEVICE_WARNINGS=1>
)

# Specify library to link a library or executable target against
target_link_libraries(simulator
    ${catkin_LIBRARIES}
    ${OpenCV_LIBRARIES}

    # For CUDA
    cudart
    ${CUDA_LIBRARIES}
)
