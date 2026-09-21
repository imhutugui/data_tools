cmake_minimum_required(VERSION 3.16)
project(standalone_odometry)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -pthread -fexceptions")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 ${CMAKE_CXX_FLAGS}")
set(CMAKE_CXX_FLAGS_DEBUG "-O0 -g -ggdb ${CMAKE_CXX_FLAGS}")

# Define ROOT_DIR for result saving (trajectory, PCD)
# Note: ROOT_DIR is used in trajectory_saver.hpp and pcd_saver.hpp
add_definitions(-DROOT_DIR="${CMAKE_CURRENT_SOURCE_DIR}/")

list(APPEND CMAKE_MODULE_PATH ${PROJECT_SOURCE_DIR}/cmake)

# Find required packages
find_package(Eigen3 REQUIRED)
# Ensure Eigen include path is available for thirdparty libraries
get_target_property(EIGEN3_INCLUDE_DIRS Eigen3::Eigen INTERFACE_INCLUDE_DIRECTORIES)

find_package(PCL REQUIRED COMPONENTS common io filters)
find_package(yaml-cpp REQUIRED)
find_package(Glog REQUIRED)
find_package(Boost REQUIRED COMPONENTS filesystem)
find_package(Ceres REQUIRED)
find_package(TBB REQUIRED)
find_package(Threads REQUIRED)
# OpenMP (libomp is keg-only on macOS/brew - manually configured there;
# on Linux use the standard FindOpenMP)
if(APPLE)
    find_path(OpenMP_CXX_INCLUDE_DIR omp.h
        PATHS /opt/homebrew/opt/libomp/include /usr/local/opt/libomp/include
    )
    if(OpenMP_CXX_INCLUDE_DIR)
        set(OpenMP_FOUND TRUE)
        set(OpenMP_CXX_FLAGS "-Xclang -fopenmp")
        set(OpenMP_CXX_INCLUDE_DIRS ${OpenMP_CXX_INCLUDE_DIR})
        set(OpenMP_CXX_LIBRARIES /opt/homebrew/opt/libomp/lib/libomp.dylib)
        message(STATUS "Found OpenMP at: ${OpenMP_CXX_INCLUDE_DIR}")

        # Create a custom interface target for OpenMP (since standard OpenMP::OpenMP_CXX may not exist)
        add_library(OpenMP_CXX_IFACE INTERFACE)
        target_include_directories(OpenMP_CXX_IFACE INTERFACE ${OpenMP_CXX_INCLUDE_DIRS})
        target_link_libraries(OpenMP_CXX_IFACE INTERFACE ${OpenMP_CXX_LIBRARIES})
        # Add compile options manually - need to use CMAKE_CXX_FLAGS
        set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
    else()
        message(STATUS "OpenMP not found - compilation will proceed without it")
    endif()
else()
    find_package(OpenMP)
    if(OpenMP_CXX_FOUND)
        add_library(OpenMP_CXX_IFACE INTERFACE)
        target_link_libraries(OpenMP_CXX_IFACE INTERFACE OpenMP::OpenMP_CXX)
        message(STATUS "Found OpenMP (Linux): ${OpenMP_CXX_FLAGS}")
    else()
        message(STATUS "OpenMP not found - compilation will proceed without it")
    endif()
endif()
find_package(PkgConfig QUIET)

# Find Protobuf
find_package(Protobuf REQUIRED)

# Boost.Beast is bundled with Boost - no extra find needed
# (non-ssl websocket is header-only, part of Boost 1.70+)

# Optional: Iridescence viewer (disabled by default for standalone build)
option(IRIDESCENCE_VIEWER "Build Iridescence viewer" OFF)
if(IRIDESCENCE_VIEWER)
    include(cmake/iridescence.cmake)
endif()

# Third-party header-only libraries
include(cmake/small_gicp.cmake)
include(cmake/nanoflann.cmake)
include(cmake/kiss_matcher.cmake)

# Find absl (required by newer protobuf builds; apt protobuf 3.6.1 needs no absl)
find_package(absl QUIET)
if(NOT absl_FOUND)
    message(STATUS "absl not found - assuming system protobuf without absl (fine for protobuf < 3.15)")
endif()

# Protobuf generated sources
include_directories(
    proto_gen/cpp
    proto_gen/cpp/ros2_std/gen
)

# Include directories
include_directories(
    src
    ${EIGEN3_INCLUDE_DIRS}
    ${PCL_INCLUDE_DIRS}
    ${yaml-cpp_INCLUDE_DIRS}
    ${Glog_INCLUDE_DIRS}
    ${Ceres_INCLUDE_DIRS}
    ${TBB_INCLUDE_DIRS}
    ${Boost_INCLUDE_DIRS}
    ${Boost_INCLUDE_DIRS}
    ${PROTOBUF_INCLUDE_DIRS}
    ${PROTOBUF_INCLUDE_DIR}
    ${OpenMP_CXX_INCLUDE_DIRS}
)

# Source files - core SLAM
set(CORE_SOURCES
    src/core/slam/frontend/State.cc
    src/core/slam/frontend/KILO.cc
    src/core/slam/frontend/eskf.cc
    src/core/slam/frontend/gaussian_voxel_map.cc
    src/core/slam/backend/backend.cc
    src/core/slam/backend/submap.cc
    src/core/slam/backend/factor_graph/factor_graph.cc
    src/core/slam/backend/loop_closure/loop_detector/euclidean_method.cc
    src/core/slam/backend/loop_closure/loop_closure.cc
    src/core/slam/tool/tiled_map.cc
)

# Protobuf sources
set(PROTOBUF_SOURCES
    proto_gen/cpp/ros2_std/gen/builtin_interfaces/msg/Time.pb.cc
    proto_gen/cpp/ros2_std/gen/std_msgs/msg/Header.pb.cc
    proto_gen/cpp/ros2_std/gen/geometry_msgs/msg/Point.pb.cc
    proto_gen/cpp/ros2_std/gen/geometry_msgs/msg/Quaternion.pb.cc
    proto_gen/cpp/ros2_std/gen/geometry_msgs/msg/Vector3.pb.cc
    proto_gen/cpp/ros2_std/gen/geometry_msgs/msg/Pose.pb.cc
    proto_gen/cpp/ros2_std/gen/geometry_msgs/msg/PoseStamped.pb.cc
    proto_gen/cpp/ros2_std/gen/geometry_msgs/msg/PoseWithCovariance.pb.cc
    proto_gen/cpp/ros2_std/gen/geometry_msgs/msg/Twist.pb.cc
    proto_gen/cpp/ros2_std/gen/geometry_msgs/msg/TwistWithCovariance.pb.cc
    proto_gen/cpp/ros2_std/gen/sensor_msgs/msg/PointField.pb.cc
    proto_gen/cpp/ros2_std/gen/sensor_msgs/msg/Imu.pb.cc
    proto_gen/cpp/ros2_std/gen/sensor_msgs/msg/PointCloud2.pb.cc
    proto_gen/cpp/ros2_std/gen/sensor_msgs/msg/LaserScan.pb.cc
    proto_gen/cpp/ros2_std/gen/nav_msgs/msg/Odometry.pb.cc
    proto_gen/cpp/ros2_std/gen/nav_msgs/msg/Path.pb.cc
)

# Interface sources
set(INTERFACE_SOURCES
    src/ws_interface.cc
    src/interface/common/options.cc
)

# Preprocess sources
set(PREPROCESS_SOURCES
    src/preprocess/lidar_processing.cc
    src/preprocess/kinematics.cc
)

# Viewer sources (stub when iridescence is not available)
set(VIEWER_SOURCES
    src/viewer/viewer_slam_interface.cc
)

# Create library
add_library(${PROJECT_NAME}_lib
    ${CORE_SOURCES}
    ${INTERFACE_SOURCES}
    ${PREPROCESS_SOURCES}
    ${VIEWER_SOURCES}
    ${PROTOBUF_SOURCES}
)

target_link_libraries(${PROJECT_NAME}_lib
    PUBLIC
    ${PCL_COMMON_LIBRARIES}
    ${PCL_IO_LIBRARIES}
    ${PCL_FILTERS_LIBRARIES}
    ${yaml-cpp_LIBRARIES}
    ${GLOG_LIBRARIES}
    ${CERES_LIBRARIES}
    ${TBB_LIBRARIES}
    Boost::filesystem
    ${CMAKE_THREAD_LIBS_INIT}
    protobuf::libprotobuf
    OpenMP_CXX_IFACE
    PRIVATE
    kiss_matcher
)

if(absl_FOUND)
    target_link_libraries(${PROJECT_NAME}_lib PUBLIC absl::log_internal_check_op)
endif()
# yaml-cpp 版本兼容：0.8+ 提供 yaml-cpp::yaml-cpp target；0.6（Ubuntu 20.04）
# 只有无命名空间 imported target `yaml-cpp`，且 ${yaml-cpp_LIBRARIES} 为空（0.6 用大写 YAML_CPP_*）
if(TARGET yaml-cpp::yaml-cpp)
    target_link_libraries(${PROJECT_NAME}_lib PUBLIC yaml-cpp::yaml-cpp)
elseif(TARGET yaml-cpp)
    target_link_libraries(${PROJECT_NAME}_lib PUBLIC yaml-cpp)
elseif(YAML_CPP_LIBRARIES)
    target_link_libraries(${PROJECT_NAME}_lib PUBLIC ${YAML_CPP_LIBRARIES})
endif()

target_compile_definitions(${PROJECT_NAME}_lib PUBLIC IRIDESCENCE_VIEWER=0)

if(NOT SMALL_GICP_ONLY_HEADER)
    add_dependencies(${PROJECT_NAME}_lib small_gicp)
endif()

# Create executable
add_executable(${PROJECT_NAME}
    src/main.cc
)

target_link_libraries(${PROJECT_NAME}
    PRIVATE
    ${PROJECT_NAME}_lib
)

# Install
install(TARGETS ${PROJECT_NAME}
    RUNTIME DESTINATION bin
)

install(DIRECTORY config/
    DESTINATION share/${PROJECT_NAME}/config
)
