cmake_minimum_required(VERSION 3.16)
project(vins_ros2)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Ceres REQUIRED)
find_package(Boost REQUIRED)

set(VINS_CORE ${CMAKE_CURRENT_SOURCE_DIR}/vins_core)
set(VINS_SRC ${VINS_CORE}/vins_estimator/src)
set(CAMODOCAL_INCLUDE ${VINS_CORE}/camera_models/include)

# ROS 1 logging/assert compatibility headers used by the vendored VINS core.
set(VINS_ROS2_COMPAT_INCLUDE ${VINS_CORE}/ros2_compat)

set(VINS_CORE_SOURCES
  ${VINS_SRC}/estimator/parameters.cpp
  ${VINS_SRC}/estimator/estimator.cpp
  ${VINS_SRC}/estimator/feature_manager.cpp
  ${VINS_SRC}/factor/pose_local_parameterization.cpp
  ${VINS_SRC}/factor/projectionTwoFrameOneCamFactor.cpp
  ${VINS_SRC}/factor/projectionTwoFrameTwoCamFactor.cpp
  ${VINS_SRC}/factor/projectionOneFrameTwoCamFactor.cpp
  ${VINS_SRC}/factor/marginalization_factor.cpp
  ${VINS_SRC}/utility/utility.cpp
  ${VINS_SRC}/utility/visualization.cpp
  ${VINS_SRC}/utility/CameraPoseVisualization.cpp
  ${VINS_SRC}/initial/solve_5pts.cpp
  ${VINS_SRC}/initial/initial_aligment.cpp
  ${VINS_SRC}/initial/initial_sfm.cpp
  ${VINS_SRC}/initial/initial_ex_rotation.cpp
  ${VINS_SRC}/featureTracker/feature_tracker.cpp

  # camera_models: only the camera-model library needed by the feature
  # tracker. Calibration/chessboard/intrinsic_calib and the ROS-1-era
  # EigenQuaternionParameterization are intentionally not built.
  ${VINS_CORE}/camera_models/src/camera_models/Camera.cc
  ${VINS_CORE}/camera_models/src/camera_models/CameraFactory.cc
  ${VINS_CORE}/camera_models/src/camera_models/CataCamera.cc
  ${VINS_CORE}/camera_models/src/camera_models/CostFunctionFactory.cc
  ${VINS_CORE}/camera_models/src/camera_models/EquidistantCamera.cc
  ${VINS_CORE}/camera_models/src/camera_models/PinholeCamera.cc
  ${VINS_CORE}/camera_models/src/camera_models/PinholeFullCamera.cc
  ${VINS_CORE}/camera_models/src/camera_models/ScaramuzzaCamera.cc
  ${VINS_CORE}/camera_models/src/gpl/gpl.cc
)

# One executable per project, by repository convention.
add_executable(vins_node
  src/vins_node.cpp
  ${VINS_CORE_SOURCES}
)

target_include_directories(vins_node PRIVATE
  ${VINS_SRC}
  ${CAMODOCAL_INCLUDE}
  ${VINS_ROS2_COMPAT_INCLUDE}
  ${OpenCV_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${CERES_INCLUDE_DIRS}
  ${Boost_INCLUDE_DIRS}
)

# Use imported targets instead of the deprecated ament_target_dependencies()
# macro so this builds on both Jazzy and newer ROS 2 distros.
target_link_libraries(vins_node
  rclcpp::rclcpp
  ament_index_cpp::ament_index_cpp
  cv_bridge::cv_bridge
  tf2_ros::tf2_ros
  ${sensor_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
  ${OpenCV_LIBS}
  Ceres::ceres
)

install(TARGETS vins_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
