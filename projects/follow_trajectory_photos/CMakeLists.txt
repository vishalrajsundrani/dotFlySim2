cmake_minimum_required(VERSION 3.16)
project(follow_trajectory_photos)

# ─────────────────────────────────────────────────────────────────────────────
# Follow Trajectory With Photos -- fly the supplied timed trajectory around
# tower_1, stop at every sample marked `take_photo`, aim the aircraft at the
# planner's yaw, save a PPM frame from main_camera_stream, and continue.
#
# Four translation units:
#     src/main.cpp                 the flight state machine
#     src/trajectory_parser.cpp    reads/interpolates the trajectory CSV
#     src/trajectory_recorder.cpp  writes the tracking record CSV
#     src/photo_writer.cpp         writes sensor_msgs/Image frames as PPM
#
# The source directory is baked in as the default location of the trajectory,
# the recording and the photos. It is the same path walker mounts from the
# host, so both outputs appear next to the project when the flight finishes.
# ─────────────────────────────────────────────────────────────────────────────

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(psdk_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(follow_trajectory_photos
  src/main.cpp
  src/trajectory_parser.cpp
  src/trajectory_recorder.cpp
  src/photo_writer.cpp
)

ament_target_dependencies(follow_trajectory_photos
  rclcpp geometry_msgs psdk_interfaces sensor_msgs std_msgs std_srvs)

target_compile_definitions(follow_trajectory_photos PRIVATE
  DEFAULT_TRAJECTORY_CSV=\"${CMAKE_CURRENT_SOURCE_DIR}/trajectory/trajectory.csv\"
  DEFAULT_RECORD_CSV=\"${CMAKE_CURRENT_SOURCE_DIR}/records/follow_trajectory_photos_record.csv\"
  DEFAULT_PHOTOS_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/photos\"
)

install(TARGETS follow_trajectory_photos
  DESTINATION lib/${PROJECT_NAME}
)

# Kept in the install tree too, so the binary can be run from an installed
# workspace without the source checkout. main.cpp's default still points at
# CMAKE_CURRENT_SOURCE_DIR because that is the host-visible copy the user edits.
install(DIRECTORY trajectory
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
