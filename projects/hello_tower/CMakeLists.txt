cmake_minimum_required(VERSION 3.16)
project(hello_tower)

# ─────────────────────────────────────────────────────────────────────────────
# Hello Tower -- fly to the first tower of the powerline world, circle it once,
# come home and land.
#
# Built and launched by walker exactly like the demo projects:
#
#     press p in walker, pick hello_tower
#
# By hand, inside the container:
#
#     cd ~/ws && colcon build --packages-select hello_tower --symlink-install
#     source install/setup.bash
#     ros2 run hello_tower hello_tower
#
# This project deliberately uses only the PSDK wrapper surface
# (/wrapper/psdk_ros2/*). The velocity setpoint topic carries
# sensor_msgs/Joy with axes = [east, north, up, yaw_rate_deg].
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

add_executable(hello_tower src/main.cpp)
ament_target_dependencies(hello_tower
  rclcpp geometry_msgs psdk_interfaces sensor_msgs std_msgs std_srvs)

install(TARGETS hello_tower
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
