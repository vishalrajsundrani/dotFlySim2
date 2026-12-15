/*******************************************************
 * Copyright (C) 2019, Aerial Robotics Group, Hong Kong University of Science and Technology
 *
 * This file is part of VINS.
 *
 * Licensed under the GNU General Public License v3.0;
 * you may not use this file except in compliance with the License.
 *
 * ROS 2 port of VINS-Fusion's visualization/publishing layer.
 * The algorithm files keep their original pub*() call sites; the publishers
 * and message types are ROS 2 here.
 *******************************************************/

#pragma once

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/header.hpp>
#include <sensor_msgs/msg/point_cloud.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <Eigen/Dense>
#include "../estimator/estimator.h"
#include "../estimator/parameters.h"
#include "CameraPoseVisualization.h"
#include <fstream>
#include <cmath>

namespace vins_ros2
{
inline builtin_interfaces::msg::Time toRosTime(double t)
{
    builtin_interfaces::msg::Time stamp;
    const double sec_d = std::floor(t);
    stamp.sec = static_cast<int32_t>(sec_d);
    double nsec_d = (t - sec_d) * 1e9;
    if (nsec_d < 0.0)
        nsec_d = 0.0;
    stamp.nanosec = static_cast<uint32_t>(std::llround(nsec_d));
    if (stamp.nanosec >= 1000000000u)
    {
        stamp.sec += 1;
        stamp.nanosec -= 1000000000u;
    }
    return stamp;
}

inline double fromRosTime(const builtin_interfaces::msg::Time &stamp)
{
    return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}
}  // namespace vins_ros2

extern rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odometry;
extern rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_latest_odometry;
extern rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path;
extern rclcpp::Publisher<sensor_msgs::msg::PointCloud>::SharedPtr pub_point_cloud;
extern rclcpp::Publisher<sensor_msgs::msg::PointCloud>::SharedPtr pub_margin_cloud;
extern rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_key_poses;
extern rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_camera_pose;
extern rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_camera_pose_visual;
extern rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_keyframe_pose;
extern rclcpp::Publisher<sensor_msgs::msg::PointCloud>::SharedPtr pub_keyframe_point;
extern rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_extrinsic;
extern rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_image_track;
extern nav_msgs::msg::Path path;

void registerPub(const rclcpp::Node::SharedPtr &node);

void pubLatestOdometry(const Eigen::Vector3d &P, const Eigen::Quaterniond &Q, const Eigen::Vector3d &V, double t);
void pubTrackImage(const cv::Mat &imgTrack, const double t);
void printStatistics(const Estimator &estimator, double t);
void pubOdometry(const Estimator &estimator, const std_msgs::msg::Header &header);
void pubKeyPoses(const Estimator &estimator, const std_msgs::msg::Header &header);
void pubCameraPose(const Estimator &estimator, const std_msgs::msg::Header &header);
void pubPointCloud(const Estimator &estimator, const std_msgs::msg::Header &header);
void pubTF(const Estimator &estimator, const std_msgs::msg::Header &header);
void pubKeyframe(const Estimator &estimator);
