/*******************************************************
 * Copyright (C) 2019, Aerial Robotics Group, Hong Kong University of Science and Technology
 *
 * This file is part of VINS.
 *
 * Licensed under the GNU General Public License v3.0;
 * you may not use this file except in compliance with the License.
 *
 * ROS 2 port of VINS-Fusion's visualization/publishing layer.
 * Output topics intentionally keep the ROS 1 node's private-namespace names:
 *   /vins_estimator/odometry        (optimised keyframe/window pose)
 *   /vins_estimator/imu_propagate   (IMU-propagated high-rate pose)
 * plus path, point clouds, markers, camera pose, keyframe and TF outputs.
 *******************************************************/

#include "visualization.h"

#include <geometry_msgs/msg/point32.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/msg/channel_float32.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <rclcpp/rclcpp.hpp>
#include <mutex>
#include <vector>

#if __has_include(<cv_bridge/cv_bridge.hpp>)
#include <cv_bridge/cv_bridge.hpp>
#else
#include <cv_bridge/cv_bridge.h>
#endif

#if __has_include(<tf2_ros/transform_broadcaster.hpp>)
#include <tf2_ros/transform_broadcaster.hpp>
#else
#include <tf2_ros/transform_broadcaster.h>
#endif

using namespace Eigen;

rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odometry, pub_latest_odometry;
rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path;
rclcpp::Publisher<sensor_msgs::msg::PointCloud>::SharedPtr pub_point_cloud, pub_margin_cloud;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_key_poses;
rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_camera_pose;
rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_camera_pose_visual;
nav_msgs::msg::Path path;

rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_keyframe_pose;
rclcpp::Publisher<sensor_msgs::msg::PointCloud>::SharedPtr pub_keyframe_point;
rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_extrinsic;

rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_image_track;

std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;

CameraPoseVisualization cameraposevisual(1, 0, 0, 1);
static std::mutex g_pub_mutex;
static double sum_of_path = 0;
static Vector3d last_path(0.0, 0.0, 0.0);

size_t pub_counter = 0;

void registerPub(const rclcpp::Node::SharedPtr &node)
{
    pub_latest_odometry = node->create_publisher<nav_msgs::msg::Odometry>(
        "/vins_estimator/imu_propagate", rclcpp::QoS(rclcpp::KeepLast(1000)));
    pub_path = node->create_publisher<nav_msgs::msg::Path>(
        "/vins_estimator/path", rclcpp::QoS(rclcpp::KeepLast(1000)));
    pub_odometry = node->create_publisher<nav_msgs::msg::Odometry>(
        "/vins_estimator/odometry", rclcpp::QoS(rclcpp::KeepLast(1000)));
    pub_point_cloud = node->create_publisher<sensor_msgs::msg::PointCloud>(
        "/vins_estimator/point_cloud", rclcpp::QoS(rclcpp::KeepLast(1000)));
    pub_margin_cloud = node->create_publisher<sensor_msgs::msg::PointCloud>(
        "/vins_estimator/margin_cloud", rclcpp::QoS(rclcpp::KeepLast(1000)));
    pub_key_poses = node->create_publisher<visualization_msgs::msg::Marker>(
        "/vins_estimator/key_poses", rclcpp::QoS(rclcpp::KeepLast(1000)));
    pub_camera_pose = node->create_publisher<nav_msgs::msg::Odometry>(
        "/vins_estimator/camera_pose", rclcpp::QoS(rclcpp::KeepLast(1000)));
    pub_camera_pose_visual = node->create_publisher<visualization_msgs::msg::MarkerArray>(
        "/vins_estimator/camera_pose_visual", rclcpp::QoS(rclcpp::KeepLast(1000)));
    pub_keyframe_pose = node->create_publisher<nav_msgs::msg::Odometry>(
        "/vins_estimator/keyframe_pose", rclcpp::QoS(rclcpp::KeepLast(1000)));
    pub_keyframe_point = node->create_publisher<sensor_msgs::msg::PointCloud>(
        "/vins_estimator/keyframe_point", rclcpp::QoS(rclcpp::KeepLast(1000)));
    pub_extrinsic = node->create_publisher<nav_msgs::msg::Odometry>(
        "/vins_estimator/extrinsic", rclcpp::QoS(rclcpp::KeepLast(1000)));
    pub_image_track = node->create_publisher<sensor_msgs::msg::Image>(
        "/vins_estimator/image_track", rclcpp::QoS(rclcpp::KeepLast(1000)));

    tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(node);

    cameraposevisual.setScale(0.1);
    cameraposevisual.setLineWidth(0.01);

    RCLCPP_INFO(node->get_logger(),
                "publishing /vins_estimator/odometry, /vins_estimator/imu_propagate, "
                "/vins_estimator/path and related visualization topics");
}

void pubLatestOdometry(const Eigen::Vector3d &P, const Eigen::Quaterniond &Q, const Eigen::Vector3d &V, double t)
{
    nav_msgs::msg::Odometry odometry;
    odometry.header.stamp = vins_ros2::toRosTime(t);
    odometry.header.frame_id = "world";
    odometry.pose.pose.position.x = P.x();
    odometry.pose.pose.position.y = P.y();
    odometry.pose.pose.position.z = P.z();
    odometry.pose.pose.orientation.x = Q.x();
    odometry.pose.pose.orientation.y = Q.y();
    odometry.pose.pose.orientation.z = Q.z();
    odometry.pose.pose.orientation.w = Q.w();
    odometry.twist.twist.linear.x = V.x();
    odometry.twist.twist.linear.y = V.y();
    odometry.twist.twist.linear.z = V.z();
    std::lock_guard<std::mutex> lock(g_pub_mutex);
    if (pub_latest_odometry)
        pub_latest_odometry->publish(odometry);
}

void pubTrackImage(const cv::Mat &imgTrack, const double t)
{
    std_msgs::msg::Header header;
    header.frame_id = "world";
    header.stamp = vins_ros2::toRosTime(t);
    auto imgTrackMsg = cv_bridge::CvImage(header, "bgr8", imgTrack).toImageMsg();
    std::lock_guard<std::mutex> lock(g_pub_mutex);
    if (pub_image_track)
        pub_image_track->publish(*imgTrackMsg);
}

void printStatistics(const Estimator &estimator, double t)
{
    if (estimator.solver_flag != Estimator::SolverFlag::NON_LINEAR)
        return;
    ROS_DEBUG_STREAM("position: " << estimator.Ps[WINDOW_SIZE].transpose());
    ROS_DEBUG_STREAM("orientation: " << estimator.Vs[WINDOW_SIZE].transpose());
    if (ESTIMATE_EXTRINSIC)
    {
        cv::FileStorage fs(EX_CALIB_RESULT_PATH, cv::FileStorage::WRITE);
        for (int i = 0; i < NUM_OF_CAM; i++)
        {
            ROS_DEBUG_STREAM("extirnsic tic: " << estimator.tic[i].transpose());
            ROS_DEBUG_STREAM("extrinsic ric: " << Utility::R2ypr(estimator.ric[i]).transpose());

            Eigen::Matrix4d eigen_T = Eigen::Matrix4d::Identity();
            eigen_T.block<3, 3>(0, 0) = estimator.ric[i];
            eigen_T.block<3, 1>(0, 3) = estimator.tic[i];
            cv::Mat cv_T;
            cv::eigen2cv(eigen_T, cv_T);
            if(i == 0)
                fs << "body_T_cam0" << cv_T ;
            else
                fs << "body_T_cam1" << cv_T ;
        }
        fs.release();
    }

    static double sum_of_time = 0;
    static int sum_of_calculation = 0;
    sum_of_time += t;
    sum_of_calculation++;
    ROS_DEBUG("vo solver costs: %f ms", t);
    ROS_DEBUG("average of time %f ms", sum_of_time / sum_of_calculation);

    sum_of_path += (estimator.Ps[WINDOW_SIZE] - last_path).norm();
    last_path = estimator.Ps[WINDOW_SIZE];
    ROS_DEBUG("sum of path %f", sum_of_path);
    if (ESTIMATE_TD)
        ROS_DEBUG("td %f", estimator.td);
}

void pubOdometry(const Estimator &estimator, const std_msgs::msg::Header &header)
{
    if (estimator.solver_flag == Estimator::SolverFlag::NON_LINEAR)
    {
        nav_msgs::msg::Odometry odometry;
        odometry.header = header;
        odometry.header.frame_id = "world";
        odometry.child_frame_id = "world";
        Quaterniond tmp_Q;
        tmp_Q = Quaterniond(estimator.Rs[WINDOW_SIZE]);
        odometry.pose.pose.position.x = estimator.Ps[WINDOW_SIZE].x();
        odometry.pose.pose.position.y = estimator.Ps[WINDOW_SIZE].y();
        odometry.pose.pose.position.z = estimator.Ps[WINDOW_SIZE].z();
        odometry.pose.pose.orientation.x = tmp_Q.x();
        odometry.pose.pose.orientation.y = tmp_Q.y();
        odometry.pose.pose.orientation.z = tmp_Q.z();
        odometry.pose.pose.orientation.w = tmp_Q.w();
        odometry.twist.twist.linear.x = estimator.Vs[WINDOW_SIZE].x();
        odometry.twist.twist.linear.y = estimator.Vs[WINDOW_SIZE].y();
        odometry.twist.twist.linear.z = estimator.Vs[WINDOW_SIZE].z();

        std::lock_guard<std::mutex> lock(g_pub_mutex);
        if (pub_odometry)
            pub_odometry->publish(odometry);

        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header = header;
        pose_stamped.header.frame_id = "world";
        pose_stamped.pose = odometry.pose.pose;
        path.header = header;
        path.header.frame_id = "world";
        path.poses.push_back(pose_stamped);
        if (pub_path)
            pub_path->publish(path);

        // write result to file
        ofstream foutC(VINS_RESULT_PATH, ios::app);
        if (foutC.is_open())
        {
            foutC.setf(ios::fixed, ios::floatfield);
            foutC.precision(0);
            foutC << vins_ros2::fromRosTime(header.stamp) * 1e9 << ",";
            foutC.precision(5);
            foutC << estimator.Ps[WINDOW_SIZE].x() << ","
                  << estimator.Ps[WINDOW_SIZE].y() << ","
                  << estimator.Ps[WINDOW_SIZE].z() << ","
                  << tmp_Q.w() << ","
                  << tmp_Q.x() << ","
                  << tmp_Q.y() << ","
                  << tmp_Q.z() << ","
                  << estimator.Vs[WINDOW_SIZE].x() << ","
                  << estimator.Vs[WINDOW_SIZE].y() << ","
                  << estimator.Vs[WINDOW_SIZE].z() << "," << endl;
            foutC.close();
        }
    }
}

void pubKeyPoses(const Estimator &estimator, const std_msgs::msg::Header &header)
{
    if (estimator.key_poses.size() == 0)
        return;
    visualization_msgs::msg::Marker key_poses;
    key_poses.header = header;
    key_poses.header.frame_id = "world";
    key_poses.ns = "key_poses";
    key_poses.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    key_poses.action = visualization_msgs::msg::Marker::ADD;
    key_poses.pose.orientation.w = 1.0;
    key_poses.lifetime = builtin_interfaces::msg::Duration();

    key_poses.id = 0;
    key_poses.scale.x = 0.05;
    key_poses.scale.y = 0.05;
    key_poses.scale.z = 0.05;
    key_poses.color.r = 1.0;
    key_poses.color.a = 1.0;

    for (int i = 0; i <= WINDOW_SIZE; i++)
    {
        geometry_msgs::msg::Point pose_marker;
        Vector3d correct_pose;
        correct_pose = estimator.key_poses[i];
        pose_marker.x = correct_pose.x();
        pose_marker.y = correct_pose.y();
        pose_marker.z = correct_pose.z();
        key_poses.points.push_back(pose_marker);
    }
    std::lock_guard<std::mutex> lock(g_pub_mutex);
    if (pub_key_poses)
        pub_key_poses->publish(key_poses);
}

void pubCameraPose(const Estimator &estimator, const std_msgs::msg::Header &header)
{
    int idx2 = WINDOW_SIZE - 1;

    if (estimator.solver_flag == Estimator::SolverFlag::NON_LINEAR)
    {
        int i = idx2;
        Vector3d P = estimator.Ps[i] + estimator.Rs[i] * estimator.tic[0];
        Quaterniond R = Quaterniond(estimator.Rs[i] * estimator.ric[0]);

        nav_msgs::msg::Odometry odometry;
        odometry.header = header;
        odometry.header.frame_id = "world";
        odometry.pose.pose.position.x = P.x();
        odometry.pose.pose.position.y = P.y();
        odometry.pose.pose.position.z = P.z();
        odometry.pose.pose.orientation.x = R.x();
        odometry.pose.pose.orientation.y = R.y();
        odometry.pose.pose.orientation.z = R.z();
        odometry.pose.pose.orientation.w = R.w();

        std::lock_guard<std::mutex> lock(g_pub_mutex);
        if (pub_camera_pose)
            pub_camera_pose->publish(odometry);

        cameraposevisual.reset();
        cameraposevisual.add_pose(P, R);
        if(STEREO)
        {
            Vector3d P2 = estimator.Ps[i] + estimator.Rs[i] * estimator.tic[1];
            Quaterniond R2 = Quaterniond(estimator.Rs[i] * estimator.ric[1]);
            cameraposevisual.add_pose(P2, R2);
        }
        if (pub_camera_pose_visual)
            cameraposevisual.publish_by(pub_camera_pose_visual, odometry.header);
    }
}

void pubPointCloud(const Estimator &estimator, const std_msgs::msg::Header &header)
{
    sensor_msgs::msg::PointCloud point_cloud, loop_point_cloud;
    point_cloud.header = header;
    loop_point_cloud.header = header;

    for (auto &it_per_id : estimator.f_manager.feature)
    {
        int used_num;
        used_num = it_per_id.feature_per_frame.size();
        if (!(used_num >= 2 && it_per_id.start_frame < WINDOW_SIZE - 2))
            continue;
        if (it_per_id.start_frame > WINDOW_SIZE * 3.0 / 4.0 || it_per_id.solve_flag != 1)
            continue;
        int imu_i = it_per_id.start_frame;
        Vector3d pts_i = it_per_id.feature_per_frame[0].point * it_per_id.estimated_depth;
        Vector3d w_pts_i = estimator.Rs[imu_i] * (estimator.ric[0] * pts_i + estimator.tic[0]) + estimator.Ps[imu_i];

        geometry_msgs::msg::Point32 p;
        p.x = w_pts_i(0);
        p.y = w_pts_i(1);
        p.z = w_pts_i(2);
        point_cloud.points.push_back(p);
    }
    {
        std::lock_guard<std::mutex> lock(g_pub_mutex);
        if (pub_point_cloud)
            pub_point_cloud->publish(point_cloud);
    }

    sensor_msgs::msg::PointCloud margin_cloud;
    margin_cloud.header = header;

    for (auto &it_per_id : estimator.f_manager.feature)
    {
        int used_num;
        used_num = it_per_id.feature_per_frame.size();
        if (!(used_num >= 2 && it_per_id.start_frame < WINDOW_SIZE - 2))
            continue;

        if (it_per_id.start_frame == 0 && it_per_id.feature_per_frame.size() <= 2
            && it_per_id.solve_flag == 1 )
        {
            int imu_i = it_per_id.start_frame;
            Vector3d pts_i = it_per_id.feature_per_frame[0].point * it_per_id.estimated_depth;
            Vector3d w_pts_i = estimator.Rs[imu_i] * (estimator.ric[0] * pts_i + estimator.tic[0]) + estimator.Ps[imu_i];

            geometry_msgs::msg::Point32 p;
            p.x = w_pts_i(0);
            p.y = w_pts_i(1);
            p.z = w_pts_i(2);
            margin_cloud.points.push_back(p);
        }
    }
    {
        std::lock_guard<std::mutex> lock(g_pub_mutex);
        if (pub_margin_cloud)
            pub_margin_cloud->publish(margin_cloud);
    }
}

void pubTF(const Estimator &estimator, const std_msgs::msg::Header &header)
{
    if( estimator.solver_flag != Estimator::SolverFlag::NON_LINEAR)
        return;
    if (!tf_broadcaster)
        return;

    Vector3d correct_t;
    Quaterniond correct_q;
    correct_t = estimator.Ps[WINDOW_SIZE];
    correct_q = estimator.Rs[WINDOW_SIZE];

    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header = header;
    tf_msg.header.frame_id = "world";
    tf_msg.child_frame_id = "body";
    tf_msg.transform.translation.x = correct_t(0);
    tf_msg.transform.translation.y = correct_t(1);
    tf_msg.transform.translation.z = correct_t(2);
    tf_msg.transform.rotation.x = correct_q.x();
    tf_msg.transform.rotation.y = correct_q.y();
    tf_msg.transform.rotation.z = correct_q.z();
    tf_msg.transform.rotation.w = correct_q.w();
    tf_broadcaster->sendTransform(tf_msg);

    // camera frame
    Quaterniond q_cam(estimator.ric[0]);
    tf_msg.header.frame_id = "body";
    tf_msg.child_frame_id = "camera";
    tf_msg.transform.translation.x = estimator.tic[0].x();
    tf_msg.transform.translation.y = estimator.tic[0].y();
    tf_msg.transform.translation.z = estimator.tic[0].z();
    tf_msg.transform.rotation.x = q_cam.x();
    tf_msg.transform.rotation.y = q_cam.y();
    tf_msg.transform.rotation.z = q_cam.z();
    tf_msg.transform.rotation.w = q_cam.w();
    tf_broadcaster->sendTransform(tf_msg);

    nav_msgs::msg::Odometry odometry;
    odometry.header = header;
    odometry.header.frame_id = "world";
    odometry.pose.pose.position.x = estimator.tic[0].x();
    odometry.pose.pose.position.y = estimator.tic[0].y();
    odometry.pose.pose.position.z = estimator.tic[0].z();
    Quaterniond tmp_q{estimator.ric[0]};
    odometry.pose.pose.orientation.x = tmp_q.x();
    odometry.pose.pose.orientation.y = tmp_q.y();
    odometry.pose.pose.orientation.z = tmp_q.z();
    odometry.pose.pose.orientation.w = tmp_q.w();
    std::lock_guard<std::mutex> lock(g_pub_mutex);
    if (pub_extrinsic)
        pub_extrinsic->publish(odometry);
}

void pubKeyframe(const Estimator &estimator)
{
    // pub camera pose, 2D-3D points of keyframe
    if (estimator.solver_flag == Estimator::SolverFlag::NON_LINEAR && estimator.marginalization_flag == 0)
    {
        int i = WINDOW_SIZE - 2;
        Vector3d P = estimator.Ps[i];
        Quaterniond R = Quaterniond(estimator.Rs[i]);

        nav_msgs::msg::Odometry odometry;
        odometry.header.stamp = vins_ros2::toRosTime(estimator.Headers[WINDOW_SIZE - 2]);
        odometry.header.frame_id = "world";
        odometry.pose.pose.position.x = P.x();
        odometry.pose.pose.position.y = P.y();
        odometry.pose.pose.position.z = P.z();
        odometry.pose.pose.orientation.x = R.x();
        odometry.pose.pose.orientation.y = R.y();
        odometry.pose.pose.orientation.z = R.z();
        odometry.pose.pose.orientation.w = R.w();

        {
            std::lock_guard<std::mutex> lock(g_pub_mutex);
            if (pub_keyframe_pose)
                pub_keyframe_pose->publish(odometry);
        }

        sensor_msgs::msg::PointCloud point_cloud;
        point_cloud.header.stamp = vins_ros2::toRosTime(estimator.Headers[WINDOW_SIZE - 2]);
        point_cloud.header.frame_id = "world";
        for (auto &it_per_id : estimator.f_manager.feature)
        {
            int frame_size = it_per_id.feature_per_frame.size();
            if(it_per_id.start_frame < WINDOW_SIZE - 2 && it_per_id.start_frame + frame_size - 1 >= WINDOW_SIZE - 2 && it_per_id.solve_flag == 1)
            {
                int imu_i = it_per_id.start_frame;
                Vector3d pts_i = it_per_id.feature_per_frame[0].point * it_per_id.estimated_depth;
                Vector3d w_pts_i = estimator.Rs[imu_i] * (estimator.ric[0] * pts_i + estimator.tic[0])
                                      + estimator.Ps[imu_i];
                geometry_msgs::msg::Point32 p;
                p.x = w_pts_i(0);
                p.y = w_pts_i(1);
                p.z = w_pts_i(2);
                point_cloud.points.push_back(p);

                int imu_j = WINDOW_SIZE - 2 - it_per_id.start_frame;
                sensor_msgs::msg::ChannelFloat32 p_2d;
                p_2d.values.push_back(it_per_id.feature_per_frame[imu_j].point.x());
                p_2d.values.push_back(it_per_id.feature_per_frame[imu_j].point.y());
                p_2d.values.push_back(it_per_id.feature_per_frame[imu_j].uv.x());
                p_2d.values.push_back(it_per_id.feature_per_frame[imu_j].uv.y());
                p_2d.values.push_back(it_per_id.feature_id);
                point_cloud.channels.push_back(p_2d);
            }
        }
        std::lock_guard<std::mutex> lock(g_pub_mutex);
        if (pub_keyframe_point)
            pub_keyframe_point->publish(point_cloud);
    }
}
