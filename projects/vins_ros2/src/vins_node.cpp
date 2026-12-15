/*******************************************************
 * ROS 2 entry point for the vendored VINS-Fusion core.
 *
 * Replaces upstream vins_estimator/src/rosNodeTest.cpp:
 *   - ROS 1 ros::NodeHandle / ros::Subscriber / ros::spin
 *     -> rclcpp node, subscriptions and spin
 *   - sensor_msgs::Imu / sensor_msgs::Image
 *     -> ROS 2 .msg types and rclcpp::QoS
 *   - ros::Time::toSec()
 *     -> builtin_interfaces::msg::Time conversion
 *
 * Input topics come from the VINS YAML config (imu_topic, image0_topic,
 * image1_topic). The shipped config points them at the wrapper drone surface:
 *   /wrapper/psdk_ros2/imu
 *   /wrapper/psdk_ros2/perception_stereo_left_stream
 *   /wrapper/psdk_ros2/perception_stereo_right_stream
 *******************************************************/

#include <atomic>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>
#include <queue>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <std_msgs/msg/bool.hpp>
#if __has_include(<cv_bridge/cv_bridge.hpp>)
#include <cv_bridge/cv_bridge.hpp>
#else
#include <cv_bridge/cv_bridge.h>
#endif
#include <opencv2/opencv.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include "estimator/estimator.h"
#include "estimator/parameters.h"
#include "utility/visualization.h"

namespace
{

Estimator estimator;

std::queue<sensor_msgs::msg::Imu::ConstSharedPtr> imu_buf;
std::queue<sensor_msgs::msg::Image::ConstSharedPtr> img0_buf;
std::queue<sensor_msgs::msg::Image::ConstSharedPtr> img1_buf;
std::mutex m_buf;
std::atomic<bool> g_running{true};
std::atomic<bool> g_first_imu{false};
std::atomic<bool> g_first_image{false};
std::atomic<bool> g_first_stereo_pair{false};

auto node_logger()
{
    return rclcpp::get_logger("vins_ros2");
}

void img0_callback(const sensor_msgs::msg::Image::ConstSharedPtr img_msg)
{
    std::lock_guard<std::mutex> lock(m_buf);
    img0_buf.push(img_msg);
}

void img1_callback(const sensor_msgs::msg::Image::ConstSharedPtr img_msg)
{
    std::lock_guard<std::mutex> lock(m_buf);
    img1_buf.push(img_msg);
}

cv::Mat getImageFromMsg(const sensor_msgs::msg::Image::ConstSharedPtr &img_msg)
{
    cv_bridge::CvImagePtr ptr;
    if (img_msg->encoding == "8UC1")
    {
        sensor_msgs::msg::Image img;
        img.header = img_msg->header;
        img.height = img_msg->height;
        img.width = img_msg->width;
        img.encoding = "mono8";
        img.is_bigendian = img_msg->is_bigendian;
        img.step = img_msg->step;
        img.data = img_msg->data;
        ptr = cv_bridge::toCvCopy(img, sensor_msgs::image_encodings::MONO8);
    }
    else
    {
        ptr = cv_bridge::toCvCopy(img_msg, sensor_msgs::image_encodings::MONO8);
    }

    return ptr->image.clone();
}

void sync_process()
{
    static rclcpp::Clock clock;
    while (rclcpp::ok() && g_running.load())
    {
        if (STEREO)
        {
            cv::Mat image0, image1;
            double time = 0.0;
            m_buf.lock();
            if (img0_buf.size() > 50 || img1_buf.size() > 50)
            {
                RCLCPP_WARN_THROTTLE(node_logger(), clock, 5000,
                    "stereo image queue backlog (left=%zu right=%zu); check topic rate and sync",
                    img0_buf.size(), img1_buf.size());
            }
            if (!img0_buf.empty() && !img1_buf.empty())
            {
                const double time0 = vins_ros2::fromRosTime(img0_buf.front()->header.stamp);
                const double time1 = vins_ros2::fromRosTime(img1_buf.front()->header.stamp);
                // 0.003s stereo sync tolerance, same as upstream rosNodeTest.cpp.
                if (time0 < time1 - 0.003)
                {
                    RCLCPP_WARN_THROTTLE(node_logger(), clock, 5000,
                        "dropping left image: stereo timestamps differ by %.4f s", time1 - time0);
                    img0_buf.pop();
                }
                else if (time0 > time1 + 0.003)
                {
                    RCLCPP_WARN_THROTTLE(node_logger(), clock, 5000,
                        "dropping right image: stereo timestamps differ by %.4f s", time0 - time1);
                    img1_buf.pop();
                }
                else
                {
                    time = time0;
                    image0 = getImageFromMsg(img0_buf.front());
                    img0_buf.pop();
                    image1 = getImageFromMsg(img1_buf.front());
                    img1_buf.pop();
                }
            }
            m_buf.unlock();
            if (!image0.empty() && !image1.empty())
            {
                if (!g_first_stereo_pair.exchange(true))
                    RCLCPP_INFO(node_logger(),
                        "received first synchronized stereo pair at t=%.6f", time);
                estimator.inputImage(time, image0, image1);
            }
        }
        else
        {
            cv::Mat image;
            double time = 0.0;
            m_buf.lock();
            if (!img0_buf.empty())
            {
                time = vins_ros2::fromRosTime(img0_buf.front()->header.stamp);
                image = getImageFromMsg(img0_buf.front());
                img0_buf.pop();
            }
            m_buf.unlock();
            if (!image.empty())
            {
                if (!g_first_image.exchange(true))
                    RCLCPP_INFO(node_logger(), "received first image at t=%.6f", time);
                estimator.inputImage(time, image);
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
}

void imu_callback(const sensor_msgs::msg::Imu::ConstSharedPtr imu_msg)
{
    if (!g_first_imu.exchange(true))
        RCLCPP_INFO(node_logger(), "received first IMU sample");
    const double t = vins_ros2::fromRosTime(imu_msg->header.stamp);
    Vector3d acc(imu_msg->linear_acceleration.x,
                 imu_msg->linear_acceleration.y,
                 imu_msg->linear_acceleration.z);
    Vector3d gyr(imu_msg->angular_velocity.x,
                 imu_msg->angular_velocity.y,
                 imu_msg->angular_velocity.z);
    estimator.inputIMU(t, acc, gyr);
}

void restart_callback(const std_msgs::msg::Bool::ConstSharedPtr restart_msg)
{
    if (restart_msg->data)
    {
        RCLCPP_WARN(rclcpp::get_logger("vins_ros2"), "restart the estimator!");
        estimator.clearState();
        estimator.setParameter();
    }
}

void imu_switch_callback(const std_msgs::msg::Bool::ConstSharedPtr switch_msg)
{
    estimator.changeSensorType(switch_msg->data ? 1 : 0, STEREO);
}

void cam_switch_callback(const std_msgs::msg::Bool::ConstSharedPtr switch_msg)
{
    estimator.changeSensorType(USE_IMU, switch_msg->data ? 1 : 0);
}

std::string resolveConfigFile(const rclcpp::Node::SharedPtr &node, int argc, char **argv)
{
    node->declare_parameter<std::string>("config_file", "");
    std::string config_file = node->get_parameter("config_file").as_string();

    // Accept the upstream-style positional config argument as well as the
    // ROS 2 parameter form (-p config_file:=/path/to/vins.yaml).
    if (config_file.empty() && argc >= 2 && argv[1][0] != '-')
    {
        config_file = argv[1];
    }
    if (config_file.empty())
    {
        config_file = ament_index_cpp::get_package_share_directory("vins_ros2") +
                      "/config/vins_sim.yaml";
    }
    return config_file;
}

}  // namespace

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("vins_estimator");

    const std::string config_file = resolveConfigFile(node, argc, argv);
    RCLCPP_INFO(node->get_logger(), "VINS-Fusion ROS 2 config_file: %s", config_file.c_str());

    try
    {
        readParameters(config_file);
    }
    catch (const std::exception &e)
    {
        RCLCPP_FATAL(node->get_logger(), "failed to load VINS configuration: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }

    // Optional ROS 2 parameter overrides for wiring input topics without
    // editing the YAML. The shipped YAML already targets the wrapper topics.
    node->declare_parameter<std::string>("imu_topic", "");
    node->declare_parameter<std::string>("left_image_topic", "");
    node->declare_parameter<std::string>("right_image_topic", "");
    node->declare_parameter<std::string>("output_path", "");

    const std::string imu_override = node->get_parameter("imu_topic").as_string();
    const std::string left_override = node->get_parameter("left_image_topic").as_string();
    const std::string right_override = node->get_parameter("right_image_topic").as_string();
    const std::string output_override = node->get_parameter("output_path").as_string();
    if (!imu_override.empty())
        IMU_TOPIC = imu_override;
    if (!left_override.empty())
        IMAGE0_TOPIC = left_override;
    if (!right_override.empty())
        IMAGE1_TOPIC = right_override;
    if (!output_override.empty())
    {
        OUTPUT_FOLDER = output_override;
        while (OUTPUT_FOLDER.size() > 1 && OUTPUT_FOLDER.back() == '/')
            OUTPUT_FOLDER.pop_back();
        std::error_code ec;
        std::filesystem::create_directories(OUTPUT_FOLDER, ec);
        if (ec)
            RCLCPP_ERROR(node->get_logger(), "could not create output directory '%s': %s",
                         OUTPUT_FOLDER.c_str(), ec.message().c_str());
        VINS_RESULT_PATH = OUTPUT_FOLDER + "/vio.csv";
        std::ofstream fout(VINS_RESULT_PATH, std::ios::out);
        fout.close();
    }

    RCLCPP_INFO(node->get_logger(), "IMU input topic:       %s", IMU_TOPIC.c_str());
    RCLCPP_INFO(node->get_logger(), "Left image topic:      %s", IMAGE0_TOPIC.c_str());
    if (STEREO)
        RCLCPP_INFO(node->get_logger(), "Right image topic:     %s", IMAGE1_TOPIC.c_str());
    RCLCPP_INFO(node->get_logger(),
                "VINS mode: stereo=%d use_imu=%d num_of_cam=%d multiple_thread=%d",
                STEREO ? 1 : 0, USE_IMU, NUM_OF_CAM, MULTIPLE_THREAD);
    RCLCPP_INFO(node->get_logger(),
                "estimated position output: /vins_estimator/odometry (optimized), "
                "/vins_estimator/imu_propagate (IMU-propagated)");

    estimator.setParameter();
    registerPub(node);

#ifdef EIGEN_DONT_PARALLELIZE
    RCLCPP_DEBUG(node->get_logger(), "EIGEN_DONT_PARALLELIZE");
#endif

    RCLCPP_WARN(node->get_logger(), "waiting for image and imu...");

    // Best-effort subscriptions are compatible with the wrapper's Reliable
    // IMU publisher and its Best-Effort 'video' stereo publishers.
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu;
    if (USE_IMU)
    {
        const auto imu_qos = rclcpp::QoS(rclcpp::KeepLast(2000)).best_effort();
        sub_imu = node->create_subscription<sensor_msgs::msg::Imu>(
            IMU_TOPIC, imu_qos, imu_callback);
    }

    const auto image_qos = rclcpp::QoS(rclcpp::KeepLast(100)).best_effort();
    auto sub_img0 = node->create_subscription<sensor_msgs::msg::Image>(
        IMAGE0_TOPIC, image_qos, img0_callback);
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_img1;
    if (STEREO)
    {
        sub_img1 = node->create_subscription<sensor_msgs::msg::Image>(
            IMAGE1_TOPIC, image_qos, img1_callback);
    }

    const auto control_qos = rclcpp::QoS(rclcpp::KeepLast(100));
    auto sub_restart = node->create_subscription<std_msgs::msg::Bool>(
        "/vins_restart", control_qos, restart_callback);
    auto sub_imu_switch = node->create_subscription<std_msgs::msg::Bool>(
        "/vins_imu_switch", control_qos, imu_switch_callback);
    auto sub_cam_switch = node->create_subscription<std_msgs::msg::Bool>(
        "/vins_cam_switch", control_qos, cam_switch_callback);

    std::thread sync_thread{sync_process};
    rclcpp::spin(node);

    g_running.store(false);
    if (sync_thread.joinable())
        sync_thread.join();

    RCLCPP_INFO(node->get_logger(), "VINS ROS 2 node shutting down");
    rclcpp::shutdown();
    return 0;
}
