// ============================================================================
// follow_trajectory_photos
//
// Fly the timed inspection trajectory in
//     projects/follow_trajectory_photos/trajectory/trajectory.csv
// stopping at every sample the planner marked `take_photo`, taking a still
// image there, and then continuing.
//
// THE CSV
// -------
// The file is the output of the Python trajectory planner. The mission uses:
//
//     t_s          time since the start of the trajectory, seconds
//     x_m,y_m,z_m  position in the local tower frame: x east, y north, z up
//     vx_mps...    velocity feed-forward in the same frame
//     yaw_deg      heading from +x towards +y
//     yaw_rate_dps yaw-rate feed-forward, DEGREES per second
//     take_photo   1 on a photo-stop sample, 0 elsewhere
//     photo_number planner's 1-based photo number
//
// The tower frame's origin is the base centre of tower_1. worlds/powerline.sdf
// puts tower_1 at ENU (60, 0, 0), so a CSV point becomes
//
//     world = (tower_east + x_m, tower_north + y_m, tower_up + z_m)
//
// HOW IT FLIES
// ------------
// Everything is an ENU velocity setpoint on
//     /wrapper/psdk_ros2/flight_control_setpoint_ENUvelocity_yawrate
//     axes = [v_east, v_north, v_up, yaw_rate_deg]
//
// Each tick the reference is sampled at the trajectory time, then the command
// is feed-forward velocity plus proportional position correction:
//
//     v = v_ref + Kp * (p_ref - p_actual)
//
// Position feedback comes from /wrapper/psdk_ros2/position_fused. That is
// PX4's fused local position, computed from Gazebo physics here; it is NED, so
// it is converted to ENU (east = y, north = x, up = -z) before use.
//
// If the aircraft falls far behind (a slow simulation, or a fast trajectory),
// the reference time advances at half speed until it catches up instead of
// running away from the aircraft.
//
// PHOTO STOPS
// -----------
// When the trajectory time reaches the next `take_photo` sample the mission
// enters PHOTO_STOP. The trajectory clock is frozen, the aircraft holds the
// photo point, and its heading is turned to that sample's yaw_deg with a
// proportional yaw-rate command. Once position and heading have been inside
// tolerance for `photo_settle_time`, the next frame on
//     /wrapper/psdk_ros2/main_camera_stream
// is written to photos/photo_<number>.ppm. The mission then moves the
// trajectory clock one tick past the photo sample and resumes following.
//
// The camera stream is enabled by the launcher; project.conf asks for
// CAMERAS=payload. No camera service is called -- the frame is taken from the
// same topic a payload application would subscribe to.
//
// The heading is the only attitude this mission sets. The planner's
// gimbal_tilt_deg column is parsed but not flown: gimbal_rotation is a
// sim-only command path and is disabled by default in the bridge, so relying
// on it would make the mission behave differently on hardware.
//
// RECORDING
// ---------
// trajectory_recorder.cpp writes one row per 20 Hz tick from the end of
// takeoff until the start of landing:
//
//     time, phase, reference position/time, measured position,
//     tracking error, velocity command
//
// PHOTO_STOP rows are included with phase PHOTO, so the hover at each photo
// point is visible in the same log. The CSV is written to
// records/follow_trajectory_photos_record.csv by default, which is inside the
// project directory and therefore visible on the host through walker's project
// mount.
// ============================================================================

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/quaternion_stamped.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <psdk_interfaces/msg/display_mode.hpp>
#include <psdk_interfaces/msg/flight_status.hpp>
#include <psdk_interfaces/msg/position_fused.hpp>

#include "photo_writer.hpp"
#include "trajectory_parser.hpp"
#include "trajectory_recorder.hpp"

#ifndef DEFAULT_TRAJECTORY_CSV
#define DEFAULT_TRAJECTORY_CSV "trajectory/trajectory.csv"
#endif

#ifndef DEFAULT_RECORD_CSV
#define DEFAULT_RECORD_CSV "records/follow_trajectory_photos_record.csv"
#endif

#ifndef DEFAULT_PHOTOS_DIR
#define DEFAULT_PHOTOS_DIR "photos"
#endif

using namespace std::chrono_literals;
using psdk_interfaces::msg::DisplayMode;
using psdk_interfaces::msg::FlightStatus;
using psdk_interfaces::msg::PositionFused;
using std_srvs::srv::Trigger;

const double TICK_HZ = 20.0;
const double PI = 3.14159265358979323846;

// Used in recording rows whose phase holds no heading (climb, transit,
// return): the aircraft's yaw is still logged, the target is not.
const double NO_HEADING_REFERENCE = std::numeric_limits<double>::quiet_NaN();

// The yaw-rate setpoint's direction is not pinned down by the topic name: the
// bridge may read axis 3 as DJI's clockwise-from-north rate or as an ENU rate,
// and the wrapper flips it again for the flight controller. The mission
// therefore turns once and measures which way the aircraft actually goes
// (CALIBRATE_YAW) instead of guessing.
const double YAW_CALIBRATION_RATE_DPS     = 10.0;
const double YAW_CALIBRATION_BURST_S      = 0.8;
const double YAW_CALIBRATION_SETTLE_S     = 0.4;
const double YAW_CALIBRATION_MIN_TURN_DEG = 1.0;

enum Step
{
  WAIT_FOR_DATA,
  GET_AUTHORITY,
  TAKEOFF,
  CLIMB,
  CALIBRATE_YAW,
  TRANSIT_TO_START,
  FOLLOW_TRAJECTORY,
  PHOTO_STOP,
  RETURN_HOME,
  LAND,
  DONE
};

class FollowTrajectoryPhotos : public rclcpp::Node
{
public:
  FollowTrajectoryPhotos()
  : Node("follow_trajectory_photos")
  {
    // ---- files ------------------------------------------------------------
    trajectory_csv_ = declare_parameter<std::string>(
      "trajectory_csv", DEFAULT_TRAJECTORY_CSV);
    record_csv_ = declare_parameter<std::string>(
      "record_csv", DEFAULT_RECORD_CSV);

    // ---- tower offset used to turn the local CSV frame into world ENU -----
    tower_east_  = declare_parameter<double>("tower_east", 60.0);
    tower_north_ = declare_parameter<double>("tower_north", 0.0);
    tower_up_    = declare_parameter<double>("tower_up", 0.0);

    // ---- controller -------------------------------------------------------
    startup_altitude_       = declare_parameter<double>("startup_altitude", 5.0);
    return_altitude_        = declare_parameter<double>("return_altitude", 5.0);
    position_gain_          = declare_parameter<double>("position_gain", 0.8);
    vertical_gain_          = declare_parameter<double>("vertical_gain", 0.9);
    max_horizontal_speed_   = declare_parameter<double>("max_horizontal_speed", 6.0);
    max_vertical_speed_     = declare_parameter<double>("max_vertical_speed", 3.0);
    max_tracking_error_     = declare_parameter<double>("max_tracking_error", 3.0);
    arrival_radius_         = declare_parameter<double>("arrival_radius", 1.0);
    altitude_tolerance_     = declare_parameter<double>("altitude_tolerance", 0.5);

    // ---- safety / timeouts ------------------------------------------------
    min_takeoff_height_ = declare_parameter<double>("min_takeoff_height", 0.5);
    takeoff_timeout_    = declare_parameter<double>("takeoff_timeout", 60.0);
    offboard_timeout_   = declare_parameter<double>("offboard_timeout", 15.0);
    climb_timeout_      = declare_parameter<double>("climb_timeout", 60.0);
    transit_timeout_    = declare_parameter<double>("transit_timeout", 120.0);
    return_timeout_     = declare_parameter<double>("return_timeout", 150.0);

    // ---- photo stops ------------------------------------------------------
    photos_directory_ = declare_parameter<std::string>(
      "photos_directory", DEFAULT_PHOTOS_DIR);
    require_camera_            = declare_parameter<bool>("require_camera", true);
    photo_position_tolerance_  = declare_parameter<double>("photo_position_tolerance", 0.75);
    photo_altitude_tolerance_  = declare_parameter<double>("photo_altitude_tolerance", 0.5);
    photo_settle_time_         = declare_parameter<double>("photo_settle_time", 0.8);
    yaw_tolerance_deg_         = declare_parameter<double>("yaw_tolerance_deg", 2.0);
    yaw_gain_                  = declare_parameter<double>("yaw_gain", 2.0);
    max_yaw_rate_dps_          = declare_parameter<double>("max_yaw_rate_dps", 30.0);
    photo_timeout_             = declare_parameter<double>("photo_timeout", 15.0);

    // ---- load the trajectory before doing anything else -------------------
    std::string error;
    if (!trajectory_.load(trajectory_csv_, &error)) {
      load_ok_ = false;
      RCLCPP_ERROR(get_logger(), "trajectory load failed: %s", error.c_str());
    } else {
      load_ok_ = true;
      RCLCPP_INFO(
        get_logger(), "loaded %zu trajectory samples, %.1f s long, from %s",
        trajectory_.points().size(), trajectory_.duration(),
        trajectory_csv_.c_str());

      for (const TrajectoryPoint & point : trajectory_.points()) {
        if (point.take_photo) {
          photo_points_.push_back(point);
        }
      }
      RCLCPP_INFO(get_logger(), "%zu photo stop(s) marked in the trajectory",
                  photo_points_.size());

      if (!require_camera_) {
        RCLCPP_WARN(
          get_logger(),
          "require_camera=false: %zu photo stop(s) will be skipped and the "
          "trajectory flown without stopping",
          photo_points_.size());
        photo_points_.clear();
      }
    }

    if (!recorder_.open(record_csv_, &error)) {
      RCLCPP_WARN(get_logger(), "recording is disabled: %s", error.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "recording to %s", record_csv_.c_str());
    }

    if (!photo_writer_.prepare(photos_directory_, &error)) {
      photo_writer_ok_ = false;
      RCLCPP_ERROR(get_logger(), "photos are disabled: %s", error.c_str());
    } else {
      photo_writer_ok_ = true;
      RCLCPP_INFO(get_logger(), "photos will be written to %s",
                  photos_directory_.c_str());
    }

    // ---- listen to the aircraft (best effort: matches PX4's publishers) ---
    rclcpp::QoS qos(10);
    qos.best_effort();

    flight_status_sub_ = create_subscription<FlightStatus>(
      "/wrapper/psdk_ros2/flight_status", qos,
      [this](const FlightStatus::SharedPtr msg) {
        flight_status_ = msg->flight_status;
        got_telemetry_ = true;
      });

    display_mode_sub_ = create_subscription<DisplayMode>(
      "/wrapper/psdk_ros2/display_mode", qos,
      [this](const DisplayMode::SharedPtr msg) {
        display_mode_ = msg->display_mode;
      });

    height_sub_ = create_subscription<std_msgs::msg::Float32>(
      "/wrapper/psdk_ros2/height_above_ground", qos,
      [this](const std_msgs::msg::Float32::SharedPtr msg) {
        height_ = msg->data;
        got_height_ = true;
      });

    position_sub_ = create_subscription<PositionFused>(
      "/wrapper/psdk_ros2/position_fused", qos,
      [this](const PositionFused::SharedPtr msg) {
        // position_fused is NED (x north, y east, z down).
        actual_east_  = msg->position.y;
        actual_north_ = msg->position.x;
        actual_up_    = -msg->position.z;
        got_position_ = (msg->x_health != 0) && (msg->y_health != 0) &&
                        (msg->z_health != 0);
      });

    attitude_sub_ = create_subscription<geometry_msgs::msg::QuaternionStamped>(
      "/wrapper/psdk_ros2/attitude", qos,
      [this](const geometry_msgs::msg::QuaternionStamped::SharedPtr msg) {
        // The wrapper publishes ENU->FLU, so this yaw is the same convention as
        // the trajectory's yaw_deg: 0 east, +90 north.
        const auto & q = msg->quaternion;
        const double yaw_rad = std::atan2(
          2.0 * (q.w * q.z + q.x * q.y),
          1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        actual_yaw_deg_ = yaw_rad * 180.0 / PI;
        got_attitude_ = true;
      });

    // The payload feed. best_effort matches the wrapper's image publisher, and
    // depth 1 keeps only the newest frame -- stale pictures are useless here.
    rclcpp::QoS image_qos(1);
    image_qos.best_effort();
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      "/wrapper/psdk_ros2/main_camera_stream", image_qos,
      [this](const sensor_msgs::msg::Image::SharedPtr msg) {
        latest_image_ = msg;
        ++image_seq_;
        got_image_ = true;
        image_received_ = std::chrono::steady_clock::now();
      });

    // ---- how we steer the aircraft ---------------------------------------
    rclcpp::QoS command_qos(10);
    command_qos.reliable();
    velocity_pub_ = create_publisher<sensor_msgs::msg::Joy>(
      "/wrapper/psdk_ros2/flight_control_setpoint_ENUvelocity_yawrate", command_qos);

    // ---- commands we can send to the aircraft ----------------------------
    authority_client_ = create_client<Trigger>("/wrapper/psdk_ros2/obtain_ctrl_authority");
    release_client_   = create_client<Trigger>("/wrapper/psdk_ros2/release_ctrl_authority");
    takeoff_client_   = create_client<Trigger>("/wrapper/psdk_ros2/takeoff");
    land_client_      = create_client<Trigger>("/wrapper/psdk_ros2/land");

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / TICK_HZ),
      std::bind(&FollowTrajectoryPhotos::tick, this));
  }

private:
  // ------------------------------------------------------------------
  // helpers
  // ------------------------------------------------------------------

  bool isArmed()  { return flight_status_ != FlightStatus::FLIGHT_STATUS_STOPED; }
  bool isFlying() { return flight_status_ == FlightStatus::FLIGHT_STATUS_ON_AIR; }

  bool weAreSteering()
  {
    return display_mode_ == DisplayMode::DISPLAY_MODE_NAVI_SDK_CTRL;
  }

  bool isComingDown()
  {
    return display_mode_ == DisplayMode::DISPLAY_MODE_AUTO_LANDING ||
           display_mode_ == DisplayMode::DISPLAY_MODE_FORCE_AUTO_LANDING ||
           display_mode_ == DisplayMode::DISPLAY_MODE_NAVI_GO_HOME;
  }

  double secondsInStep() { return ticks_in_step_ / TICK_HZ; }

  // Fold an angle into [-180, 180] so a turn from +179 to -179 is 2 degrees,
  // not 358.
  double wrapDegrees(double angle_deg) const
  {
    return std::remainder(angle_deg, 360.0);
  }

  double yawErrorDeg(double target_deg) const
  {
    return wrapDegrees(target_deg - actual_yaw_deg_);
  }

  // Yaw-rate command that turns the aircraft towards an ENU heading. The
  // proportional term is an ENU-positive (counter-clockwise) rate; multiplying
  // by the sign measured in CALIBRATE_YAW turns it into this setpoint topic's
  // convention.
  double yawRateTowards(double target_yaw_deg) const
  {
    const double ccw_rate = std::clamp(
      yaw_gain_ * yawErrorDeg(target_yaw_deg),
      -max_yaw_rate_dps_, max_yaw_rate_dps_);
    return yaw_rate_sign_ * ccw_rate;
  }

  // Vertical hold against the fused local position. Unlike climbSpeedTo(),
  // which uses height_above_ground for the initial climb, a photo stop has to
  // hold the trajectory's own z coordinate.
  double verticalCommandTo(double target_up) const
  {
    double speed_up = vertical_gain_ * (target_up - actual_up_);
    if (speed_up >  max_vertical_speed_) { speed_up =  max_vertical_speed_; }
    if (speed_up < -max_vertical_speed_) { speed_up = -max_vertical_speed_; }
    return speed_up;
  }

  const char * statusName()
  {
    if (flight_status_ == FlightStatus::FLIGHT_STATUS_STOPED)    { return "STOPPED"; }
    if (flight_status_ == FlightStatus::FLIGHT_STATUS_ON_GROUND) { return "ON_GROUND"; }
    if (flight_status_ == FlightStatus::FLIGHT_STATUS_ON_AIR)    { return "ON_AIR"; }
    return "UNKNOWN";
  }

  const char * stepName()
  {
    switch (step_) {
      case WAIT_FOR_DATA:       { return "WAIT_FOR_DATA"; }
      case GET_AUTHORITY:       { return "GET_AUTHORITY"; }
      case TAKEOFF:             { return "TAKEOFF"; }
      case CLIMB:               { return "CLIMB"; }
      case CALIBRATE_YAW:       { return "CALIBRATE_YAW"; }
      case TRANSIT_TO_START:    { return "TRANSIT_TO_START"; }
      case FOLLOW_TRAJECTORY:   { return "FOLLOW_TRAJECTORY"; }
      case PHOTO_STOP:          { return "PHOTO_STOP"; }
      case RETURN_HOME:         { return "RETURN_HOME"; }
      case LAND:                { return "LAND"; }
      case DONE:                { return "DONE"; }
    }
    return "?";
  }

  void goToStep(Step next)
  {
    step_ = next;
    ticks_in_step_ = 0;
    settled_ticks_ = 0;
  }

  void publishVelocity(double east, double north, double up, double yaw_rate_deg)
  {
    sensor_msgs::msg::Joy joy;
    joy.header.stamp = now();
    joy.axes = {static_cast<float>(east), static_cast<float>(north),
                static_cast<float>(up), static_cast<float>(yaw_rate_deg)};
    velocity_pub_->publish(joy);

    cmd_east_ = east;
    cmd_north_ = north;
    cmd_up_ = up;
  }

  double climbSpeedTo(double target_up)
  {
    double speed_up = vertical_gain_ * (target_up - height_);
    if (speed_up >  max_vertical_speed_) { speed_up =  max_vertical_speed_; }
    if (speed_up < -max_vertical_speed_) { speed_up = -max_vertical_speed_; }
    return speed_up;
  }

  void horizontalCommand(
    double target_east, double target_north,
    double feed_forward_east, double feed_forward_north,
    double & out_east, double & out_north)
  {
    if (!got_position_) {
      out_east = 0.0;
      out_north = 0.0;
      return;
    }

    double v_east  = feed_forward_east  + position_gain_ * (target_east  - actual_east_);
    double v_north = feed_forward_north + position_gain_ * (target_north - actual_north_);

    const double speed = std::hypot(v_east, v_north);
    if (speed > max_horizontal_speed_) {
      const double scale = max_horizontal_speed_ / speed;
      v_east  *= scale;
      v_north *= scale;
    }

    out_east = v_east;
    out_north = v_north;
  }

  void sendCommand(rclcpp::Client<Trigger>::SharedPtr client, const std::string & name)
  {
    if (!client->service_is_ready()) {
      RCLCPP_WARN(get_logger(), "%s is not available -- is the PSDK bridge running?",
                  name.c_str());
      return;
    }

    client->async_send_request(
      std::make_shared<Trigger::Request>(),
      [this, name](rclcpp::Client<Trigger>::SharedFuture future) {
        auto reply = future.get();
        if (reply->success) {
          RCLCPP_INFO(get_logger(), "%s: ok", name.c_str());
        } else {
          RCLCPP_WARN(get_logger(), "%s: refused (%s)", name.c_str(),
                      reply->message.c_str());
        }
      });
  }

  // ------------------------------------------------------------------
  // recording
  // ------------------------------------------------------------------

  void logFollowSummary()
  {
    const double rms = follow_error_samples_ > 0 ?
      std::sqrt(follow_error_sq_sum_ / static_cast<double>(follow_error_samples_)) : 0.0;
    RCLCPP_INFO(get_logger(),
                "tracking error: RMS %.2f m, max %.2f m over %lld samples",
                rms, follow_max_error_, follow_error_samples_);
  }

  double secondsSince(const std::chrono::steady_clock::time_point & start) const
  {
    return std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start).count();
  }

  // Publish a setpoint and write one row describing what it was trying to do.
  void commandAndRecord(
    double east, double north, double up, double yaw_rate_deg,
    const char * phase,
    double ref_t, double ref_east, double ref_north, double ref_up,
    double ref_yaw_deg)
  {
    publishVelocity(east, north, up, yaw_rate_deg);

    if (!record_started_ || !recorder_.isOpen()) {
      return;
    }
    if (step_ == LAND || step_ == DONE) {
      return;
    }

    TrajectoryRecord row;
    row.wall_time_s = secondsSince(record_start_);
    row.mission_time_s =
      (mission_ticks_ - record_start_tick_) / TICK_HZ;
    row.follow_elapsed_s = follow_started_ ?
      (follow_finished_ ? follow_elapsed_at_finish_ : secondsSince(follow_start_)) : 0.0;

    row.phase = phase;
    row.ref_t_s = ref_t;
    row.ref_east_m = ref_east;
    row.ref_north_m = ref_north;
    row.ref_up_m = ref_up;

    row.actual_east_m = actual_east_;
    row.actual_north_m = actual_north_;
    row.actual_up_m = actual_up_;

    row.error_east_m = ref_east - actual_east_;
    row.error_north_m = ref_north - actual_north_;
    row.error_up_m = ref_up - actual_up_;
    row.error_norm_m = std::sqrt(
      row.error_east_m * row.error_east_m +
      row.error_north_m * row.error_north_m +
      row.error_up_m * row.error_up_m);

    row.cmd_east_mps = cmd_east_;
    row.cmd_north_mps = cmd_north_;
    row.cmd_up_mps = cmd_up_;

    row.ref_yaw_deg = ref_yaw_deg;
    row.actual_yaw_deg = actual_yaw_deg_;
    row.cmd_yaw_rate_dps = yaw_rate_deg;

    recorder_.write(row);
  }

  // ------------------------------------------------------------------
  // photo stops
  // ------------------------------------------------------------------

  void beginPhotoStop()
  {
    photo_point_ = photo_points_[next_photo_];
    photo_settled_ticks_ = 0;
    photo_capture_armed_ = false;
    photo_capture_seq_ = image_seq_;

    RCLCPP_INFO(
      get_logger(),
      "photo %d: stopping at t=%.2f s (%.1f, %.1f, %.1f), aiming yaw %.1f deg",
      photo_point_.photo_number, photo_point_.t_s,
      tower_east_ + photo_point_.x_m,
      tower_north_ + photo_point_.y_m,
      tower_up_ + photo_point_.z_m,
      photo_point_.yaw_deg);

    goToStep(PHOTO_STOP);
  }

  bool saveLatestPhoto()
  {
    if (!latest_image_) {
      RCLCPP_WARN(get_logger(),
                  "photo %d: no frame has arrived on main_camera_stream",
                  photo_point_.photo_number);
      return false;
    }

    const int number = photo_point_.photo_number > 0 ?
      photo_point_.photo_number : static_cast<int>(next_photo_) + 1;

    std::string path;
    std::string error;
    if (!photo_writer_.save(number, *latest_image_, &path, &error)) {
      RCLCPP_ERROR(get_logger(), "photo %d: %s", number, error.c_str());
      return false;
    }

    RCLCPP_INFO(
      get_logger(), "photo %d saved: %s (%ux%u %s)", number, path.c_str(),
      latest_image_->width, latest_image_->height,
      latest_image_->encoding.c_str());
    return true;
  }

  void finishPhotoStop(bool captured)
  {
    if (captured) {
      ++photos_saved_;
    } else {
      ++photos_skipped_;
    }

    ++next_photo_;
    if (next_photo_ >= photo_points_.size()) {
      RCLCPP_INFO(get_logger(), "all photo stops processed; continuing to the end");
    }

    // The trajectory clock was frozen while aiming. Step just past the photo
    // sample so the next FOLLOW tick samples the path after it.
    const double last_t = trajectory_.points().back().t_s;
    traj_time_ = std::min(last_t, photo_point_.t_s + 1.0 / TICK_HZ);
    goToStep(FOLLOW_TRAJECTORY);
  }

  // ------------------------------------------------------------------
  // the flight sequence -- runs 20 times per second
  // ------------------------------------------------------------------
  void tick()
  {
    ++mission_ticks_;
    ++ticks_in_step_;

    if (ticks_in_step_ % static_cast<int>(TICK_HZ) == 0) {
      RCLCPP_INFO(
        get_logger(),
        "[%s %.0fs] status=%s mode=%s height=%.1f m pos=(%.1f, %.1f, %.1f)",
        stepName(), secondsInStep(), statusName(),
        weAreSteering() ? "SDK_CTRL" : "not-offboard", height_,
        actual_east_, actual_north_, actual_up_);
    }

    if (!load_ok_) {
      RCLCPP_ERROR(get_logger(), "no trajectory loaded, shutting down");
      recorder_.close();
      rclcpp::shutdown();
      return;
    }

    if (!photo_writer_ok_) {
      RCLCPP_ERROR(get_logger(), "photos directory is unavailable, shutting down");
      recorder_.close();
      rclcpp::shutdown();
      return;
    }

    switch (step_) {

      case WAIT_FOR_DATA: {
        // A heading is only needed when there is a photo to aim at, but it is
        // needed even when the camera is optional: CALIBRATE_YAW turns the
        // aircraft once to learn the setpoint sign.
        const bool need_heading = !photo_points_.empty();
        const bool heading_ready = !need_heading || got_attitude_;
        const bool camera_ready =
          !need_heading || !require_camera_ || got_image_;

        if (got_telemetry_ && got_position_ && got_height_ &&
            heading_ready && camera_ready)
        {
          RCLCPP_INFO(get_logger(), "telemetry is flowing, starting");
          goToStep(GET_AUTHORITY);
        } else if (ticks_in_step_ % 100 == 0) {
          if (!got_telemetry_ || !got_position_ || !got_height_) {
            RCLCPP_WARN(get_logger(),
                        "waiting for flight_status, position_fused and "
                        "height_above_ground");
          } else if (!got_attitude_) {
            RCLCPP_WARN(get_logger(),
                        "waiting for attitude -- the project must be started "
                        "from walker so the bridge serves it");
          } else {
            RCLCPP_WARN(get_logger(),
                        "waiting for main_camera_stream -- enable the payload "
                        "camera (CAMERAS=payload)");
          }
        }
        break;
      }

      case GET_AUTHORITY:
        if (ticks_in_step_ == 1) {
          sendCommand(authority_client_, "obtain_ctrl_authority");
        }
        if (secondsInStep() >= 2.0) {
          goToStep(TAKEOFF);
          sendCommand(takeoff_client_, "takeoff");
        }
        break;

      // No setpoints during the automatic climb.
      case TAKEOFF:
        if (isFlying() && height_ >= min_takeoff_height_ &&
            display_mode_ != DisplayMode::DISPLAY_MODE_AUTO_TAKEOFF &&
            secondsInStep() > 5.0)
        {
          RCLCPP_INFO(get_logger(),
                      "automatic takeoff finished at %.2f m, climbing to %.1f m",
                      height_, startup_altitude_);
          record_start_ = std::chrono::steady_clock::now();
          record_start_tick_ = mission_ticks_;
          record_started_ = true;
          goToStep(CLIMB);
        } else if (secondsInStep() >= takeoff_timeout_) {
          RCLCPP_ERROR(get_logger(),
                       "only %.2f m after %.0f s, landing", height_, takeoff_timeout_);
          goToStep(LAND);
        } else if (!isArmed() && ticks_in_step_ % 100 == 0) {
          sendCommand(takeoff_client_, "takeoff");
        }
        break;

      case CLIMB: {
        double v_east = 0.0;
        double v_north = 0.0;
        horizontalCommand(actual_east_, actual_north_, 0.0, 0.0, v_east, v_north);
        const double v_up = climbSpeedTo(startup_altitude_);

        commandAndRecord(
          v_east, v_north, v_up, 0.0, "CLIMB",
          0.0, actual_east_, actual_north_, startup_altitude_,
          NO_HEADING_REFERENCE);

        if (std::fabs(startup_altitude_ - height_) <= altitude_tolerance_) {
          ++settled_ticks_;
        } else {
          settled_ticks_ = 0;
        }

        if (weAreSteering() && settled_ticks_ >= 2 * static_cast<int>(TICK_HZ)) {
          RCLCPP_INFO(get_logger(),
                      "at %.1f m; measuring the yaw-rate direction",
                      height_);
          goToStep(CALIBRATE_YAW);
        } else if (!weAreSteering() && secondsInStep() >= offboard_timeout_) {
          RCLCPP_ERROR(get_logger(),
                       "PX4 never switched to SDK_CTRL after %.0f s, landing",
                       offboard_timeout_);
          goToStep(LAND);
        } else if (secondsInStep() >= climb_timeout_) {
          RCLCPP_WARN(get_logger(),
                      "did not settle at %.1f m in %.0f s (now %.1f m); continuing",
                      startup_altitude_, climb_timeout_, height_);
          goToStep(CALIBRATE_YAW);
        }
        break;
      }

      // One short, deliberate turn at the hover altitude, to learn which sign
      // of the yaw-rate axis turns the aircraft towards increasing ENU
      // heading. Every later heading command uses the measured sign, so the
      // mission aims at the planner's yaw_deg correctly whether the setpoint
      // topic is read as ENU or as DJI's clockwise-from-north.
      case CALIBRATE_YAW: {
        if (ticks_in_step_ == 0) {
          yaw_calibration_start_deg_ = actual_yaw_deg_;
        }

        double v_east = 0.0;
        double v_north = 0.0;
        horizontalCommand(
          actual_east_, actual_north_, 0.0, 0.0, v_east, v_north);
        const double v_up = verticalCommandTo(startup_altitude_);

        const int burst_ticks =
          static_cast<int>(YAW_CALIBRATION_BURST_S * TICK_HZ);
        const double yaw_rate = ticks_in_step_ < burst_ticks ?
          YAW_CALIBRATION_RATE_DPS : 0.0;

        commandAndRecord(
          v_east, v_north, v_up, yaw_rate, "CALIBRATE",
          trajectory_.points().front().t_s,
          actual_east_, actual_north_, actual_up_,
          NO_HEADING_REFERENCE);

        if (secondsInStep() >=
            YAW_CALIBRATION_BURST_S + YAW_CALIBRATION_SETTLE_S)
        {
          const double turned =
            wrapDegrees(actual_yaw_deg_ - yaw_calibration_start_deg_);

          if (turned > YAW_CALIBRATION_MIN_TURN_DEG) {
            yaw_rate_sign_ = 1.0;
          } else if (turned < -YAW_CALIBRATION_MIN_TURN_DEG) {
            yaw_rate_sign_ = -1.0;
          } else {
            RCLCPP_WARN(
              get_logger(),
              "yaw-rate direction could not be measured (%.2f deg after a "
              "%.1f dps burst); keeping the default %.0f",
              turned, YAW_CALIBRATION_RATE_DPS, yaw_rate_sign_);
          }

          RCLCPP_INFO(
            get_logger(),
            "yaw-rate direction: +%.1f dps turned the nose %+.2f deg, so a "
            "positive axis is %s; using sign %+.0f",
            YAW_CALIBRATION_RATE_DPS, turned,
            yaw_rate_sign_ > 0.0 ? "counter-clockwise (ENU)" :
                                   "clockwise (DJI/NED)",
            yaw_rate_sign_);

          goToStep(TRANSIT_TO_START);
        }
        break;
      }

      // Fly to the first sample of the trajectory. The sample's z is the
      // altitude the path expects, so the transit is a full 3-D move.
      case TRANSIT_TO_START: {
        const TrajectoryPoint & first = trajectory_.points().front();
        const double target_east  = tower_east_  + first.x_m;
        const double target_north = tower_north_ + first.y_m;
        const double target_up    = tower_up_    + first.z_m;

        double v_east = 0.0;
        double v_north = 0.0;
        horizontalCommand(target_east, target_north, 0.0, 0.0, v_east, v_north);
        const double v_up = climbSpeedTo(target_up);

        commandAndRecord(
          v_east, v_north, v_up, 0.0, "TRANSIT",
          first.t_s, target_east, target_north, target_up,
          NO_HEADING_REFERENCE);

        const double horizontal_error =
          std::hypot(target_east - actual_east_, target_north - actual_north_);
        const double vertical_error = std::fabs(target_up - actual_up_);
        const bool arrived = horizontal_error <= arrival_radius_ &&
                             vertical_error <= altitude_tolerance_;

        if (arrived) {
          RCLCPP_INFO(get_logger(),
                      "at the first trajectory point (%.1f, %.1f, %.1f), "
                      "starting the trajectory",
                      actual_east_, actual_north_, actual_up_);
          follow_start_ = std::chrono::steady_clock::now();
          follow_started_ = true;
          follow_finished_ = false;
          traj_time_ = first.t_s;
          end_reached_logged_ = false;
          final_hold_ticks_ = 0;
          follow_error_sq_sum_ = 0.0;
          follow_error_samples_ = 0;
          follow_max_error_ = 0.0;
          goToStep(FOLLOW_TRAJECTORY);
        } else if (secondsInStep() >= transit_timeout_) {
          RCLCPP_ERROR(get_logger(),
                       "could not reach the first trajectory point in %.0f s "
                       "(off by %.1f m horizontally, %.1f m vertically); landing",
                       transit_timeout_, horizontal_error, vertical_error);
          goToStep(LAND);
        }
        break;
      }

      // The actual trajectory. Reference is sampled by time; the command is
      // feed-forward plus position feedback.
      case FOLLOW_TRAJECTORY: {
        const double dt = 1.0 / TICK_HZ;
        const double last_t = trajectory_.points().back().t_s;

        // Stop on the sample that asks for a photo. The clock is frozen until
        // PHOTO_STOP has aimed the aircraft and captured a frame.
        if (next_photo_ < photo_points_.size() &&
            traj_time_ + 1e-9 >= photo_points_[next_photo_].t_s)
        {
          beginPhotoStop();
          break;
        }

        const TrajectoryPoint ref = trajectory_.sample(traj_time_);

        const double target_east  = tower_east_  + ref.x_m;
        const double target_north = tower_north_ + ref.y_m;
        const double target_up    = tower_up_    + ref.z_m;

        const double err_east  = target_east  - actual_east_;
        const double err_north = target_north - actual_north_;
        const double err_up    = target_up    - actual_up_;
        const double err_norm = std::sqrt(
          err_east * err_east + err_north * err_north + err_up * err_up);

        follow_error_sq_sum_ += err_norm * err_norm;
        ++follow_error_samples_;
        follow_max_error_ = std::max(follow_max_error_, err_norm);

        double v_east = 0.0;
        double v_north = 0.0;
        horizontalCommand(target_east, target_north,
                          ref.vx_mps, ref.vy_mps, v_east, v_north);

        double v_up = ref.vz_mps + vertical_gain_ * err_up;
        v_up = std::clamp(v_up, -max_vertical_speed_, max_vertical_speed_);

        commandAndRecord(
          v_east, v_north, v_up, yaw_rate_sign_ * ref.yaw_rate_dps, "FOLLOW",
          traj_time_, target_east, target_north, target_up, ref.yaw_deg);

        if (traj_time_ < last_t) {
          // Do not run the reference away from an aircraft that is behind.
          // Full rate when tracking well, half rate while catching up.
          const double rate = err_norm <= max_tracking_error_ ? 1.0 : 0.5;
          traj_time_ = std::min(last_t, traj_time_ + dt * rate);
        } else {
          if (!end_reached_logged_) {
            RCLCPP_INFO(get_logger(),
                        "reference reached its last sample; holding it until the "
                        "aircraft arrives (error %.2f m)",
                        err_norm);
            end_reached_logged_ = true;
          }

          if (err_norm <= arrival_radius_) {
            follow_elapsed_at_finish_ = secondsSince(follow_start_);
            follow_finished_ = true;
            RCLCPP_INFO(get_logger(),
                        "trajectory finished in %.1f s of flight time, returning home",
                        follow_elapsed_at_finish_);
            logFollowSummary();
            goToStep(RETURN_HOME);
          } else if (++final_hold_ticks_ >= static_cast<int>(15 * TICK_HZ)) {
            follow_elapsed_at_finish_ = secondsSince(follow_start_);
            follow_finished_ = true;
            RCLCPP_WARN(get_logger(),
                        "still %.1f m from the last point after 15 s; returning home",
                        err_norm);
            logFollowSummary();
            goToStep(RETURN_HOME);
          }
        }

        if (secondsInStep() > (trajectory_.duration() * 1.5 + 60.0)) {
          RCLCPP_ERROR(get_logger(),
                       "trajectory overran its safety timeout, landing");
          follow_elapsed_at_finish_ = secondsSince(follow_start_);
          follow_finished_ = true;
          logFollowSummary();
          goToStep(LAND);
        }
        break;
      }

      // Hold the photo point, turn to the planner's yaw for that shot, and
      // save the next frame that arrives once position and heading have
      // settled.
      case PHOTO_STOP: {
        const double target_east  = tower_east_  + photo_point_.x_m;
        const double target_north = tower_north_ + photo_point_.y_m;
        const double target_up    = tower_up_    + photo_point_.z_m;

        const double horizontal_error =
          std::hypot(target_east - actual_east_, target_north - actual_north_);
        const double vertical_error = std::fabs(target_up - actual_up_);
        const double yaw_error = yawErrorDeg(photo_point_.yaw_deg);

        double v_east = 0.0;
        double v_north = 0.0;
        horizontalCommand(target_east, target_north, 0.0, 0.0, v_east, v_north);

        const double v_up = verticalCommandTo(target_up);
        const double yaw_rate = yawRateTowards(photo_point_.yaw_deg);

        commandAndRecord(
          v_east, v_north, v_up, yaw_rate, "PHOTO",
          photo_point_.t_s, target_east, target_north, target_up,
          photo_point_.yaw_deg);

        const bool aligned =
          horizontal_error <= photo_position_tolerance_ &&
          vertical_error <= photo_altitude_tolerance_ &&
          std::fabs(yaw_error) <= yaw_tolerance_deg_ &&
          got_image_;

        if (aligned) {
          ++photo_settled_ticks_;
        } else {
          photo_settled_ticks_ = 0;
          photo_capture_armed_ = false;
        }

        const int settle_ticks = std::max(
          1, static_cast<int>(photo_settle_time_ * TICK_HZ));

        if (photo_settled_ticks_ >= settle_ticks) {
          if (!photo_capture_armed_) {
            photo_capture_armed_ = true;
            photo_capture_seq_ = image_seq_;
            RCLCPP_INFO(
              get_logger(),
              "photo %d: aligned (%.2f m horizontal, %.2f m vertical, "
              "%.1f deg yaw error), waiting for a fresh frame",
              photo_point_.photo_number, horizontal_error, vertical_error,
              yaw_error);
          }

          // image_seq_ only moves in the camera callback, so this ignores the
          // frame that was already in hand while the aircraft was still
          // turning.
          if (image_seq_ > photo_capture_seq_) {
            const bool saved = saveLatestPhoto();
            finishPhotoStop(saved);
            break;
          }
        }

        if (secondsInStep() >= photo_timeout_) {
          const double image_age =
            got_image_ ? secondsSince(image_received_) : -1.0;
          RCLCPP_WARN(
            get_logger(),
            "photo %d timed out after %.0f s "
            "(%.2f m horizontal, %.2f m vertical, %.1f deg yaw error, "
            "last image %.1f s ago); skipping",
            photo_point_.photo_number, photo_timeout_,
            horizontal_error, vertical_error, yaw_error, image_age);
          finishPhotoStop(false);
        }
        break;
      }

      // Return to the launch point, at a safe altitude, then land there.
      case RETURN_HOME: {
        double v_east = 0.0;
        double v_north = 0.0;
        horizontalCommand(0.0, 0.0, 0.0, 0.0, v_east, v_north);
        const double v_up = climbSpeedTo(return_altitude_);

        commandAndRecord(
          v_east, v_north, v_up, 0.0, "RETURN",
          trajectory_.points().back().t_s,
          0.0, 0.0, return_altitude_, NO_HEADING_REFERENCE);

        const bool home = std::hypot(actual_east_, actual_north_) <= arrival_radius_ &&
                          std::fabs(return_altitude_ - height_) <= altitude_tolerance_;

        if (home) {
          RCLCPP_INFO(get_logger(), "home again, landing");
          goToStep(LAND);
        } else if (secondsInStep() >= return_timeout_) {
          RCLCPP_WARN(get_logger(),
                      "return took longer than %.0f s (still at %.1f, %.1f); landing",
                      return_timeout_, actual_east_, actual_north_);
          goToStep(LAND);
        }
        break;
      }

      case LAND:
        if (secondsInStep() < 2.0) {
          publishVelocity(0.0, 0.0, 0.0, 0.0);
        } else if (!isArmed() && secondsInStep() > 4.0) {
          RCLCPP_INFO(get_logger(), "landed and disarmed");
          sendCommand(release_client_, "release_ctrl_authority");
          goToStep(DONE);
        } else if (!isComingDown() && ticks_in_step_ % 100 == 1) {
          sendCommand(land_client_, "land");
        }
        break;

      case DONE:
        if (ticks_in_step_ == 1) {
          recorder_.close();
          RCLCPP_INFO(get_logger(),
                      "trajectory reference: %.1f s; flight time following it: %.1f s",
                      trajectory_.duration(), follow_elapsed_at_finish_);
          RCLCPP_INFO(get_logger(), "photos: %d saved, %d skipped, in %s",
                      photos_saved_, photos_skipped_, photos_directory_.c_str());
          RCLCPP_INFO(get_logger(), "recording written to %s", record_csv_.c_str());
          RCLCPP_INFO(get_logger(), "flight finished, shutting down");
          rclcpp::shutdown();
        }
        break;
    }
  }

  // ---- files and tower offset ----
  std::string trajectory_csv_;
  std::string record_csv_;
  std::string photos_directory_;
  double tower_east_  = 60.0;
  double tower_north_ = 0.0;
  double tower_up_    = 0.0;
  bool load_ok_ = false;
  bool photo_writer_ok_ = false;
  Trajectory trajectory_;
  TrajectoryRecorder recorder_;
  PhotoWriter photo_writer_;

  // ---- controller ----
  double startup_altitude_     = 5.0;
  double return_altitude_      = 5.0;
  double position_gain_        = 0.8;
  double vertical_gain_        = 0.9;
  double max_horizontal_speed_ = 6.0;
  double max_vertical_speed_   = 3.0;
  double max_tracking_error_   = 3.0;
  double arrival_radius_       = 1.0;
  double altitude_tolerance_   = 0.5;

  // ---- safety / timeouts ----
  double min_takeoff_height_ = 0.5;
  double takeoff_timeout_    = 60.0;
  double offboard_timeout_   = 15.0;
  double climb_timeout_      = 60.0;
  double transit_timeout_    = 120.0;
  double return_timeout_     = 150.0;

  // ---- photo stops ----
  bool require_camera_ = true;
  double photo_position_tolerance_ = 0.75;
  double photo_altitude_tolerance_ = 0.5;
  double photo_settle_time_        = 0.8;
  double yaw_tolerance_deg_        = 2.0;
  double yaw_gain_                 = 2.0;
  double max_yaw_rate_dps_         = 30.0;
  double photo_timeout_            = 15.0;

  // ---- ROS stuff ----
  rclcpp::Subscription<FlightStatus>::SharedPtr flight_status_sub_;
  rclcpp::Subscription<DisplayMode>::SharedPtr display_mode_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr height_sub_;
  rclcpp::Subscription<PositionFused>::SharedPtr position_sub_;
  rclcpp::Subscription<geometry_msgs::msg::QuaternionStamped>::SharedPtr attitude_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr velocity_pub_;
  rclcpp::Client<Trigger>::SharedPtr authority_client_;
  rclcpp::Client<Trigger>::SharedPtr release_client_;
  rclcpp::Client<Trigger>::SharedPtr takeoff_client_;
  rclcpp::Client<Trigger>::SharedPtr land_client_;
  rclcpp::TimerBase::SharedPtr timer_;

  // ---- what the aircraft is doing ----
  uint8_t flight_status_ = FlightStatus::FLIGHT_STATUS_STOPED;
  uint8_t display_mode_  = DisplayMode::DISPLAY_MODE_MANUAL_CTRL;
  float height_ = 0.0f;
  bool got_telemetry_ = false;
  bool got_height_ = false;
  bool got_position_ = false;
  bool got_attitude_ = false;
  bool got_image_ = false;
  double actual_yaw_deg_ = 0.0;

  // ---- position_fused converted from NED to ENU ----
  double actual_east_  = 0.0;
  double actual_north_ = 0.0;
  double actual_up_    = 0.0;

  // ---- newest main_camera_stream frame ----
  sensor_msgs::msg::Image::SharedPtr latest_image_;
  long long image_seq_ = 0;
  std::chrono::steady_clock::time_point image_received_;

  // ---- last command, mirrored into the recording ----
  double cmd_east_  = 0.0;
  double cmd_north_ = 0.0;
  double cmd_up_    = 0.0;

  // ---- time / recording state ----
  long long mission_ticks_ = 0;
  long long record_start_tick_ = 0;
  bool record_started_ = false;
  std::chrono::steady_clock::time_point record_start_;
  std::chrono::steady_clock::time_point follow_start_;
  bool follow_started_ = false;
  bool follow_finished_ = false;
  double follow_elapsed_at_finish_ = 0.0;

  // ---- trajectory progress ----
  double traj_time_ = 0.0;
  bool end_reached_logged_ = false;
  int final_hold_ticks_ = 0;
  double follow_error_sq_sum_ = 0.0;
  long long follow_error_samples_ = 0;
  double follow_max_error_ = 0.0;

  // ---- photo stops ----
  std::vector<TrajectoryPoint> photo_points_;
  std::size_t next_photo_ = 0;
  TrajectoryPoint photo_point_;
  int photo_settled_ticks_ = 0;
  bool photo_capture_armed_ = false;
  long long photo_capture_seq_ = 0;
  int photos_saved_ = 0;
  int photos_skipped_ = 0;

  // ---- yaw-rate direction ----
  // -1 matches the bridge's default reading of axis 3 (DJI/NED: positive turns
  // clockwise, towards decreasing ENU heading). CALIBRATE_YAW replaces it with
  // the measured value before any heading command matters.
  double yaw_rate_sign_ = -1.0;
  double yaw_calibration_start_deg_ = 0.0;

  // ---- where we are in the sequence ----
  Step step_ = WAIT_FOR_DATA;
  int ticks_in_step_ = 0;
  int settled_ticks_ = 0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FollowTrajectoryPhotos>());
  rclcpp::shutdown();
  return 0;
}
