// ============================================================================
// follow_trajectory
//
// Fly the timed inspection trajectory in
//     projects/follow_trajectory/trajectory/trajectory.csv
// and record how well the aircraft followed it.
//
// THE CSV
// -------
// The file is the output of the Python trajectory planner. Only these columns
// are used (see trajectory_parser.cpp):
//
//     t_s          time since the start of the trajectory, seconds
//     x_m,y_m,z_m  position in the local tower frame: x east, y north, z up
//     vx_mps...    velocity feed-forward in the same frame
//     yaw_deg      heading from +x towards +y
//     yaw_rate_dps yaw-rate feed-forward, DEGREES per second
//
// The tower frame's origin is the base centre of tower_1. worlds/powerline.sdf
// puts tower_1 at ENU (60, 0, 0), so a CSV point becomes
//
//     world = (tower_east + x_m, tower_north + y_m, tower_up + z_m)
//
// Both the tower offset and the CSV path are command-line parameters, so the
// same project can fly another tower by changing tower_east.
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
// RECORDING
// ---------
// trajectory_recorder.cpp writes one row per 20 Hz tick from the end of
// takeoff until the start of landing:
//
//     time, phase, reference position/time, measured position,
//     tracking error, velocity command
//
// The final log line reports how long the trajectory actually took. The CSV is
// written to records/follow_trajectory_record.csv by default, which is inside
// the project directory and therefore visible on the host through walker's
// project mount.
// ============================================================================

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <psdk_interfaces/msg/display_mode.hpp>
#include <psdk_interfaces/msg/flight_status.hpp>
#include <psdk_interfaces/msg/position_fused.hpp>

#include "trajectory_parser.hpp"
#include "trajectory_recorder.hpp"

#ifndef DEFAULT_TRAJECTORY_CSV
#define DEFAULT_TRAJECTORY_CSV "trajectory/trajectory.csv"
#endif

#ifndef DEFAULT_RECORD_CSV
#define DEFAULT_RECORD_CSV "records/follow_trajectory_record.csv"
#endif

using namespace std::chrono_literals;
using psdk_interfaces::msg::DisplayMode;
using psdk_interfaces::msg::FlightStatus;
using psdk_interfaces::msg::PositionFused;
using std_srvs::srv::Trigger;

const double TICK_HZ = 20.0;

enum Step
{
  WAIT_FOR_DATA,
  GET_AUTHORITY,
  TAKEOFF,
  CLIMB,
  TRANSIT_TO_START,
  FOLLOW_TRAJECTORY,
  RETURN_HOME,
  LAND,
  DONE
};

class FollowTrajectory : public rclcpp::Node
{
public:
  FollowTrajectory()
  : Node("follow_trajectory")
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
    }

    if (!recorder_.open(record_csv_, &error)) {
      RCLCPP_WARN(get_logger(), "recording is disabled: %s", error.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "recording to %s", record_csv_.c_str());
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
      std::bind(&FollowTrajectory::tick, this));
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
      case TRANSIT_TO_START:    { return "TRANSIT_TO_START"; }
      case FOLLOW_TRAJECTORY:   { return "FOLLOW_TRAJECTORY"; }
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
    double ref_t, double ref_east, double ref_north, double ref_up)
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

    recorder_.write(row);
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

    switch (step_) {

      case WAIT_FOR_DATA:
        if (got_telemetry_ && got_position_ && got_height_) {
          RCLCPP_INFO(get_logger(), "telemetry is flowing, starting");
          goToStep(GET_AUTHORITY);
        } else if (ticks_in_step_ % 100 == 0) {
          RCLCPP_WARN(get_logger(),
                      "waiting for flight_status, position_fused and height_above_ground");
        }
        break;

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
          0.0, actual_east_, actual_north_, startup_altitude_);

        if (std::fabs(startup_altitude_ - height_) <= altitude_tolerance_) {
          ++settled_ticks_;
        } else {
          settled_ticks_ = 0;
        }

        if (weAreSteering() && settled_ticks_ >= 2 * static_cast<int>(TICK_HZ)) {
          RCLCPP_INFO(get_logger(),
                      "at %.1f m; transiting to the first trajectory point",
                      height_);
          goToStep(TRANSIT_TO_START);
        } else if (!weAreSteering() && secondsInStep() >= offboard_timeout_) {
          RCLCPP_ERROR(get_logger(),
                       "PX4 never switched to SDK_CTRL after %.0f s, landing",
                       offboard_timeout_);
          goToStep(LAND);
        } else if (secondsInStep() >= climb_timeout_) {
          RCLCPP_WARN(get_logger(),
                      "did not settle at %.1f m in %.0f s (now %.1f m); continuing",
                      startup_altitude_, climb_timeout_, height_);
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
          first.t_s, target_east, target_north, target_up);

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
          v_east, v_north, v_up, ref.yaw_rate_dps, "FOLLOW",
          traj_time_, target_east, target_north, target_up);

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

      // Return to the launch point, at a safe altitude, then land there.
      case RETURN_HOME: {
        double v_east = 0.0;
        double v_north = 0.0;
        horizontalCommand(0.0, 0.0, 0.0, 0.0, v_east, v_north);
        const double v_up = climbSpeedTo(return_altitude_);

        commandAndRecord(
          v_east, v_north, v_up, 0.0, "RETURN",
          trajectory_.points().back().t_s,
          0.0, 0.0, return_altitude_);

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
  double tower_east_  = 60.0;
  double tower_north_ = 0.0;
  double tower_up_    = 0.0;
  bool load_ok_ = false;
  Trajectory trajectory_;
  TrajectoryRecorder recorder_;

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

  // ---- ROS stuff ----
  rclcpp::Subscription<FlightStatus>::SharedPtr flight_status_sub_;
  rclcpp::Subscription<DisplayMode>::SharedPtr display_mode_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr height_sub_;
  rclcpp::Subscription<PositionFused>::SharedPtr position_sub_;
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

  // ---- position_fused converted from NED to ENU ----
  double actual_east_  = 0.0;
  double actual_north_ = 0.0;
  double actual_up_    = 0.0;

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

  // ---- where we are in the sequence ----
  Step step_ = WAIT_FOR_DATA;
  int ticks_in_step_ = 0;
  int settled_ticks_ = 0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FollowTrajectory>());
  rclcpp::shutdown();
  return 0;
}
