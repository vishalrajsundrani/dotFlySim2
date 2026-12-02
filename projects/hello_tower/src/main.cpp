// ============================================================================
// hello_tower
//
// A complete autonomous sortie, written in the same shape as
// projects/demo_orbit_mission:
//
//   1. wait for telemetry from the PSDK wrapper
//   2. obtain control authority
//   3. take off (the takeoff service arms the aircraft itself -- we never call
//      turn_on_motors)
//   4. climb to our own altitude (the automatic takeoff stops near 1.2 m)
//   5. fly east to the first tower of the powerline world
//   6. fly one complete circle around it
//   7. fly back to the launch point
//   8. land, release authority, exit
//
// THE TOWER
// ---------
// worlds/powerline.sdf places five hv_tower_220kv models on y = 0:
//
//     tower_1  x =  60 m
//     tower_2  x = 260 m
//     tower_3  x = 460 m
//     tower_4  x = 660 m
//     tower_5  x = 860 m
//
// so the first tower's base centre is at ENU (60, 0, 0). The drone spawns at
// the origin. The orbit is flown at 12 m altitude with a 15 m radius. That is
// below every conductor on this tower (the lowest attachment is at 17.6 m), so
// the circle stays clear of the spans, and 12 m is narrow body, not cross-arm
// height, leaving more than 10 m of lateral clearance as well.
//
// EVERYTHING IS VELOCITY DRIVEN
// -----------------------------
// The command topic is
//
//     /wrapper/psdk_ros2/flight_control_setpoint_ENUvelocity_yawrate
//
// a sensor_msgs/Joy carrying
//
//     axes = [v_east, v_north, v_up, yaw_rate_deg]   (m/s, m/s, m/s, deg/s)
//
// in the ground frame. The yaw-rate unit really is DEGREES per second in this
// bridge, despite what the wrapper documentation says (see CPP_DESIGN.md).
//
// Position feedback comes from /wrapper/psdk_ros2/position_fused. That message
// is PX4's fused local position (NED), which in this simulator is computed from
// Gazebo physics. We convert it to ENU as east = y_ned, north = x_ned,
// up = -z_ned. No /fmu or /drone topic is read, so the binary stays portable.
//
// The timer ticks at 20 Hz because PX4 leaves OFFBOARD when setpoints stop
// arriving. All timing is counted in ticks, not wall-clock seconds.
// ============================================================================

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <psdk_interfaces/msg/display_mode.hpp>
#include <psdk_interfaces/msg/flight_status.hpp>
#include <psdk_interfaces/msg/position_fused.hpp>

using namespace std::chrono_literals;
using psdk_interfaces::msg::DisplayMode;
using psdk_interfaces::msg::FlightStatus;
using psdk_interfaces::msg::PositionFused;
using std_srvs::srv::Trigger;

const double TICK_HZ = 20.0;
const double TWO_PI = 2.0 * M_PI;

enum Step
{
  WAIT_FOR_DATA,
  GET_AUTHORITY,
  TAKEOFF,
  CLIMB,
  TRANSIT_TO_TOWER,
  ORBIT_TOWER,
  RETURN_HOME,
  LAND,
  DONE
};

class HelloTower : public rclcpp::Node
{
public:
  HelloTower()
  : Node("hello_tower")
  {
    // ---- mission geometry, all changeable from the command line ----------
    tower_east_          = declare_parameter<double>("tower_east", 60.0);
    tower_north_         = declare_parameter<double>("tower_north", 0.0);
    orbit_radius_        = declare_parameter<double>("orbit_radius", 15.0);
    orbit_altitude_      = declare_parameter<double>("orbit_altitude", 12.0);
    cruise_speed_        = declare_parameter<double>("cruise_speed", 4.0);
    yaw_rate_dps_        = declare_parameter<double>("yaw_rate_dps", 15.0);

    // ---- controller limits ------------------------------------------------
    altitude_tolerance_      = declare_parameter<double>("altitude_tolerance", 0.4);
    arrival_radius_          = declare_parameter<double>("arrival_radius", 1.0);
    position_gain_           = declare_parameter<double>("position_gain", 0.8);
    max_horizontal_speed_    = declare_parameter<double>("max_horizontal_speed", 5.0);
    max_climb_speed_         = declare_parameter<double>("max_climb_speed", 1.5);
    climb_gain_              = declare_parameter<double>("climb_gain", 0.8);
    min_orbit_clearance_     = declare_parameter<double>("min_orbit_clearance", 10.0);

    // ---- safety / timeouts ------------------------------------------------
    min_takeoff_height_ = declare_parameter<double>("min_takeoff_height", 0.5);
    takeoff_timeout_    = declare_parameter<double>("takeoff_timeout", 60.0);
    offboard_timeout_   = declare_parameter<double>("offboard_timeout", 15.0);
    climb_timeout_      = declare_parameter<double>("climb_timeout", 60.0);
    transit_timeout_    = declare_parameter<double>("transit_timeout", 90.0);
    orbit_timeout_      = declare_parameter<double>("orbit_timeout", 90.0);
    return_timeout_     = declare_parameter<double>("return_timeout", 120.0);

    if (orbit_radius_ <= 0.0) {
      RCLCPP_WARN(get_logger(), "orbit_radius must be positive; using 15 m");
      orbit_radius_ = 15.0;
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
        // position_fused is NED (x north, y east, z down). Convert it to the
        // ENU frame the velocity setpoint uses.
        actual_east_  = msg->position.y;
        actual_north_ = msg->position.x;
        actual_up_    = -msg->position.z;
        position_fresh_ = true;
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
      std::bind(&HelloTower::tick, this));

    RCLCPP_INFO(
      get_logger(),
      "started: tower_1 at (%.0f, %.0f), orbit radius %.0f m at %.0f m, "
      "cruise %.1f m/s",
      tower_east_, tower_north_, orbit_radius_, orbit_altitude_, cruise_speed_);
  }

private:
  // ------------------------------------------------------------------
  // small helpers -- same shape as the reference mission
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
      case WAIT_FOR_DATA:     { return "WAIT_FOR_DATA"; }
      case GET_AUTHORITY:     { return "GET_AUTHORITY"; }
      case TAKEOFF:           { return "TAKEOFF"; }
      case CLIMB:             { return "CLIMB"; }
      case TRANSIT_TO_TOWER:  { return "TRANSIT_TO_TOWER"; }
      case ORBIT_TOWER:       { return "ORBIT_TOWER"; }
      case RETURN_HOME:       { return "RETURN_HOME"; }
      case LAND:              { return "LAND"; }
      case DONE:              { return "DONE"; }
    }
    return "?";
  }

  void goToStep(Step next)
  {
    step_ = next;
    ticks_in_step_ = 0;
    settled_ticks_ = 0;
  }

  // Send one velocity command. East, north and up are metres per second; the
  // last axis is DEGREES per second.
  void publishVelocity(double east, double north, double up, double yaw_rate_deg)
  {
    sensor_msgs::msg::Joy joy;
    joy.header.stamp = now();
    joy.axes = {static_cast<float>(east), static_cast<float>(north),
                static_cast<float>(up), static_cast<float>(yaw_rate_deg)};
    velocity_pub_->publish(joy);
  }

  double climbSpeedTo(double target_up)
  {
    double speed_up = climb_gain_ * (target_up - height_);
    if (speed_up >  max_climb_speed_) { speed_up =  max_climb_speed_; }
    if (speed_up < -max_climb_speed_) { speed_up = -max_climb_speed_; }
    return speed_up;
  }

  // Closed-loop horizontal velocity toward a ground-frame target, plus an
  // optional feed-forward velocity (used to move tangentially round the
  // circle). The resulting horizontal vector is capped to one speed limit so a
  // diagonal correction cannot exceed it.
  void horizontalCommand(
    double target_east, double target_north,
    double feed_forward_east, double feed_forward_north,
    double & out_east, double & out_north)
  {
    if (!got_position_) {
      // Never steer from a stale or unhealthy estimate. Zero velocity keeps
      // OFFBOARD alive while we wait for the estimator to recover.
      out_east = 0.0;
      out_north = 0.0;
      return;
    }

    double v_east  = feed_forward_east  + position_gain_ * (target_east  - actual_east_);
    double v_north = feed_forward_north + position_gain_ * (target_north - actual_north_);

    double speed = std::hypot(v_east, v_north);
    if (speed > max_horizontal_speed_) {
      double scale = max_horizontal_speed_ / speed;
      v_east  *= scale;
      v_north *= scale;
    }

    out_east  = v_east;
    out_north = v_north;
  }

  double horizontalDistanceTo(double east, double north)
  {
    return std::hypot(east - actual_east_, north - actual_north_);
  }

  double distanceToTower()
  {
    return std::hypot(actual_east_ - tower_east_, actual_north_ - tower_north_);
  }

  // Send a command without waiting for the answer. Waiting inside a timer
  // callback would deadlock: the answer arrives on the thread that is waiting.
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
  // the flight sequence -- runs 20 times per second
  // ------------------------------------------------------------------
  void tick()
  {
    ticks_in_step_++;

    if (ticks_in_step_ % static_cast<int>(TICK_HZ) == 0) {
      RCLCPP_INFO(
        get_logger(),
        "[%s %.0fs] status=%s mode=%s height=%.1f m pos=(%.1f, %.1f)",
        stepName(), secondsInStep(), statusName(),
        weAreSteering() ? "SDK_CTRL" : "not-offboard", height_,
        actual_east_, actual_north_);
    }

    switch (step_) {

      case WAIT_FOR_DATA:
        if (got_telemetry_ && got_position_ && got_height_ && position_fresh_) {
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

      // No velocity commands here: they would switch PX4 to OFFBOARD in the
      // middle of the automatic climb and cut the takeoff short.
      case TAKEOFF:
        if (isFlying() && height_ >= min_takeoff_height_ &&
            display_mode_ != DisplayMode::DISPLAY_MODE_AUTO_TAKEOFF &&
            secondsInStep() > 5.0)
        {
          RCLCPP_INFO(get_logger(),
                      "automatic takeoff finished at %.2f m, climbing to %.1f m",
                      height_, orbit_altitude_);
          goToStep(CLIMB);
        } else if (secondsInStep() >= takeoff_timeout_) {
          RCLCPP_ERROR(get_logger(),
                       "only %.2f m after %.0f s, landing", height_, takeoff_timeout_);
          goToStep(LAND);
        } else if (!isArmed() && ticks_in_step_ % 100 == 0) {
          sendCommand(takeoff_client_, "takeoff");
        }
        break;

      // Climb straight up to the orbit altitude before moving horizontally.
      case CLIMB: {
        double v_east = 0.0;
        double v_north = 0.0;
        horizontalCommand(actual_east_, actual_north_, 0.0, 0.0, v_east, v_north);
        publishVelocity(v_east, v_north, climbSpeedTo(orbit_altitude_), 0.0);

        if (std::fabs(orbit_altitude_ - height_) <= altitude_tolerance_) {
          settled_ticks_++;
        } else {
          settled_ticks_ = 0;
        }

        if (weAreSteering() && settled_ticks_ >= 2 * static_cast<int>(TICK_HZ)) {
          RCLCPP_INFO(get_logger(),
                      "at %.1f m; transiting to the tower orbit entry point",
                      height_);
          goToStep(TRANSIT_TO_TOWER);
        } else if (!weAreSteering() && secondsInStep() >= offboard_timeout_) {
          RCLCPP_ERROR(get_logger(),
                       "PX4 never switched to SDK_CTRL after %.0f s, landing",
                       offboard_timeout_);
          goToStep(LAND);
        } else if (secondsInStep() >= climb_timeout_) {
          RCLCPP_WARN(get_logger(),
                      "did not settle at %.1f m in %.0f s (now %.1f m); "
                      "continuing at the current height",
                      orbit_altitude_, climb_timeout_, height_);
          goToStep(TRANSIT_TO_TOWER);
        }
        break;
      }

      // Fly to the west side of the circle. The orbit then starts there and
      // runs counter-clockwise (west -> south -> east -> north -> west).
      case TRANSIT_TO_TOWER: {
        const double entry_east  = tower_east_ - orbit_radius_;
        const double entry_north = tower_north_;

        double v_east = 0.0;
        double v_north = 0.0;
        horizontalCommand(entry_east, entry_north, 0.0, 0.0, v_east, v_north);
        publishVelocity(v_east, v_north, climbSpeedTo(orbit_altitude_), 0.0);

        bool arrived = horizontalDistanceTo(entry_east, entry_north) <= arrival_radius_ &&
                       std::fabs(orbit_altitude_ - height_) <= altitude_tolerance_;

        if (arrived) {
          RCLCPP_INFO(get_logger(),
                      "at the orbit entry point (%.1f, %.1f), starting one lap",
                      actual_east_, actual_north_);
          orbit_angle_ = M_PI;
          orbit_progress_ = 0.0;
          goToStep(ORBIT_TOWER);
        } else if (secondsInStep() >= transit_timeout_) {
          RCLCPP_ERROR(get_logger(),
                       "could not reach the orbit entry point in %.0f s, landing",
                       transit_timeout_);
          goToStep(LAND);
        }
        break;
      }

      // One complete circle. The moving target supplies a tangential
      // feed-forward speed; position feedback pulls the aircraft back onto the
      // circle. A radial guard never lets it come closer than
      // min_orbit_clearance_ to the tower centre.
      case ORBIT_TOWER: {
        const double omega = cruise_speed_ / orbit_radius_;   // rad/s
        const double dt = 1.0 / TICK_HZ;

        const double target_east  = tower_east_  + orbit_radius_ * std::cos(orbit_angle_);
        const double target_north = tower_north_ + orbit_radius_ * std::sin(orbit_angle_);

        // Tangent to the circle at the current angle, in the direction of
        // increasing angle (counter-clockwise seen from above).
        const double feed_east  = -cruise_speed_ * std::sin(orbit_angle_);
        const double feed_north =  cruise_speed_ * std::cos(orbit_angle_);

        double v_east = 0.0;
        double v_north = 0.0;
        horizontalCommand(target_east, target_north, feed_east, feed_north, v_east, v_north);

        // Safety guard: if feedback or wind pushed us inside the clearance
        // radius, add an outward radial correction.
        if (got_position_) {
          double dx = actual_east_  - tower_east_;
          double dy = actual_north_ - tower_north_;
          double distance = std::hypot(dx, dy);
          if (distance > 1e-3 && distance < min_orbit_clearance_) {
            double push = position_gain_ * (min_orbit_clearance_ - distance);
            v_east  += push * (dx / distance);
            v_north += push * (dy / distance);
          }
        }

        publishVelocity(v_east, v_north, climbSpeedTo(orbit_altitude_), yaw_rate_dps_);

        orbit_angle_ += omega * dt;
        orbit_progress_ += omega * dt;

        if (orbit_progress_ >= TWO_PI) {
          RCLCPP_INFO(get_logger(),
                      "one full circle finished at (%.1f, %.1f), returning home",
                      actual_east_, actual_north_);
          goToStep(RETURN_HOME);
        } else if (secondsInStep() >= orbit_timeout_) {
          RCLCPP_ERROR(get_logger(),
                       "orbit did not complete in %.0f s, landing", orbit_timeout_);
          goToStep(LAND);
        }
        break;
      }

      // Back to the launch point at the same altitude.
      case RETURN_HOME: {
        double v_east = 0.0;
        double v_north = 0.0;
        horizontalCommand(0.0, 0.0, 0.0, 0.0, v_east, v_north);
        publishVelocity(v_east, v_north, climbSpeedTo(orbit_altitude_), 0.0);

        bool home = std::hypot(actual_east_, actual_north_) <= arrival_radius_ &&
                    std::fabs(orbit_altitude_ - height_) <= altitude_tolerance_;

        if (home) {
          RCLCPP_INFO(get_logger(), "home again, landing");
          goToStep(LAND);
        } else if (secondsInStep() >= return_timeout_) {
          RCLCPP_WARN(get_logger(),
                      "return took longer than %.0f s (still at %.1f, %.1f); "
                      "landing here",
                      return_timeout_, actual_east_, actual_north_);
          goToStep(LAND);
        }
        break;
      }

      // Settle, then let PX4 land. After the first two seconds we stop sending
      // setpoints entirely so OFFBOARD does not fight the landing.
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

      // A finished mission exits. A running process holds walker's flight lock.
      case DONE:
        if (ticks_in_step_ == 1) {
          RCLCPP_INFO(get_logger(), "flight finished, shutting down");
          rclcpp::shutdown();
        }
        break;
    }
  }

  // ---- mission geometry ----
  double tower_east_     = 60.0;
  double tower_north_    = 0.0;
  double orbit_radius_   = 15.0;
  double orbit_altitude_ = 12.0;
  double cruise_speed_   = 4.0;
  double yaw_rate_dps_   = 15.0;

  // ---- controller limits ----
  double altitude_tolerance_   = 0.4;
  double arrival_radius_       = 1.0;
  double position_gain_        = 0.8;
  double max_horizontal_speed_ = 5.0;
  double max_climb_speed_      = 1.5;
  double climb_gain_           = 0.8;
  double min_orbit_clearance_  = 10.0;

  // ---- safety / timeouts ----
  double min_takeoff_height_ = 0.5;
  double takeoff_timeout_    = 60.0;
  double offboard_timeout_   = 15.0;
  double climb_timeout_      = 60.0;
  double transit_timeout_    = 90.0;
  double orbit_timeout_      = 90.0;
  double return_timeout_     = 120.0;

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
  bool position_fresh_ = false;

  // ---- position_fused converted from NED to ENU ----
  double actual_east_  = 0.0;
  double actual_north_ = 0.0;
  double actual_up_    = 0.0;

  // ---- where we are in the sequence ----
  Step step_ = WAIT_FOR_DATA;
  int ticks_in_step_ = 0;
  int settled_ticks_ = 0;
  double orbit_angle_ = M_PI;
  double orbit_progress_ = 0.0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<HelloTower>());
  rclcpp::shutdown();
  return 0;
}
