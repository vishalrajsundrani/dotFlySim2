// ============================================================================
// trajectory_recorder.hpp
//
// Writes the trajectory-following log one row per control tick. main.cpp passes
// the reference point it was following, the position reported by the aircraft,
// the resulting error and the velocity command that was sent.
//
// The recorder is a separate translation unit so the mission code contains no
// file-format details.
// ============================================================================

#pragma once

#include <fstream>
#include <string>

struct TrajectoryRecord
{
  double wall_time_s = 0.0;        // since the recording started
  double mission_time_s = 0.0;     // tick clock used by the state machine
  double follow_elapsed_s = 0.0;   // time since the trajectory following began
  std::string phase;               // CLIMB, TRANSIT, FOLLOW, PHOTO, RETURN

  double ref_t_s = 0.0;            // trajectory sample time
  double ref_east_m = 0.0;
  double ref_north_m = 0.0;
  double ref_up_m = 0.0;

  double actual_east_m = 0.0;      // position_fused, converted from NED to ENU
  double actual_north_m = 0.0;
  double actual_up_m = 0.0;

  double error_east_m = 0.0;
  double error_north_m = 0.0;
  double error_up_m = 0.0;
  double error_norm_m = 0.0;

  double cmd_east_mps = 0.0;
  double cmd_north_mps = 0.0;
  double cmd_up_mps = 0.0;

  // Heading in ENU degrees. ref_yaw_deg is NaN in phases that hold no heading
  // (climb, transit, return); PHOTO and FOLLOW carry the planner's target, so
  // the aim of every photo can be checked from the recording afterwards.
  double ref_yaw_deg = 0.0;
  double actual_yaw_deg = 0.0;
  double cmd_yaw_rate_dps = 0.0;
};

class TrajectoryRecorder
{
public:
  // Creates the parent directory if needed and writes the CSV header.
  bool open(const std::string & path, std::string * error);
  void write(const TrajectoryRecord & record);
  void close();

  bool isOpen() const { return out_.is_open(); }
  const std::string & path() const { return path_; }

private:
  std::ofstream out_;
  std::string path_;
  int rows_since_flush_ = 0;
};
