// ============================================================================
// trajectory_recorder.cpp
// ============================================================================

#include "trajectory_recorder.hpp"

#include <filesystem>
#include <iomanip>

bool TrajectoryRecorder::open(const std::string & path, std::string * error)
{
  close();
  path_ = path;

  std::error_code code;
  const std::filesystem::path parent = std::filesystem::path(path).parent_path();
  if (!parent.empty()) {
    std::filesystem::create_directories(parent, code);
    if (code) {
      if (error != nullptr) {
        *error = "cannot create recording directory " + parent.string() +
                 ": " + code.message();
      }
      return false;
    }
  }

  out_.open(path_, std::ios::out | std::ios::trunc);
  if (!out_.is_open()) {
    if (error != nullptr) {
      *error = "cannot open recording CSV: " + path;
    }
    return false;
  }

  out_ << "wall_time_s,mission_time_s,follow_elapsed_s,phase,"
          "ref_t_s,ref_east_m,ref_north_m,ref_up_m,"
          "actual_east_m,actual_north_m,actual_up_m,"
          "error_east_m,error_north_m,error_up_m,error_norm_m,"
          "cmd_east_mps,cmd_north_mps,cmd_up_mps,"
          "ref_yaw_deg,actual_yaw_deg,cmd_yaw_rate_dps\n";
  out_ << std::fixed << std::setprecision(6);
  rows_since_flush_ = 0;
  return true;
}

void TrajectoryRecorder::write(const TrajectoryRecord & record)
{
  if (!out_.is_open()) {
    return;
  }

  out_ << record.wall_time_s << ','
       << record.mission_time_s << ','
       << record.follow_elapsed_s << ','
       << record.phase << ','
       << record.ref_t_s << ','
       << record.ref_east_m << ','
       << record.ref_north_m << ','
       << record.ref_up_m << ','
       << record.actual_east_m << ','
       << record.actual_north_m << ','
       << record.actual_up_m << ','
       << record.error_east_m << ','
       << record.error_north_m << ','
       << record.error_up_m << ','
       << record.error_norm_m << ','
       << record.cmd_east_mps << ','
       << record.cmd_north_mps << ','
       << record.cmd_up_mps << ','
       << record.ref_yaw_deg << ','
       << record.actual_yaw_deg << ','
       << record.cmd_yaw_rate_dps << '\n';

  // One flush per second at 20 Hz: the file is readable while the mission is
  // still flying, without paying for a disk flush twenty times a second.
  if (++rows_since_flush_ >= 20) {
    out_.flush();
    rows_since_flush_ = 0;
  }
}

void TrajectoryRecorder::close()
{
  if (out_.is_open()) {
    out_.flush();
    out_.close();
  }
  rows_since_flush_ = 0;
}
