// ============================================================================
// trajectory_parser.hpp
//
// Reads the timed trajectory CSV produced by the Python planning pipeline and
// exposes it as a list of samples plus a time-interpolating lookup.
//
// The columns this mission needs are:
//
//     t_s, x_m, y_m, z_m, vx_mps, vy_mps, vz_mps, yaw_deg, yaw_rate_dps
//
// Frame: local ENU around the tower base centre (x east, y north, z up,
// metres). The rest of the columns in the file are ignored.
//
// The mission owns a separate parser file so main.cpp stays a state machine and
// the file-format details stay in one place.
// ============================================================================

#pragma once

#include <string>
#include <vector>

struct TrajectoryPoint
{
  double t_s = 0.0;
  double x_m = 0.0;          // east in the local tower frame
  double y_m = 0.0;          // north in the local tower frame
  double z_m = 0.0;          // up in the local tower frame
  double vx_mps = 0.0;       // east velocity feed-forward
  double vy_mps = 0.0;       // north velocity feed-forward
  double vz_mps = 0.0;       // up velocity feed-forward
  double yaw_deg = 0.0;      // heading from +x towards +y
  double yaw_rate_dps = 0.0; // deg/s
  double speed_mps = 0.0;
};

class Trajectory
{
public:
  // Load and validate a trajectory CSV. Returns false and fills *error on
  // failure. On success `points` is non-empty and sorted by time.
  bool load(const std::string & path, std::string * error);

  // Linear interpolation at time t. Times outside the sample range clamp to
  // the first/last point, which is what a follower wants at the ends.
  TrajectoryPoint sample(double t) const;

  double duration() const;
  double startTime() const;
  bool empty() const { return points_.empty(); }
  const std::vector<TrajectoryPoint> & points() const { return points_; }

private:
  std::vector<TrajectoryPoint> points_;
};
