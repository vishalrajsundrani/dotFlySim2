// ============================================================================
// trajectory_parser.cpp
//
// Minimal, dependency-free CSV reader for the timed trajectory. It does not
// assume a fixed column order: columns are looked up by the header names, so
// additional planner columns can be added without touching this code.
// ============================================================================

#include "trajectory_parser.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <sstream>
#include <unordered_map>

namespace
{

std::string trim(const std::string & text)
{
  const std::string whitespace = " \t\r\n";
  const auto first = text.find_first_not_of(whitespace);
  if (first == std::string::npos) {
    return "";
  }
  const auto last = text.find_last_not_of(whitespace);
  return text.substr(first, last - first + 1);
}

bool parseDouble(const std::string & text, double & value)
{
  const std::string cleaned = trim(text);
  if (cleaned.empty()) {
    return false;
  }

  errno = 0;
  char * end = nullptr;
  const double parsed = std::strtod(cleaned.c_str(), &end);
  if (end == cleaned.c_str() || *end != '\0' || errno == ERANGE ||
      !std::isfinite(parsed))
  {
    return false;
  }
  value = parsed;
  return true;
}

int columnIndex(
  const std::unordered_map<std::string, int> & header,
  const std::string & name)
{
  const auto it = header.find(name);
  return it == header.end() ? -1 : it->second;
}

}  // namespace

bool Trajectory::load(const std::string & path, std::string * error)
{
  points_.clear();

  std::ifstream in(path);
  if (!in.is_open()) {
    if (error != nullptr) {
      *error = "cannot open trajectory CSV: " + path;
    }
    return false;
  }

  std::string line;
  if (!std::getline(in, line)) {
    if (error != nullptr) {
      *error = "trajectory CSV is empty: " + path;
    }
    return false;
  }

  // Strip a UTF-8 BOM if the file was written on Windows.
  if (line.size() >= 3 &&
      static_cast<unsigned char>(line[0]) == 0xEF &&
      static_cast<unsigned char>(line[1]) == 0xBB &&
      static_cast<unsigned char>(line[2]) == 0xBF)
  {
    line.erase(0, 3);
  }

  std::unordered_map<std::string, int> header;
  {
    std::stringstream stream(line);
    std::string cell;
    int index = 0;
    while (std::getline(stream, cell, ',')) {
      header[trim(cell)] = index++;
    }
  }

  const int i_t    = columnIndex(header, "t_s");
  const int i_x    = columnIndex(header, "x_m");
  const int i_y    = columnIndex(header, "y_m");
  const int i_z    = columnIndex(header, "z_m");
  const int i_vx   = columnIndex(header, "vx_mps");
  const int i_vy   = columnIndex(header, "vy_mps");
  const int i_vz   = columnIndex(header, "vz_mps");
  const int i_yaw  = columnIndex(header, "yaw_deg");
  const int i_rate = columnIndex(header, "yaw_rate_dps");
  const int i_spd  = columnIndex(header, "speed_mps");
  const int i_tilt = columnIndex(header, "gimbal_tilt_deg");
  const int i_take = columnIndex(header, "take_photo");
  const int i_num  = columnIndex(header, "photo_number");

  if (i_t < 0 || i_x < 0 || i_y < 0 || i_z < 0) {
    if (error != nullptr) {
      *error = "trajectory CSV must contain t_s, x_m, y_m and z_m columns";
    }
    return false;
  }

  const int required_max = std::max(std::max(i_t, i_x), std::max(i_y, i_z));

  std::size_t line_number = 1;
  while (std::getline(in, line)) {
    ++line_number;
    if (trim(line).empty()) {
      continue;
    }

    std::vector<std::string> cells;
    {
      std::stringstream stream(line);
      std::string cell;
      while (std::getline(stream, cell, ',')) {
        cells.push_back(cell);
      }
    }

    if (static_cast<int>(cells.size()) <= required_max) {
      if (error != nullptr) {
        std::ostringstream message;
        message << "trajectory CSV line " << line_number
                << " has too few columns";
        *error = message.str();
      }
      return false;
    }

    auto cell = [&cells](int index) -> std::string {
        return index >= 0 && index < static_cast<int>(cells.size()) ?
               cells[static_cast<std::size_t>(index)] : std::string();
      };

    TrajectoryPoint point;
    if (!parseDouble(cell(i_t), point.t_s) ||
        !parseDouble(cell(i_x), point.x_m) ||
        !parseDouble(cell(i_y), point.y_m) ||
        !parseDouble(cell(i_z), point.z_m))
    {
      if (error != nullptr) {
        std::ostringstream message;
        message << "trajectory CSV line " << line_number
                << " has an invalid time or position";
        *error = message.str();
      }
      return false;
    }

    // Velocity, yaw and speed are optional: a position-only trajectory still
    // follows correctly, it just has no feed-forward term.
    parseDouble(cell(i_vx), point.vx_mps);
    parseDouble(cell(i_vy), point.vy_mps);
    parseDouble(cell(i_vz), point.vz_mps);
    parseDouble(cell(i_yaw), point.yaw_deg);
    parseDouble(cell(i_rate), point.yaw_rate_dps);
    parseDouble(cell(i_spd), point.speed_mps);
    parseDouble(cell(i_tilt), point.gimbal_tilt_deg);

    // Photo markers are optional too: without the columns the mission is
    // exactly the plain trajectory follower.
    double take_photo = 0.0;
    double photo_number = 0.0;
    if (parseDouble(cell(i_take), take_photo)) {
      point.take_photo = take_photo != 0.0;
    }
    if (parseDouble(cell(i_num), photo_number)) {
      point.photo_number = static_cast<int>(std::llround(photo_number));
    }

    if (!points_.empty() && point.t_s < points_.back().t_s) {
      if (error != nullptr) {
        std::ostringstream message;
        message << "trajectory CSV time goes backwards at line " << line_number;
        *error = message.str();
      }
      points_.clear();
      return false;
    }

    points_.push_back(point);
  }

  if (points_.size() < 2) {
    if (error != nullptr) {
      *error = "trajectory CSV needs at least two samples";
    }
    points_.clear();
    return false;
  }

  return true;
}

TrajectoryPoint Trajectory::sample(double t) const
{
  if (points_.empty()) {
    return TrajectoryPoint();
  }
  if (t <= points_.front().t_s) {
    return points_.front();
  }
  if (t >= points_.back().t_s) {
    return points_.back();
  }

  // First sample strictly after t. The check above guarantees this is not
  // begin() and not end().
  const auto upper = std::upper_bound(
    points_.begin(), points_.end(), t,
    [](double value, const TrajectoryPoint & point) {return value < point.t_s;});

  const TrajectoryPoint & b = *upper;
  const TrajectoryPoint & a = *(upper - 1);

  const double span = b.t_s - a.t_s;
  if (span <= std::numeric_limits<double>::epsilon()) {
    return b;
  }

  const double u = (t - a.t_s) / span;

  auto mix = [u](double first, double second) {
      return first + (second - first) * u;
    };

  TrajectoryPoint out;
  out.t_s          = t;
  out.x_m          = mix(a.x_m, b.x_m);
  out.y_m          = mix(a.y_m, b.y_m);
  out.z_m          = mix(a.z_m, b.z_m);
  out.vx_mps       = mix(a.vx_mps, b.vx_mps);
  out.vy_mps       = mix(a.vy_mps, b.vy_mps);
  out.vz_mps       = mix(a.vz_mps, b.vz_mps);
  out.yaw_deg      = mix(a.yaw_deg, b.yaw_deg);
  out.yaw_rate_dps = mix(a.yaw_rate_dps, b.yaw_rate_dps);
  out.speed_mps    = mix(a.speed_mps, b.speed_mps);
  out.gimbal_tilt_deg = mix(a.gimbal_tilt_deg, b.gimbal_tilt_deg);
  // take_photo / photo_number are properties of a discrete sample, not values
  // to interpolate; a sampled point is never itself a photo marker.
  return out;
}

double Trajectory::duration() const
{
  if (points_.empty()) {
    return 0.0;
  }
  return points_.back().t_s - points_.front().t_s;
}

double Trajectory::startTime() const
{
  return points_.empty() ? 0.0 : points_.front().t_s;
}
