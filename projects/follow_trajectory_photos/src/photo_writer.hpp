// ============================================================================
// photo_writer.hpp
//
// Saves one sensor_msgs/Image from main_camera_stream as a binary PPM (P6)
// file. The mission owns this file so main.cpp contains only the flight logic
// and no image-format details.
//
// PPM is used because it needs no image library: a P6 file is a short ASCII
// header followed by width*height*3 bytes of RGB. That keeps the project
// buildable in an image without OpenCV or cv_bridge, matching the rest of the
// project set.
// ============================================================================

#pragma once

#include <string>

#include <sensor_msgs/msg/image.hpp>

class PhotoWriter
{
public:
  // Creates `directory` if needed. Returns false and fills *error on failure.
  bool prepare(const std::string & directory, std::string * error);

  // Writes photo_<number>.ppm and returns the path in *saved_path.
  // The image must be 8-bit mono8/rgb8/bgr8/rgba8/bgra8/8UC1/8UC3.
  bool save(
    int photo_number,
    const sensor_msgs::msg::Image & image,
    std::string * saved_path,
    std::string * error) const;

  const std::string & directory() const { return directory_; }

private:
  std::string directory_;
};
