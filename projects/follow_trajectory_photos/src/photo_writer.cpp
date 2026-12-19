// ============================================================================
// photo_writer.cpp
// ============================================================================

#include "photo_writer.hpp"

#include <cerrno>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <vector>

namespace
{

// How the bytes in Image.data are arranged, described in a way this writer can
// turn into RGB regardless of the source's channel order.
struct PixelFormat
{
  int channels = 0;
  bool bgr = false;
  bool has_alpha = false;
  bool mono = false;
};

bool formatOf(const std::string & encoding, PixelFormat & out)
{
  // Gazebo's camera sensors render rgb8. bgr8 and the OpenCV 8UC forms are
  // accepted as well because main_camera_stream's size and encoding can change
  // when the active lens changes (CPP_DESIGN.md warns about this explicitly).
  if (encoding == "rgb8") {
    out = {3, false, false, false};
    return true;
  }
  if (encoding == "bgr8" || encoding == "8UC3") {
    out = {3, true, false, false};
    return true;
  }
  if (encoding == "rgba8") {
    out = {4, false, true, false};
    return true;
  }
  if (encoding == "bgra8" || encoding == "8UC4") {
    out = {4, true, true, false};
    return true;
  }
  if (encoding == "mono8" || encoding == "8UC1") {
    out = {1, false, false, true};
    return true;
  }
  return false;
}

}  // namespace

bool PhotoWriter::prepare(const std::string & directory, std::string * error)
{
  directory_ = directory;

  std::error_code code;
  std::filesystem::create_directories(directory_, code);
  if (code) {
    if (error != nullptr) {
      *error = "cannot create photos directory " + directory_ + ": " +
               code.message();
    }
    return false;
  }
  return true;
}

bool PhotoWriter::save(
  int photo_number,
  const sensor_msgs::msg::Image & image,
  std::string * saved_path,
  std::string * error) const
{
  PixelFormat format;
  if (!formatOf(image.encoding, format)) {
    if (error != nullptr) {
      *error = "cannot write PPM for encoding '" + image.encoding +
               "' (supported: rgb8, bgr8, rgba8, bgra8, mono8)";
    }
    return false;
  }

  const int width = static_cast<int>(image.width);
  const int height = static_cast<int>(image.height);
  if (width <= 0 || height <= 0) {
    if (error != nullptr) {
      *error = "camera frame has invalid size";
    }
    return false;
  }

  const int row_bytes = width * format.channels;
  if (static_cast<int>(image.step) < row_bytes) {
    if (error != nullptr) {
      std::ostringstream message;
      message << "camera frame step " << image.step << " is smaller than "
              << row_bytes << " bytes for " << width << "x" << height;
      *error = message.str();
    }
    return false;
  }

  // Last row may be shorter than `step` (the padding after it is not sent).
  const std::size_t needed =
    static_cast<std::size_t>(image.step) * static_cast<std::size_t>(height - 1) +
    static_cast<std::size_t>(row_bytes);
  if (image.data.size() < needed) {
    if (error != nullptr) {
      std::ostringstream message;
      message << "camera frame data is " << image.data.size()
              << " bytes, need " << needed;
      *error = message.str();
    }
    return false;
  }

  std::ostringstream name;
  name << directory_ << "/photo_" << std::setw(3) << std::setfill('0')
       << (photo_number > 0 ? photo_number : 0) << ".ppm";
  const std::string path = name.str();

  std::ofstream out(path, std::ios::out | std::ios::binary | std::ios::trunc);
  if (!out.is_open()) {
    if (error != nullptr) {
      *error = "cannot open " + path;
    }
    return false;
  }

  out << "P6\n" << width << ' ' << height << "\n255\n";
  if (!out) {
    if (error != nullptr) {
      *error = "cannot write PPM header to " + path;
    }
    return false;
  }

  // Convert one row at a time. A small buffer keeps the PPM write independent
  // of the image's row padding and channel order without copying the whole
  // frame a second time.
  std::vector<char> row(static_cast<std::size_t>(width) * 3);
  for (int y = 0; y < height; ++y) {
    const std::uint8_t * source =
      image.data.data() + static_cast<std::size_t>(y) * image.step;

    for (int x = 0; x < width; ++x) {
      char * target = row.data() + static_cast<std::size_t>(x) * 3;
      if (format.mono) {
        const char value = static_cast<char>(source[x]);
        target[0] = value;
        target[1] = value;
        target[2] = value;
      } else {
        const std::uint8_t * pixel =
          source + static_cast<std::size_t>(x) * format.channels;
        const char r = static_cast<char>(pixel[format.bgr ? 2 : 0]);
        const char g = static_cast<char>(pixel[1]);
        const char b = static_cast<char>(pixel[format.bgr ? 0 : 2]);
        target[0] = r;
        target[1] = g;
        target[2] = b;
      }
    }

    out.write(row.data(), static_cast<std::streamsize>(row.size()));
    if (!out) {
      if (error != nullptr) {
        *error = "write failed for " + path;
      }
      return false;
    }
  }

  out.flush();
  if (!out) {
    if (error != nullptr) {
      *error = "flush failed for " + path;
    }
    return false;
  }

  if (saved_path != nullptr) {
    *saved_path = path;
  }
  return true;
}
