// ROS 1 -> ROS 2 compatibility shim for the vendored VINS-Fusion core.
//
// The algorithm files from VINS-Fusion-m4e-biasrope use only a handful of
// ROS 1 facilities: the ROS_* logging macros, ROS_ASSERT/ROS_ASSERT_MSG and
// ROS_BREAK. None of those are part of the estimator's state or math, so this
// header keeps the vendored files close to upstream and lets them compile
// without roscpp. The ROS 2 node and publishers live in src/vins_node.cpp and
// vins_core/vins_estimator/src/utility/visualization.*.
#pragma once

#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <sstream>
#include <string>

namespace vins_ros2_compat
{

// Per-call-site throttle state used by the *_THROTTLE macros below. The state
// lives in a function-local static at each expansion, so every call site is
// throttled independently. This keeps occasional diagnostics (for example
// "waiting for IMU") visible without flooding the console at message rate.
struct throttle_state
{
    std::chrono::steady_clock::time_point last{};
    bool valid = false;
};

inline bool throttle_ready(throttle_state &state, double period_seconds)
{
    const auto now = std::chrono::steady_clock::now();
    if (!state.valid ||
        std::chrono::duration<double>(now - state.last).count() >= period_seconds)
    {
        state.last = now;
        state.valid = true;
        return true;
    }
    return false;
}

inline void log_msg(const char *level, const char *fmt, ...)
{
    std::fprintf(stderr, "[vins_ros2][%s] ", level);
    va_list args;
    va_start(args, fmt);
    std::vfprintf(stderr, fmt, args);
    va_end(args);
    std::fputc('\n', stderr);
    std::fflush(stderr);
}

inline void log_stream(const char *level, const std::string &text)
{
    std::fprintf(stderr, "[vins_ros2][%s] %s\n", level, text.c_str());
    std::fflush(stderr);
}

inline void assert_failed(const char *expr, const char *file, int line, const char *msg = nullptr)
{
    if (msg)
    {
        std::fprintf(stderr, "[vins_ros2][FATAL] assertion failed: %s (%s) at %s:%d\n", expr, msg, file, line);
    }
    else
    {
        std::fprintf(stderr, "[vins_ros2][FATAL] assertion failed: %s at %s:%d\n", expr, file, line);
    }
    std::fflush(stderr);
    std::abort();
}

}  // namespace vins_ros2_compat

#define ROS_INFO(...) ::vins_ros2_compat::log_msg("INFO", __VA_ARGS__)
#define ROS_WARN(...) ::vins_ros2_compat::log_msg("WARN", __VA_ARGS__)
#define ROS_ERROR(...) ::vins_ros2_compat::log_msg("ERROR", __VA_ARGS__)
#define ROS_FATAL(...) ::vins_ros2_compat::log_msg("FATAL", __VA_ARGS__)
#define ROS_DEBUG(...) ((void)0)

#define ROS_INFO_STREAM(args) do { \
    std::ostringstream _vins_ros2_oss; \
    _vins_ros2_oss << args; \
    ::vins_ros2_compat::log_stream("INFO", _vins_ros2_oss.str()); \
} while (0)
#define ROS_WARN_STREAM(args) do { \
    std::ostringstream _vins_ros2_oss; \
    _vins_ros2_oss << args; \
    ::vins_ros2_compat::log_stream("WARN", _vins_ros2_oss.str()); \
} while (0)
#define ROS_ERROR_STREAM(args) do { \
    std::ostringstream _vins_ros2_oss; \
    _vins_ros2_oss << args; \
    ::vins_ros2_compat::log_stream("ERROR", _vins_ros2_oss.str()); \
} while (0)
#define ROS_DEBUG_STREAM(args) ((void)0)

// Rate-limited variants. Use these in any code path that runs per image, per
// IMU sample or per solver iteration so that a persistent problem is reported
// at most once per `period` seconds instead of on every call.
#define ROS_INFO_THROTTLE(period, ...) do { \
    static ::vins_ros2_compat::throttle_state _vins_ros2_ts; \
    if (::vins_ros2_compat::throttle_ready(_vins_ros2_ts, (period))) \
        ::vins_ros2_compat::log_msg("INFO", __VA_ARGS__); \
} while (0)
#define ROS_WARN_THROTTLE(period, ...) do { \
    static ::vins_ros2_compat::throttle_state _vins_ros2_ts; \
    if (::vins_ros2_compat::throttle_ready(_vins_ros2_ts, (period))) \
        ::vins_ros2_compat::log_msg("WARN", __VA_ARGS__); \
} while (0)
#define ROS_ERROR_THROTTLE(period, ...) do { \
    static ::vins_ros2_compat::throttle_state _vins_ros2_ts; \
    if (::vins_ros2_compat::throttle_ready(_vins_ros2_ts, (period))) \
        ::vins_ros2_compat::log_msg("ERROR", __VA_ARGS__); \
} while (0)
#define ROS_DEBUG_THROTTLE(period, ...) ((void)0)

#define ROS_ASSERT(cond) do { \
    if (!(cond)) { \
        ::vins_ros2_compat::assert_failed(#cond, __FILE__, __LINE__); \
    } \
} while (0)

#define ROS_ASSERT_MSG(cond, ...) do { \
    if (!(cond)) { \
        char _vins_ros2_msg[512]; \
        std::snprintf(_vins_ros2_msg, sizeof(_vins_ros2_msg), __VA_ARGS__); \
        ::vins_ros2_compat::assert_failed(#cond, __FILE__, __LINE__, _vins_ros2_msg); \
    } \
} while (0)

#define ROS_BREAK() do { \
    ::vins_ros2_compat::log_msg("FATAL", "ROS_BREAK at %s:%d", __FILE__, __LINE__); \
    std::abort(); \
} while (0)
