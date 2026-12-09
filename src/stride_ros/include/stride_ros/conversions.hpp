// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// ROS message <-> stride_core conversions (the only place that touches both). Quaternions in ROS
// messages are (x, y, z, w); Eigen constructors take (w, x, y, z): only convert here.
#pragma once

#include <array>
#include <string>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/transform.hpp>
#ifdef STRIDE_HAVE_LIVOX
#include <livox_ros_driver2/msg/custom_msg.hpp>
#endif
#include <stride_msgs/msg/lo_factor.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "stride_core/types/inputs.hpp"
#include "stride_core/types/outputs.hpp"
#include "stride_core/types/points.hpp"

namespace stride_ros {

inline stride::TimeNs toNs(const builtin_interfaces::msg::Time & t)
{
  return static_cast<stride::TimeNs>(t.sec) * stride::kNsPerSec + static_cast<stride::TimeNs>(t.nanosec);
}

inline builtin_interfaces::msg::Time toStamp(stride::TimeNs t)
{
  builtin_interfaces::msg::Time s;
  stride::TimeNs sec = t / stride::kNsPerSec;
  stride::TimeNs ns = t % stride::kNsPerSec;
  if (ns < 0) {
    ns += stride::kNsPerSec;
    --sec;
  }
  s.sec = static_cast<int32_t>(sec);
  s.nanosec = static_cast<uint32_t>(ns);
  return s;
}

stride::SE3 toSE3(const geometry_msgs::msg::Pose & p);
stride::SE3 toSE3(const geometry_msgs::msg::Transform & t);
geometry_msgs::msg::Pose toPose(const stride::SE3 & T);

#ifdef STRIDE_HAVE_LIVOX
/// CustomMsg -> RawPoint buffer (resized up to max_points, never beyond its capacity).
/// Returns the scan view (t0 = timebase).
stride::RawScan toRawScan(const livox_ros_driver2::msg::CustomMsg & msg, std::vector<stride::RawPoint> & buf);
/// Inverse of toRawScan (synthetic sensors: stride_synth_bag, stride_sim): timebase = scan.t0.
void toCustomMsg(const stride::RawScan & scan, const std::string & frame_id,
  livox_ros_driver2::msg::CustomMsg & msg);
#endif

/// sensor_msgs/PointCloud2 -> RawPoint buffer, for spinning LiDARs (Ouster, Velodyne, Hesai,
/// Robosense) and Livox in PointCloud2 mode. Needs float32 x, y, z and a per-point time field.
///
/// Time field: the first of `t`, `time`, `timestamp`, `offset_time`, `time_offset` (or the one
/// named in the options). Unit: integer fields are nanoseconds; float fields are seconds, or
/// nanoseconds if their magnitude says so (> 1e12, e.g. Livox's float64 `timestamp`). Absolute
/// vs relative is decided per scan: point times closer to the header stamp than to zero are
/// absolute, otherwise relative to the stamp. The scan's t0 is the earlier of the stamp and the
/// earliest point, so drivers that stamp the scan end (negative relative times) work too.
/// Optional fields: `ring` or `line` (-> RawPoint::line), `tag` (Livox noise bits). Intensity
/// is not interpreted: reflectivity is set to 255, so range.drop_zero_reflectivity is a no-op.
/// More points than the buffer capacity: every k-th point is kept (organized clouds are
/// row-major, so truncating would drop whole rings). No allocation after the first scan.
class PointCloud2Converter
{
public:
  enum class Status { OK, NO_XYZ, NO_TIME_FIELD, BAD_LAYOUT, WRONG_ENDIANNESS };

  struct Options
  {
    std::string time_field{"auto"};  ///< "auto" or the field name
    double time_unit{0.0};           ///< seconds per unit of the time field; 0 = auto
  };

  PointCloud2Converter() = default;
  explicit PointCloud2Converter(Options opt) : opt_(std::move(opt)) {}

  /// Fills `buf` (size <= capacity) and `out`. On a non-OK status `out` is empty.
  Status convert(const sensor_msgs::msg::PointCloud2 & msg, std::vector<stride::RawPoint> & buf,
    stride::RawScan & out);

  /// Name of the time field in use ("" before the first good scan).
  const std::string & timeField() const {return time_name_;}
  /// Every k-th point kept in the last scan (1 = all).
  std::size_t decimation() const {return decimation_;}

  static const char * toString(Status s);

private:
  struct Field {int offset{-1}; std::uint8_t type{0};};
  bool layout(const sensor_msgs::msg::PointCloud2 & msg, Status & status);

  Options opt_;
  std::vector<sensor_msgs::msg::PointField> cached_fields_;
  Field x_, y_, z_, time_, ring_, tag_;
  std::string time_name_;
  bool layout_ok_{false};
  Status layout_status_{Status::BAD_LAYOUT};
  std::size_t decimation_{1};
};

/// RawScan -> PointCloud2 in the Ouster layout (x y z float32, intensity float32 =
/// reflectivity, t uint32 ns since the stamp, ring uint16). Synthetic sensors and tests.
void toPointCloud2(const stride::RawScan & scan, const std::string & frame_id,
  sensor_msgs::msg::PointCloud2 & msg);

stride::ImuSample toImuSample(const sensor_msgs::msg::Imu & msg);

/// Maps JointState names to the KinematicModel order (rebuilt when the name list changes).
class JointMapper
{
public:
  explicit JointMapper(std::vector<std::string> model_joints) : model_(std::move(model_joints)) {}
  /// false if a model joint is missing from the message.
  bool convert(const sensor_msgs::msg::JointState & msg, stride::JointSample & out);
  const std::vector<std::string> & missing() const {return missing_;}

private:
  void rebuild(const std::vector<std::string> & names);
  std::vector<std::string> model_;
  std::vector<std::string> cached_names_;
  std::vector<int> index_;   ///< model joint -> message index (-1 missing)
  std::vector<std::string> missing_;
};

stride::GraphOdomSample toGraphOdom(const nav_msgs::msg::Odometry & msg);

/// FactorOut -> LoFactor (covariance row-major [rx ry rz tx ty tz], directions flattened).
stride_msgs::msg::LoFactor toMsg(const stride::FactorOut & f);
/// LoFactor -> FactorOut (tests, tools).
stride::FactorOut fromMsg(const stride_msgs::msg::LoFactor & m);

/// Debug odometry (LO frame; never fused). Covariance left zero except a marker diagonal.
nav_msgs::msg::Odometry toOdometry(const stride::ScanResult & r, const std::string & odom_frame,
  const std::string & base_frame);

/// xyz float32 cloud (+ per-point time relative to the reference, float32).
void toPointCloud2(const stride::Cloud & cloud, const stride::SE3 & T, std::size_t stride,
  sensor_msgs::msg::PointCloud2 & out);
void toPointCloud2(const std::vector<stride::Vec3> & pts, std::size_t n,
  sensor_msgs::msg::PointCloud2 & out);

}  // namespace stride_ros
