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
#include <livox_ros_driver2/msg/custom_msg.hpp>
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

/// CustomMsg -> RawPoint buffer (resized up to max_points, never beyond its capacity).
/// Returns the scan view (t0 = timebase).
stride::RawScan toRawScan(const livox_ros_driver2::msg::CustomMsg & msg, std::vector<stride::RawPoint> & buf);
/// Inverse of toRawScan (synthetic sensors: stride_synth_bag, stride_sim): timebase = scan.t0.
void toCustomMsg(const stride::RawScan & scan, const std::string & frame_id,
  livox_ros_driver2::msg::CustomMsg & msg);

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
