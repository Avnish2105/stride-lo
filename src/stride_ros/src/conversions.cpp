// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
#include "stride_ros/conversions.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace stride_ros {

stride::SE3 toSE3(const geometry_msgs::msg::Pose & p)
{
  return stride::fromXyzQuat(p.position.x, p.position.y, p.position.z, p.orientation.x,
    p.orientation.y, p.orientation.z, p.orientation.w);
}

stride::SE3 toSE3(const geometry_msgs::msg::Transform & t)
{
  return stride::fromXyzQuat(t.translation.x, t.translation.y, t.translation.z, t.rotation.x,
    t.rotation.y, t.rotation.z, t.rotation.w);
}

geometry_msgs::msg::Pose toPose(const stride::SE3 & T)
{
  geometry_msgs::msg::Pose p;
  p.position.x = T.translation().x();
  p.position.y = T.translation().y();
  p.position.z = T.translation().z();
  const Eigen::Quaterniond & q = T.unit_quaternion();
  p.orientation.x = q.x();
  p.orientation.y = q.y();
  p.orientation.z = q.z();
  p.orientation.w = q.w();
  return p;
}

#ifdef STRIDE_HAVE_LIVOX
stride::RawScan toRawScan(const livox_ros_driver2::msg::CustomMsg & msg, std::vector<stride::RawPoint> & buf)
{
  const std::size_t n = std::min(msg.points.size(), buf.capacity());
  buf.resize(n);
  for (std::size_t i = 0; i < n; ++i) {
    const auto & p = msg.points[i];
    stride::RawPoint & r = buf[i];
    r.x = p.x;
    r.y = p.y;
    r.z = p.z;
    r.offset_ns = p.offset_time;
    r.reflectivity = p.reflectivity;
    r.tag = p.tag;
    r.line = p.line;
  }
  stride::RawScan s;
  s.t0 = static_cast<stride::TimeNs>(msg.timebase);
  if (s.t0 == 0) {s.t0 = toNs(msg.header.stamp);}   // drivers that leave timebase empty
  s.points = buf.data();
  s.size = n;
  return s;
}
#endif

stride::ImuSample toImuSample(const sensor_msgs::msg::Imu & msg)
{
  stride::ImuSample s;
  s.t = toNs(msg.header.stamp);
  s.gyro = stride::Vec3(msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z);
  s.acc = stride::Vec3(msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z);
  return s;
}

void JointMapper::rebuild(const std::vector<std::string> & names)
{
  cached_names_ = names;
  index_.assign(model_.size(), -1);
  missing_.clear();
  for (std::size_t j = 0; j < model_.size(); ++j) {
    for (std::size_t k = 0; k < names.size(); ++k) {
      if (names[k] == model_[j]) {index_[j] = static_cast<int>(k);}
    }
    if (index_[j] < 0) {missing_.push_back(model_[j]);}
  }
}

bool JointMapper::convert(const sensor_msgs::msg::JointState & msg, stride::JointSample & out)
{
  if (msg.name != cached_names_) {rebuild(msg.name);}
  out.t = toNs(msg.header.stamp);
  out.n = static_cast<int>(std::min<std::size_t>(model_.size(), stride::kMaxJoints));
  out.has_velocity = msg.velocity.size() == msg.name.size() && !msg.velocity.empty();
  for (int j = 0; j < out.n; ++j) {
    const int k = index_[j];
    out.q[j] = (k >= 0 && static_cast<std::size_t>(k) < msg.position.size()) ? msg.position[k] : 0.0;
    out.qd[j] = (out.has_velocity && k >= 0) ? msg.velocity[k] : 0.0;
  }
  return missing_.empty();
}

stride::GraphOdomSample toGraphOdom(const nav_msgs::msg::Odometry & msg)
{
  stride::GraphOdomSample s;
  s.t = toNs(msg.header.stamp);
  s.T_odom_base = toSE3(msg.pose.pose);
  s.v_base = stride::Vec3(msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z);
  s.w_base = stride::Vec3(msg.twist.twist.angular.x, msg.twist.twist.angular.y, msg.twist.twist.angular.z);
  return s;
}

stride_msgs::msg::LoFactor toMsg(const stride::FactorOut & f)
{
  stride_msgs::msg::LoFactor m;
  m.stamp_i = toStamp(f.t_i);
  m.stamp_j = toStamp(f.t_j);
  m.chain_id = f.chain_id;
  m.t_ij = toPose(f.T_ij);
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {m.covariance[r * 6 + c] = f.covariance(r, c);}
    m.hessian_eigenvalues[r] = f.hessian_eigenvalues[r];
  }
  for (int k = 0; k < 3; ++k) {
    for (int i = 0; i < 6; ++i) {m.degenerate_directions[k * 6 + i] = f.degenerate_directions[k][i];}
  }
  m.health = f.health;
  m.inlier_ratio = f.inlier_ratio;
  m.residual_rms = f.residual_rms;
  m.flags = f.flags;
  return m;
}

stride::FactorOut fromMsg(const stride_msgs::msg::LoFactor & m)
{
  stride::FactorOut f;
  f.t_i = toNs(m.stamp_i);
  f.t_j = toNs(m.stamp_j);
  f.chain_id = m.chain_id;
  f.T_ij = toSE3(m.t_ij);
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {f.covariance(r, c) = m.covariance[r * 6 + c];}
    f.hessian_eigenvalues[r] = m.hessian_eigenvalues[r];
  }
  f.num_degenerate = 0;
  for (int k = 0; k < 3; ++k) {
    for (int i = 0; i < 6; ++i) {f.degenerate_directions[k][i] = m.degenerate_directions[k * 6 + i];}
    if (f.degenerate_directions[k].squaredNorm() > 0.5) {++f.num_degenerate;}
  }
  f.health = m.health;
  f.inlier_ratio = m.inlier_ratio;
  f.residual_rms = m.residual_rms;
  f.flags = m.flags;
  return f;
}

nav_msgs::msg::Odometry toOdometry(const stride::ScanResult & r, const std::string & odom_frame,
  const std::string & base_frame)
{
  nav_msgs::msg::Odometry o;
  o.header.stamp = toStamp(r.t_ref);
  o.header.frame_id = odom_frame;
  o.child_frame_id = base_frame;
  o.pose.pose = toPose(r.T_odom_base);
  o.twist.twist.linear.x = r.v_base.x();
  o.twist.twist.linear.y = r.v_base.y();
  o.twist.twist.linear.z = r.v_base.z();
  o.twist.twist.angular.x = r.w_base.x();
  o.twist.twist.angular.y = r.w_base.y();
  o.twist.twist.angular.z = r.w_base.z();
  return o;
}

namespace {
void xyzLayout(sensor_msgs::msg::PointCloud2 & out, std::size_t n, bool with_time)
{
  sensor_msgs::PointCloud2Modifier mod(out);
  if (with_time) {
    mod.setPointCloud2Fields(4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
      sensor_msgs::msg::PointField::FLOAT32, "z", 1, sensor_msgs::msg::PointField::FLOAT32,
      "time", 1, sensor_msgs::msg::PointField::FLOAT32);
  } else {
    mod.setPointCloud2FieldsByString(1, "xyz");
  }
  mod.resize(n);
}
}  // namespace

void toPointCloud2(const stride::Cloud & cloud, const stride::SE3 & T, std::size_t stride,
  sensor_msgs::msg::PointCloud2 & out)
{
  stride = std::max<std::size_t>(stride, 1);
  const std::size_t n = (cloud.size() + stride - 1) / stride;
  xyzLayout(out, n, true);
  sensor_msgs::PointCloud2Iterator<float> x(out, "x"), y(out, "y"), z(out, "z"), t(out, "time");
  for (std::size_t i = 0; i < cloud.size(); i += stride, ++x, ++y, ++z, ++t) {
    const stride::Vec3 p = T * cloud.points[i].head<3>();
    *x = static_cast<float>(p.x());
    *y = static_cast<float>(p.y());
    *z = static_cast<float>(p.z());
    *t = static_cast<float>(cloud.times[i]);
  }
}

void toPointCloud2(const std::vector<stride::Vec3> & pts, std::size_t n,
  sensor_msgs::msg::PointCloud2 & out)
{
  n = std::min(n, pts.size());
  xyzLayout(out, n, false);
  sensor_msgs::PointCloud2Iterator<float> x(out, "x"), y(out, "y"), z(out, "z");
  for (std::size_t i = 0; i < n; ++i, ++x, ++y, ++z) {
    *x = static_cast<float>(pts[i].x());
    *y = static_cast<float>(pts[i].y());
    *z = static_cast<float>(pts[i].z());
  }
}

#ifdef STRIDE_HAVE_LIVOX
void toCustomMsg(const stride::RawScan & scan, const std::string & frame_id,
  livox_ros_driver2::msg::CustomMsg & m)
{
  m.header.stamp = toStamp(scan.t0);
  m.header.frame_id = frame_id;
  m.timebase = static_cast<uint64_t>(scan.t0);
  m.point_num = static_cast<uint32_t>(scan.size);
  m.lidar_id = 0;
  m.points.resize(scan.size);
  for (std::size_t i = 0; i < scan.size; ++i) {
    const stride::RawPoint & r = scan.points[i];
    auto & p = m.points[i];
    p.x = r.x;
    p.y = r.y;
    p.z = r.z;
    p.offset_time = r.offset_ns;
    p.reflectivity = r.reflectivity;
    p.tag = r.tag;
    p.line = r.line;
  }
}

#endif

// ------------------------------------------------------------------------------- PointCloud2

namespace {

using sensor_msgs::msg::PointField;

bool isInteger(std::uint8_t type)
{
  return type >= PointField::INT8 && type <= PointField::UINT32;
}

/// Integer field value (caller checked isInteger).
std::int64_t readInt(const std::uint8_t * p, std::uint8_t type)
{
  switch (type) {
    case PointField::INT8: {std::int8_t v; std::memcpy(&v, p, 1); return v;}
    case PointField::UINT8: return *p;
    case PointField::INT16: {std::int16_t v; std::memcpy(&v, p, 2); return v;}
    case PointField::UINT16: {std::uint16_t v; std::memcpy(&v, p, 2); return v;}
    case PointField::INT32: {std::int32_t v; std::memcpy(&v, p, 4); return v;}
    default: {std::uint32_t v; std::memcpy(&v, p, 4); return v;}
  }
}

double readReal(const std::uint8_t * p, std::uint8_t type)
{
  if (type == PointField::FLOAT64) {double v; std::memcpy(&v, p, 8); return v;}
  if (type == PointField::FLOAT32) {float v; std::memcpy(&v, p, 4); return v;}
  return static_cast<double>(readInt(p, type));
}

int typeSize(std::uint8_t type)
{
  switch (type) {
    case PointField::INT8: case PointField::UINT8: return 1;
    case PointField::INT16: case PointField::UINT16: return 2;
    case PointField::INT32: case PointField::UINT32: case PointField::FLOAT32: return 4;
    case PointField::FLOAT64: return 8;
    default: return 0;
  }
}

bool hostBigEndian()
{
  const std::uint16_t one = 1;
  std::uint8_t b;
  std::memcpy(&b, &one, 1);
  return b == 0;
}

}  // namespace

const char * PointCloud2Converter::toString(Status s)
{
  switch (s) {
    case Status::OK: return "ok";
    case Status::NO_XYZ: return "no float32 x/y/z fields";
    case Status::NO_TIME_FIELD: return "no per-point time field (t, time, timestamp, offset_time)";
    case Status::BAD_LAYOUT: return "inconsistent point_step/row_step/data size";
    case Status::WRONG_ENDIANNESS: return "byte order differs from this machine";
  }
  return "?";
}

bool PointCloud2Converter::layout(const sensor_msgs::msg::PointCloud2 & msg, Status & status)
{
  if (layout_ok_ && msg.fields == cached_fields_) {return true;}
  if (!layout_ok_ && !cached_fields_.empty() && msg.fields == cached_fields_) {
    status = layout_status_;
    return false;
  }
  cached_fields_ = msg.fields;
  x_ = y_ = z_ = time_ = ring_ = tag_ = Field{};
  time_name_.clear();
  const auto find = [&msg](const std::string & name) {
      for (const auto & f : msg.fields) {
        if (f.name == name && f.count >= 1 && typeSize(f.datatype) > 0) {
          return Field{static_cast<int>(f.offset), f.datatype};
        }
      }
      return Field{};
    };
  x_ = find("x");
  y_ = find("y");
  z_ = find("z");
  const bool xyz = x_.type == PointField::FLOAT32 && y_.type == PointField::FLOAT32 &&
    z_.type == PointField::FLOAT32;
  if (opt_.time_field == "auto" || opt_.time_field.empty()) {
    for (const char * name : {"t", "time", "timestamp", "offset_time", "time_offset"}) {
      time_ = find(name);
      if (time_.offset >= 0) {
        time_name_ = name;
        break;
      }
    }
  } else {
    time_ = find(opt_.time_field);
    if (time_.offset >= 0) {time_name_ = opt_.time_field;}
  }
  ring_ = find("ring");
  if (ring_.offset < 0) {ring_ = find("line");}
  if (ring_.offset >= 0 && !isInteger(ring_.type)) {ring_ = Field{};}
  tag_ = find("tag");
  if (tag_.offset >= 0 && tag_.type != PointField::UINT8) {tag_ = Field{};}
  layout_status_ = !xyz ? Status::NO_XYZ : (time_.offset < 0 ? Status::NO_TIME_FIELD : Status::OK);
  layout_ok_ = layout_status_ == Status::OK;
  status = layout_status_;
  return layout_ok_;
}

PointCloud2Converter::Status PointCloud2Converter::convert(
  const sensor_msgs::msg::PointCloud2 & msg, std::vector<stride::RawPoint> & buf,
  stride::RawScan & out)
{
  out = stride::RawScan{};
  buf.clear();
  if (static_cast<bool>(msg.is_bigendian) != hostBigEndian()) {return Status::WRONG_ENDIANNESS;}
  Status st = Status::OK;
  if (!layout(msg, st)) {return st;}
  const std::size_t width = msg.width, height = msg.height, step = msg.point_step;
  const std::size_t n = width * height;
  const int max_end = std::max({x_.offset + 4, y_.offset + 4, z_.offset + 4,
    time_.offset + typeSize(time_.type),
    ring_.offset >= 0 ? ring_.offset + typeSize(ring_.type) : 0, tag_.offset >= 0 ? tag_.offset + 1 : 0});
  if (step < static_cast<std::size_t>(max_end) || msg.row_step < width * step ||
    msg.data.size() < height * msg.row_step)
  {
    return Status::BAD_LAYOUT;
  }
  const stride::TimeNs stamp = toNs(msg.header.stamp);
  out.t0 = stamp;
  out.points = buf.data();
  if (n == 0 || buf.capacity() == 0) {return Status::OK;}

  const std::uint8_t * data = msg.data.data();
  const auto at = [&](std::size_t i) {
      return data + (i / width) * msg.row_step + (i % width) * step;
    };
  const bool integer = isInteger(time_.type);

  // pass 1: earliest point time (all points: no-return points still carry a valid time)
  std::int64_t imin = std::numeric_limits<std::int64_t>::max();
  double rmin = std::numeric_limits<double>::infinity();
  double rmax_abs = 0.0;
  for (std::size_t i = 0; i < n; ++i) {
    const std::uint8_t * p = at(i) + time_.offset;
    if (integer) {
      imin = std::min(imin, readInt(p, time_.type));
    } else {
      const double v = readReal(p, time_.type);
      if (!std::isfinite(v)) {continue;}
      rmin = std::min(rmin, v);
      rmax_abs = std::max(rmax_abs, std::abs(v));
    }
  }
  if (!integer && !std::isfinite(rmin)) {return Status::NO_TIME_FIELD;}

  // unit [ns per unit] and the earliest point time in ns (absolute, or relative to the stamp)
  double ns_per_unit = opt_.time_unit > 0.0 ? opt_.time_unit * 1e9 :
    (integer || rmax_abs > 1e12) ? 1.0 : 1e9;
  const double vmin_ns = integer ? static_cast<double>(imin) * ns_per_unit : rmin * ns_per_unit;
  const double stamp_d = static_cast<double>(stamp);
  const bool absolute = std::abs(vmin_ns - stamp_d) < std::abs(vmin_ns);
  const stride::TimeNs first = absolute ? static_cast<stride::TimeNs>(std::llround(vmin_ns)) :
    stamp + static_cast<stride::TimeNs>(std::llround(vmin_ns));
  out.t0 = std::min(stamp, first);
  const double lead = static_cast<double>(first - out.t0);   // >= 0

  // pass 2: copy (every k-th point if the scan exceeds the buffer)
  decimation_ = (n + buf.capacity() - 1) / buf.capacity();
  const std::size_t m = (n + decimation_ - 1) / decimation_;
  buf.resize(m);
  constexpr double kMaxOffset = static_cast<double>(std::numeric_limits<std::uint32_t>::max());
  for (std::size_t k = 0; k < m; ++k) {
    const std::uint8_t * p = at(k * decimation_);
    stride::RawPoint & r = buf[k];
    std::memcpy(&r.x, p + x_.offset, 4);
    std::memcpy(&r.y, p + y_.offset, 4);
    std::memcpy(&r.z, p + z_.offset, 4);
    double off;
    if (integer) {
      off = static_cast<double>(readInt(p + time_.offset, time_.type) - imin) * ns_per_unit;
    } else {
      const double v = readReal(p + time_.offset, time_.type);
      off = std::isfinite(v) ? (v - rmin) * ns_per_unit : kMaxOffset;   // no time: rejected later
    }
    r.offset_ns = static_cast<std::uint32_t>(std::clamp(std::round(off + lead), 0.0, kMaxOffset));
    r.reflectivity = 255;
    r.tag = tag_.offset >= 0 ? p[tag_.offset] : 0;
    r.line = ring_.offset >= 0 ?
      static_cast<std::uint8_t>(std::clamp<std::int64_t>(readInt(p + ring_.offset, ring_.type), 0, 255)) : 0;
  }
  out.points = buf.data();
  out.size = m;
  return Status::OK;
}

void toPointCloud2(const stride::RawScan & scan, const std::string & frame_id,
  sensor_msgs::msg::PointCloud2 & msg)
{
  msg.header.stamp = toStamp(scan.t0);
  msg.header.frame_id = frame_id;
  sensor_msgs::PointCloud2Modifier mod(msg);
  mod.setPointCloud2Fields(6, "x", 1, PointField::FLOAT32, "y", 1, PointField::FLOAT32,
    "z", 1, PointField::FLOAT32, "intensity", 1, PointField::FLOAT32,
    "t", 1, PointField::UINT32, "ring", 1, PointField::UINT16);
  mod.resize(scan.size);
  msg.height = 1;
  msg.width = static_cast<std::uint32_t>(scan.size);
  msg.is_dense = false;
  // The fields are packed (point_step 22), so from the second point on they are not aligned
  // for their type: write them byte-wise (PointCloud2Iterator<float> would bind a misaligned
  // float&, undefined behaviour that UBSan reports).
  std::size_t off_x = 0, off_y = 0, off_z = 0, off_in = 0, off_t = 0, off_ring = 0;
  for (const auto & f : msg.fields) {
    if (f.name == "x") {off_x = f.offset;}
    else if (f.name == "y") {off_y = f.offset;}
    else if (f.name == "z") {off_z = f.offset;}
    else if (f.name == "intensity") {off_in = f.offset;}
    else if (f.name == "t") {off_t = f.offset;}
    else if (f.name == "ring") {off_ring = f.offset;}
  }
  for (std::size_t i = 0; i < scan.size; ++i) {
    const stride::RawPoint & r = scan.points[i];
    std::uint8_t * p = msg.data.data() + i * msg.point_step;
    const float in = static_cast<float>(r.reflectivity);
    const std::uint16_t ring = r.line;
    std::memcpy(p + off_x, &r.x, sizeof(float));
    std::memcpy(p + off_y, &r.y, sizeof(float));
    std::memcpy(p + off_z, &r.z, sizeof(float));
    std::memcpy(p + off_in, &in, sizeof(float));
    std::memcpy(p + off_t, &r.offset_ns, sizeof(std::uint32_t));
    std::memcpy(p + off_ring, &ring, sizeof(std::uint16_t));
  }
}

}  // namespace stride_ros
