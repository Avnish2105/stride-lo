// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
#include <gtest/gtest.h>

#include <cstring>

#include "stride_core/types/flags.hpp"
#include "stride_ros/conversions.hpp"

using namespace stride_ros;
using Msg = stride_msgs::msg::LoFactor;

TEST(Conversions, FlagAndHealthConstantsMatchTheMessage)
{
  EXPECT_EQ(Msg::HEALTH_OK, stride::health::OK);
  EXPECT_EQ(Msg::HEALTH_DEGRADED, stride::health::DEGRADED);
  EXPECT_EQ(Msg::HEALTH_LOW_CONFIDENCE, stride::health::LOW_CONFIDENCE);
  EXPECT_EQ(Msg::FLAG_IMU_MISSING, stride::flags::IMU_MISSING);
  EXPECT_EQ(Msg::FLAG_DESKEW_FALLBACK, stride::flags::DESKEW_FALLBACK);
  EXPECT_EQ(Msg::FLAG_SEED_FALLBACK, stride::flags::SEED_FALLBACK);
  EXPECT_EQ(Msg::FLAG_SEED_NO_GRAPH, stride::flags::SEED_NO_GRAPH);
  EXPECT_EQ(Msg::FLAG_SEED_IDENTITY, stride::flags::SEED_IDENTITY);
  EXPECT_EQ(Msg::FLAG_SENSOR_BLOCKED, stride::flags::SENSOR_BLOCKED);
  EXPECT_EQ(Msg::FLAG_JOINTS_MISSING, stride::flags::JOINTS_MISSING);
  EXPECT_EQ(Msg::FLAG_DEGENERATE, stride::flags::DEGENERATE);
  EXPECT_EQ(Msg::FLAG_SPANS_GAP, stride::flags::SPANS_GAP);
  EXPECT_EQ(Msg::FLAG_AFTER_RECOVERY, stride::flags::AFTER_RECOVERY);
  EXPECT_EQ(Msg::FLAG_GYRO_GATE_DISABLED, stride::flags::GYRO_GATE_DISABLED);
  EXPECT_EQ(Msg::FLAG_REQUESTED, stride::flags::REQUESTED);
  EXPECT_EQ(Msg::FLAG_BIAS_UNCALIBRATED, stride::flags::BIAS_UNCALIBRATED);
  EXPECT_EQ(Msg::FLAG_OLD_MAP_USED, stride::flags::OLD_MAP_USED);
  EXPECT_EQ(Msg::FLAG_MOVING_OBJECT_REMOVED, stride::flags::MOVING_OBJECT_REMOVED);
  EXPECT_EQ(Msg::FLAG_LIDAR_ONLY, stride::flags::LIDAR_ONLY);
}

TEST(Conversions, FactorRoundTripKeepsOrderAndQuaternion)
{
  stride::FactorOut f;
  f.t_i = 1234567890123LL;
  f.t_j = 1234667890123LL;
  f.chain_id = 77;
  stride::Vec6 xi;
  xi << 0.1, -0.2, 0.3, 1.0, 2.0, -3.0;
  f.T_ij = stride::expRT(xi);
  for (int r = 0; r < 6; ++r) {for (int c = 0; c < 6; ++c) {f.covariance(r, c) = r * 10 + c;}}
  f.degenerate_directions[0] << 0, 0, 0, 1, 0, 0;
  f.num_degenerate = 1;
  f.health = stride::health::DEGRADED;
  f.flags = stride::flags::DEGENERATE | stride::flags::REQUESTED;
  const Msg m = toMsg(f);
  EXPECT_EQ(m.covariance[0 * 6 + 3], 3.0);   // row-major: (rx, tx)
  EXPECT_EQ(m.covariance[3 * 6 + 0], 30.0);
  EXPECT_EQ(m.stamp_i.sec, 1234);
  EXPECT_EQ(m.stamp_i.nanosec, 567890123u);
  const stride::FactorOut g = fromMsg(m);
  EXPECT_TRUE(g.T_ij.matrix().isApprox(f.T_ij.matrix(), 1e-12));
  EXPECT_TRUE(g.covariance.isApprox(f.covariance));
  EXPECT_EQ(g.t_i, f.t_i);
  EXPECT_EQ(g.num_degenerate, 1);
  EXPECT_EQ(g.flags, f.flags);
  // ROS (x, y, z, w) vs Eigen (w, x, y, z)
  const stride::SE3 T = stride::fromXyzQuat(0, 0, 0, 0.0, 0.0, std::sin(0.25), std::cos(0.25));
  EXPECT_NEAR(stride::angleOf(T), 0.5, 1e-12);
  EXPECT_NEAR(toPose(T).orientation.w, std::cos(0.25), 1e-12);
}

#ifdef STRIDE_HAVE_LIVOX
TEST(Conversions, CustomMsg)
{
  livox_ros_driver2::msg::CustomMsg msg;
  msg.timebase = 5000000000ULL;
  msg.points.resize(3);
  msg.points[1].x = 1.5f;
  msg.points[1].offset_time = 42;
  msg.points[1].reflectivity = 9;
  std::vector<stride::RawPoint> buf;
  buf.reserve(10);
  const stride::RawScan s = toRawScan(msg, buf);
  EXPECT_EQ(s.t0, 5000000000LL);
  ASSERT_EQ(s.size, 3u);
  EXPECT_EQ(s.points[1].offset_ns, 42u);
  EXPECT_FLOAT_EQ(s.points[1].x, 1.5f);
}
#endif

TEST(Conversions, JointMapping)
{
  JointMapper map({"LF_HAA", "LF_HFE"});
  sensor_msgs::msg::JointState js;
  js.name = {"LF_HFE", "XX", "LF_HAA"};
  js.position = {0.2, 9.0, 0.1};
  js.velocity = {2.0, 9.0, 1.0};
  stride::JointSample out;
  EXPECT_TRUE(map.convert(js, out));
  EXPECT_DOUBLE_EQ(out.q[0], 0.1);
  EXPECT_DOUBLE_EQ(out.q[1], 0.2);
  EXPECT_DOUBLE_EQ(out.qd[1], 2.0);
  EXPECT_TRUE(out.has_velocity);
}

// ------------------------------------------------------------------------------- PointCloud2

namespace {

using sensor_msgs::msg::PointField;

/// Unorganized or organized cloud with the given fields packed in order (+ `pad` bytes per
/// point and `row_pad` per row), all values zero.
sensor_msgs::msg::PointCloud2 makeCloud(const std::vector<std::pair<std::string, std::uint8_t>> & fields,
  std::uint32_t width, std::uint32_t height = 1, std::uint32_t pad = 0, std::uint32_t row_pad = 0)
{
  sensor_msgs::msg::PointCloud2 c;
  std::uint32_t off = 0;
  for (const auto & [name, type] : fields) {
    PointField f;
    f.name = name;
    f.datatype = type;
    f.count = 1;
    f.offset = off;
    off += (type == PointField::FLOAT64) ? 8 : (type <= PointField::UINT8) ? 1 :
      (type <= PointField::UINT16) ? 2 : 4;
    c.fields.push_back(f);
  }
  c.width = width;
  c.height = height;
  c.point_step = off + pad;
  c.row_step = width * c.point_step + row_pad;
  c.data.assign(static_cast<std::size_t>(c.row_step) * height, 0);
  return c;
}

template<typename T>
void set(sensor_msgs::msg::PointCloud2 & c, std::size_t i, const std::string & name, T v)
{
  for (const auto & f : c.fields) {
    if (f.name != name) {continue;}
    const std::size_t row = i / c.width, col = i % c.width;
    std::memcpy(c.data.data() + row * c.row_step + col * c.point_step + f.offset, &v, sizeof v);
    return;
  }
  ADD_FAILURE() << "no field " << name;
}

void setXyz(sensor_msgs::msg::PointCloud2 & c, std::size_t i, float x, float y, float z)
{
  set(c, i, "x", x);
  set(c, i, "y", y);
  set(c, i, "z", z);
}

const std::vector<std::pair<std::string, std::uint8_t>> kXyz = {
  {"x", PointField::FLOAT32}, {"y", PointField::FLOAT32}, {"z", PointField::FLOAT32}};

std::vector<std::pair<std::string, std::uint8_t>> withFields(
  std::vector<std::pair<std::string, std::uint8_t>> extra)
{
  auto f = kXyz;
  f.insert(f.end(), extra.begin(), extra.end());
  return f;
}

}  // namespace

TEST(PointCloud2, RoundTripOfTheOusterLayoutIsExact)
{
  std::vector<stride::RawPoint> pts(50);
  for (std::size_t i = 0; i < pts.size(); ++i) {
    pts[i].x = 0.5f * static_cast<float>(i);
    pts[i].y = -1.25f;
    pts[i].z = 3.0f + static_cast<float>(i) * 1e-3f;
    pts[i].offset_ns = static_cast<std::uint32_t>(i * 2000000u);
    pts[i].line = static_cast<std::uint8_t>(i % 32);
    pts[i].reflectivity = 255;
  }
  stride::RawScan in;
  in.t0 = 1700000000123456789LL;
  in.points = pts.data();
  in.size = pts.size();
  sensor_msgs::msg::PointCloud2 msg;
  toPointCloud2(in, "os_lidar", msg);

  PointCloud2Converter conv;
  std::vector<stride::RawPoint> buf;
  buf.reserve(100);
  stride::RawScan out;
  ASSERT_EQ(conv.convert(msg, buf, out), PointCloud2Converter::Status::OK);
  EXPECT_EQ(conv.timeField(), "t");
  EXPECT_EQ(out.t0, in.t0);
  ASSERT_EQ(out.size, in.size);
  for (std::size_t i = 0; i < in.size; ++i) {
    EXPECT_EQ(out.points[i].x, pts[i].x);
    EXPECT_EQ(out.points[i].y, pts[i].y);
    EXPECT_EQ(out.points[i].z, pts[i].z);
    EXPECT_EQ(out.points[i].offset_ns, pts[i].offset_ns);
    EXPECT_EQ(out.points[i].line, pts[i].line);
  }
}

TEST(PointCloud2, VelodyneRelativeSecondsStampedAtScanEnd)
{
  // float32 `time` in seconds relative to a stamp at the END of the scan (negative times)
  auto c = makeCloud(withFields({{"intensity", PointField::FLOAT32}, {"ring", PointField::UINT16},
    {"time", PointField::FLOAT32}}), 4);
  const stride::TimeNs stamp = 100LL * stride::kNsPerSec;
  c.header.stamp = toStamp(stamp);
  const float times[4] = {-0.1f, -0.075f, -0.05f, 0.0f};
  for (std::size_t i = 0; i < 4; ++i) {
    setXyz(c, i, 1.f, 2.f, 3.f);
    set(c, i, "time", times[i]);
    set(c, i, "ring", static_cast<std::uint16_t>(i + 7));
  }
  PointCloud2Converter conv;
  std::vector<stride::RawPoint> buf;
  buf.reserve(16);
  stride::RawScan s;
  ASSERT_EQ(conv.convert(c, buf, s), PointCloud2Converter::Status::OK);
  EXPECT_EQ(conv.timeField(), "time");
  EXPECT_NEAR(static_cast<double>(s.t0 - (stamp - 100000000LL)), 0.0, 10.0);
  ASSERT_EQ(s.size, 4u);
  EXPECT_EQ(s.points[0].offset_ns, 0u);
  EXPECT_NEAR(s.points[1].offset_ns, 25000000.0, 10.0);
  EXPECT_NEAR(s.points[3].offset_ns, 100000000.0, 10.0);
  EXPECT_EQ(s.points[2].line, 9);
  EXPECT_EQ(s.points[2].reflectivity, 255);
}

TEST(PointCloud2, HesaiAbsoluteSecondsAndLivoxAbsoluteNanoseconds)
{
  const double t_abs = 1700000000.25;   // s
  const stride::TimeNs stamp = static_cast<stride::TimeNs>(1700000000.2 * 1e9);
  {
    auto c = makeCloud(withFields({{"timestamp", PointField::FLOAT64}}), 3);
    c.header.stamp = toStamp(stamp);
    for (std::size_t i = 0; i < 3; ++i) {
      setXyz(c, i, 1.f, 0.f, 0.f);
      set(c, i, "timestamp", t_abs + 0.01 * static_cast<double>(i));
    }
    PointCloud2Converter conv;
    std::vector<stride::RawPoint> buf;
    buf.reserve(8);
    stride::RawScan s;
    ASSERT_EQ(conv.convert(c, buf, s), PointCloud2Converter::Status::OK);
    EXPECT_EQ(s.t0, stamp);   // stamp before the first point: offsets from the stamp
    EXPECT_NEAR(s.points[0].offset_ns, 50000000.0, 1000.0);
    EXPECT_NEAR(s.points[2].offset_ns, 70000000.0, 1000.0);
  }
  {
    // livox_ros_driver2 PointCloud2 (xfer_format 0): float64 timestamp in ns, tag and line
    auto c = makeCloud(withFields({{"intensity", PointField::FLOAT32}, {"tag", PointField::UINT8},
      {"line", PointField::UINT8}, {"timestamp", PointField::FLOAT64}}), 2);
    c.header.stamp = toStamp(stamp);
    for (std::size_t i = 0; i < 2; ++i) {
      setXyz(c, i, 1.f, 0.f, 0.f);
      set(c, i, "timestamp", static_cast<double>(stamp) + 1e6 * static_cast<double>(i));
      set(c, i, "tag", static_cast<std::uint8_t>(0x01));
      set(c, i, "line", static_cast<std::uint8_t>(3));
    }
    PointCloud2Converter conv;
    std::vector<stride::RawPoint> buf;
    buf.reserve(8);
    stride::RawScan s;
    ASSERT_EQ(conv.convert(c, buf, s), PointCloud2Converter::Status::OK);
    EXPECT_NEAR(static_cast<double>(s.t0 - stamp), 0.0, 512.0);
    EXPECT_NEAR(s.points[1].offset_ns, 1e6, 512.0);
    EXPECT_EQ(s.points[1].tag, 0x01);
    EXPECT_EQ(s.points[1].line, 3);
  }
}

TEST(PointCloud2, OrganizedCloudIsDecimatedNotTruncatedAndNeverReallocates)
{
  // 8 rings x 10 columns, padded points and rows; buffer holds 20 -> every 4th point
  auto c = makeCloud(withFields({{"t", PointField::UINT32}, {"ring", PointField::UINT8}}), 10, 8, 3, 5);
  c.header.stamp = toStamp(5 * stride::kNsPerSec);
  for (std::size_t i = 0; i < 80; ++i) {
    setXyz(c, i, static_cast<float>(i), 0.f, 1.f);
    set(c, i, "t", static_cast<std::uint32_t>((i % 10) * 1000000u));
    set(c, i, "ring", static_cast<std::uint8_t>(i / 10));
  }
  PointCloud2Converter conv;
  std::vector<stride::RawPoint> buf;
  buf.reserve(20);
  const auto * data = buf.data();
  stride::RawScan s;
  ASSERT_EQ(conv.convert(c, buf, s), PointCloud2Converter::Status::OK);
  EXPECT_EQ(conv.decimation(), 4u);
  ASSERT_EQ(s.size, 20u);
  EXPECT_EQ(s.points[19].x, 76.f);
  EXPECT_EQ(s.points[19].line, 7);   // the last ring is still there
  EXPECT_EQ(s.points[19].offset_ns, 6000000u);
  ASSERT_EQ(conv.convert(c, buf, s), PointCloud2Converter::Status::OK);
  EXPECT_EQ(buf.data(), data);
  EXPECT_EQ(buf.capacity(), 20u);
}

TEST(PointCloud2, RejectsCloudsItCannotTime)
{
  PointCloud2Converter conv;
  std::vector<stride::RawPoint> buf;
  buf.reserve(8);
  stride::RawScan s;
  auto no_time = makeCloud(withFields({{"intensity", PointField::FLOAT32}}), 2);
  EXPECT_EQ(conv.convert(no_time, buf, s), PointCloud2Converter::Status::NO_TIME_FIELD);
  EXPECT_EQ(s.size, 0u);
  auto no_xyz = makeCloud({{"x", PointField::FLOAT64}, {"y", PointField::FLOAT64},
    {"z", PointField::FLOAT64}, {"t", PointField::UINT32}}, 2);
  EXPECT_EQ(conv.convert(no_xyz, buf, s), PointCloud2Converter::Status::NO_XYZ);
  auto short_data = makeCloud(withFields({{"t", PointField::UINT32}}), 4);
  short_data.data.resize(10);
  EXPECT_EQ(conv.convert(short_data, buf, s), PointCloud2Converter::Status::BAD_LAYOUT);
  auto swapped = makeCloud(withFields({{"t", PointField::UINT32}}), 2);
  swapped.is_bigendian = true;
  EXPECT_EQ(conv.convert(swapped, buf, s), PointCloud2Converter::Status::WRONG_ENDIANNESS);
  // a named field that does not exist
  PointCloud2Converter named(PointCloud2Converter::Options{"offset_time", 0.0});
  auto ouster = makeCloud(withFields({{"t", PointField::UINT32}}), 2);
  EXPECT_EQ(named.convert(ouster, buf, s), PointCloud2Converter::Status::NO_TIME_FIELD);
}
