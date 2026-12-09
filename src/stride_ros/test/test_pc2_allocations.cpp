// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// PointCloud2 input: converting a scan allocates nothing after the first one (hard rule 5
// extends to the ROS layer's per-scan path).
#include <gtest/gtest.h>

#include <atomic>
#include <cstdlib>
#include <new>

#include "stride_ros/conversions.hpp"

namespace {
std::atomic<bool> g_counting{false};
std::atomic<std::uint64_t> g_allocs{0};
}  // namespace

void * operator new(std::size_t n)
{
  if (g_counting.load(std::memory_order_relaxed)) {g_allocs.fetch_add(1, std::memory_order_relaxed);}
  if (void * p = std::malloc(n ? n : 1)) {return p;}
  throw std::bad_alloc();
}
void * operator new[](std::size_t n) {return operator new(n);}
void operator delete(void * p) noexcept {std::free(p);}
void operator delete[](void * p) noexcept {std::free(p);}
void operator delete(void * p, std::size_t) noexcept {std::free(p);}
void operator delete[](void * p, std::size_t) noexcept {std::free(p);}

TEST(PointCloud2Allocations, ConvertDoesNotAllocateAfterTheFirstScan)
{
  // two scans of an Ouster-layout cloud (different sizes and stamps), 64 x 512
  std::vector<stride::RawPoint> pts(64 * 512);
  for (std::size_t i = 0; i < pts.size(); ++i) {
    pts[i].x = 1.f + static_cast<float>(i % 512) * 0.01f;
    pts[i].z = static_cast<float>(i / 512) * 0.1f;
    pts[i].offset_ns = static_cast<std::uint32_t>((i % 512) * 195312u);
    pts[i].line = static_cast<std::uint8_t>(i / 512);
  }
  stride::RawScan a;
  a.t0 = 1700000000000000000LL;
  a.points = pts.data();
  a.size = pts.size();
  stride::RawScan b = a;
  b.t0 += 100000000LL;
  b.size = pts.size() - 1000;
  sensor_msgs::msg::PointCloud2 ma, mb;
  stride_ros::toPointCloud2(a, "os_lidar", ma);
  stride_ros::toPointCloud2(b, "os_lidar", mb);

  stride_ros::PointCloud2Converter conv;
  std::vector<stride::RawPoint> buf;
  buf.reserve(20000);   // smaller than a scan: the decimating path
  stride::RawScan out;
  ASSERT_EQ(conv.convert(ma, buf, out), stride_ros::PointCloud2Converter::Status::OK);   // warm-up
  g_counting = true;
  for (int k = 0; k < 20; ++k) {
    const auto sa = conv.convert(ma, buf, out);
    const auto sb = conv.convert(mb, buf, out);
    if (sa != stride_ros::PointCloud2Converter::Status::OK ||
      sb != stride_ros::PointCloud2Converter::Status::OK) {break;}
  }
  g_counting = false;
  EXPECT_EQ(g_allocs.load(), 0u);
  EXPECT_EQ(out.t0, b.t0);
  EXPECT_EQ(conv.decimation(), 2u);
}
