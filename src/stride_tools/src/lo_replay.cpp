// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// lo_replay: run stride::Pipeline on a recorded bag, deterministically (message order of the bag,
// no executors, no wall clock in decisions). Same input -> bit-identical output (hash printed).
//
//   ros2 run stride_tools lo_replay --bag <dir> --robot anymal_c --out <dir>
//       [--config extra.yaml]... [--set name=value]...
//       [--requests-from /estimator/odometry_keyframe | --requests-imu /imu/data [--request-rate 10]]
//       [--start S] [--duration S] [--arrival bag|stamp] [--verbose]
// --arrival bag (default): message arrival = bag receive time; a scan is processed when the next
// one arrives. --arrival stamp: arrival = sensor stamps, a scan arrives at the end of its period (or
// its last point, if later) and is processed once the IMU covers it (a following scan waits for that,
// for at most one scan).
//
// Output bag (MCAP): /stride_lo/factor, /stride_lo/odometry, /stride_lo/node_request (requests
// that were fed) and copies of /tf_static, the ground truth and FAST-LIO topics for evaluate.py.
// Summary JSON: <out>/summary.json.
#include <algorithm>
#include <chrono>
#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <sys/resource.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#ifdef STRIDE_HAVE_LIVOX
#include <livox_ros_driver2/msg/custom_msg.hpp>
#endif
#include <stride_msgs/msg/lo_factor.hpp>
#include <stride_msgs/msg/node_request.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <rosbag2_storage/storage_filter.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2/buffer_core.h>
#include <tf2_msgs/msg/tf_message.hpp>

#include "stride_core/pipeline.hpp"
#include "stride_ros/conversions.hpp"
#include "stride_ros/params.hpp"
#include "stride_ros/urdf_kinematics.hpp"

namespace {

struct Args
{
  std::string bag, out = "replay_out", robot = "anymal_c", sensor, compute;
  std::vector<std::string> configs, sets;
  std::string requests_from, requests_imu;
  double request_rate = 10.0;
  double request_latency = -1.0;   ///< < 0: requests arrive at their bag receive time
  double start = 0.0, duration = -1.0;
  std::string arrival = "bag";
  std::string gt_topic = "/ground_truth/odom";
  std::string fastlio_topic = "/Odometry";
  bool verbose = false;
  std::string scan_log;   ///< per-scan CSV (timing + long-map decision)
  std::string sigma_terms;   ///< binary covariance-term sidecar (calibration tooling)
  std::vector<std::string> witnesses;   ///< nav_msgs/Odometry topics fed as witness sources
  std::string cloud_dump; ///< binary dump of deskewed registration clouds (analysis only)
  double dump_from = 0.0, dump_to = -1.0;   ///< dump window [s from the first scan]
};

void usage()
{
  std::fprintf(stderr,
    "lo_replay --bag DIR [--robot anymal_c|default|stride_rig] [--sensor PRESET] [--compute PRESET]\n"
    "          [--out DIR] [--config FILE]...\n"
    "          [--set name=value]... [--requests-from TOPIC | --requests-imu TOPIC [--request-rate HZ]]\n"
    "          [--request-latency S] [--start S] [--duration S] [--arrival bag|stamp] [--gt TOPIC]\n"
    "          [--verbose] [--scan-log FILE] [--sigma-terms FILE] [--cloud-dump FILE [--dump-window S0:S1]]\n"
    "          [--witness TOPIC]...  (nav_msgs/Odometry feedback sources; set witness.count)\n"
    "  --cloud-dump FILE: per scan in the window (seconds from the first scan): t_ref, verdict,\n"
    "                     T_odom_lidar, T_odom_base (4x4 row-major doubles), n, n x float xyz\n"
    "                     (deskewed registration cloud, LiDAR frame at t_ref)\n"
    "  --request-latency S: deliver --requests-from requests at stamp + S (a backend that publishes\n"
    "                       NodeRequest at node creation) instead of their bag receive time\n");
}

std::uint64_t fnv(std::uint64_t h, const void * data, std::size_t n)
{
  const auto * p = static_cast<const unsigned char *>(data);
  for (std::size_t i = 0; i < n; ++i) {h ^= p[i]; h *= 1099511628211ULL;}
  return h;
}

template<typename T>
T deserialize(const std::shared_ptr<rosbag2_storage::SerializedBagMessage> & m)
{
  static rclcpp::Serialization<T> ser;
  rclcpp::SerializedMessage sm(*m->serialized_data);
  T out;
  ser.deserialize_message(&sm, &out);
  return out;
}

}  // namespace

int main(int argc, char ** argv)
{
  Args a;
  for (int i = 1; i < argc; ++i) {
    const std::string s = argv[i];
    auto next = [&]() -> std::string {
        if (i + 1 >= argc) {usage(); std::exit(2);}
        return argv[++i];
      };
    if (s == "--bag") {a.bag = next();}
    else if (s == "--out") {a.out = next();}
    else if (s == "--robot") {a.robot = next();}
    else if (s == "--sensor") {a.sensor = next();}
    else if (s == "--compute") {a.compute = next();}
    else if (s == "--config") {a.configs.push_back(next());}
    else if (s == "--set") {a.sets.push_back(next());}
    else if (s == "--requests-from") {a.requests_from = next();}
    else if (s == "--requests-imu") {a.requests_imu = next();}
    else if (s == "--request-rate") {a.request_rate = std::stod(next());}
    else if (s == "--request-latency") {a.request_latency = std::stod(next());}
    else if (s == "--start") {a.start = std::stod(next());}
    else if (s == "--duration") {a.duration = std::stod(next());}
    else if (s == "--arrival") {a.arrival = next();}
    else if (s == "--gt") {a.gt_topic = next();}
    else if (s == "--verbose") {a.verbose = true;}
    else if (s == "--scan-log") {a.scan_log = next();}
    else if (s == "--sigma-terms") {a.sigma_terms = next();}
    else if (s == "--cloud-dump") {a.cloud_dump = next();}
    else if (s == "--witness") {a.witnesses.push_back(next());}
    else if (s == "--dump-window") {
      const std::string w = next();
      const auto c = w.find(':');
      if (c == std::string::npos) {usage(); return 2;}
      a.dump_from = std::stod(w.substr(0, c));
      a.dump_to = std::stod(w.substr(c + 1));
    }
    else {usage(); return 2;}
  }
  if (a.bag.empty()) {usage(); return 2;}

  // ---- configuration: stride_ros default.yaml + sensor preset + compute preset + robot yaml + extra
  //      files + --set (the launch file's order)
  std::map<std::string, std::string> values;
  std::string err;
  const std::string share = ament_index_cpp::get_package_share_directory("stride_ros");
  std::vector<std::string> files = {share + "/config/default.yaml"};
  if (!a.sensor.empty()) {files.push_back(share + "/config/sensors/" + a.sensor + ".yaml");}
  if (!a.compute.empty()) {files.push_back(share + "/config/compute/" + a.compute + ".yaml");}
  if (a.robot != "default") {files.push_back(share + "/config/" + a.robot + ".yaml");}
  files.insert(files.end(), a.configs.begin(), a.configs.end());
  for (const auto & f : files) {
    if (!stride_ros::loadParamsYaml(f, "stride_lo", values, err)) {
      std::fprintf(stderr, "%s\n", err.c_str());
      return 2;
    }
  }
  for (const auto & kv : a.sets) {
    const auto eq = kv.find('=');
    if (eq == std::string::npos) {std::fprintf(stderr, "bad --set %s\n", kv.c_str()); return 2;}
    values[kv.substr(0, eq)] = kv.substr(eq + 1);
  }
  const bool requests = !a.requests_from.empty() || !a.requests_imu.empty();
  if (requests) {values["emit.mode"] = "request";}
  stride::Config cfg;
  std::vector<std::string> errors;
  stride_ros::applyToConfig(values, cfg, errors);
  auto get = [&](const std::string & k, const std::string & def) {
      const auto it = values.find(k);
      return it == values.end() ? def : it->second;
    };
  const std::string topic_lidar = get("topics.lidar", "/livox/lidar");
  const std::string topic_imu = get("topics.imu", "/livox/imu");
  const std::string topic_joints = get("topics.joints", "/joint_states");
  const std::string topic_graph = get("topics.graph_odom", "");
  // experiments: a separate pose source for deskew.translation odom_pose (Pipeline::addDeskewOdom)
  const std::string topic_deskew = get("topics.deskew_odom", "");
  const std::string frame_base = get("frames.base", "base");
  const std::string frame_lidar = get("frames.lidar", "livox_frame");
  const std::string frame_imu = get("frames.imu", "livox_frame");
  const std::string urdf_file = get("self_filter.urdf_file", "");
  stride_ros::PointCloud2Converter::Options pc2_opt;
  pc2_opt.time_field = get("pointcloud2.time_field", "auto");
  pc2_opt.time_unit = std::stod(get("pointcloud2.time_unit", "0"));

  // ---- pass 1: /tf_static -> extrinsics
  stride::Extrinsics ext = stride::extrinsicsFromConfig(cfg);
  std::vector<tf2_msgs::msg::TFMessage> tf_static;
  if (cfg.extrinsics.source == "tf") {
    rosbag2_cpp::Reader reader;
    reader.open(a.bag);
    rosbag2_storage::StorageFilter filter;
    filter.topics = {"/tf_static"};
    reader.set_filter(filter);
    tf2::BufferCore tf;
    while (reader.has_next()) {
      const auto msg = deserialize<tf2_msgs::msg::TFMessage>(reader.read_next());
      tf_static.push_back(msg);
      for (const auto & t : msg.transforms) {tf.setTransform(t, "bag", true);}
    }
    try {
      ext.T_base_lidar = stride_ros::toSE3(tf.lookupTransform(frame_base, frame_lidar, tf2::TimePointZero).transform);
      ext.T_lidar_imu = (frame_imu == frame_lidar) ? stride::SE3() :
        stride_ros::toSE3(tf.lookupTransform(frame_lidar, frame_imu, tf2::TimePointZero).transform);
    } catch (const std::exception & e) {
      std::fprintf(stderr, "extrinsics from the bag's /tf_static failed: %s\n", e.what());
      return 2;
    }
    auto vec7 = [](const stride::SE3 & T) {
        const Eigen::Quaterniond & q = T.unit_quaternion();
        return std::vector<double>{T.translation().x(), T.translation().y(), T.translation().z(),
          q.x(), q.y(), q.z(), q.w()};
      };
    cfg.extrinsics.base_lidar = vec7(ext.T_base_lidar);
    cfg.extrinsics.lidar_imu = vec7(ext.T_lidar_imu);
  }
  for (const auto & e : stride::validate(cfg)) {errors.push_back(e);}
  if (!errors.empty()) {
    for (const auto & e : errors) {std::fprintf(stderr, "config: %s\n", e.c_str());}
    return 2;
  }

  std::shared_ptr<stride::KinematicModel> kin;
  if (cfg.self_filter.enabled && !urdf_file.empty()) {
    std::ifstream f(urdf_file);
    std::stringstream ss;
    ss << f.rdbuf();
    kin = std::make_shared<stride::KinematicModel>();
    if (!stride_ros::kinematicsFromUrdf(ss.str(), frame_base, cfg.self_filter.link_radius,
      cfg.self_filter.foot_radius, *kin, err))
    {
      std::fprintf(stderr, "URDF: %s\n", err.c_str());
      return 2;
    }
  }
  std::unique_ptr<stride_ros::JointMapper> mapper;
  if (kin) {mapper = std::make_unique<stride_ros::JointMapper>(kin->jointNames());}

  stride::Pipeline pipeline(cfg, ext, kin);
  char hash[32];
  std::snprintf(hash, sizeof(hash), "%016" PRIx64, stride::configHash(cfg));
  std::printf("lo_replay: %s config %s, extrinsics base->lidar t=(%.3f %.3f %.3f)\n", a.bag.c_str(),
    hash, ext.T_base_lidar.translation().x(), ext.T_base_lidar.translation().y(),
    ext.T_base_lidar.translation().z());

  // ---- output bag
  std::filesystem::remove_all(a.out);
  rosbag2_cpp::Writer writer;
  {
    rosbag2_storage::StorageOptions so;
    so.uri = a.out;
    so.storage_id = "mcap";
    so.custom_data = {{"stride_config_hash", hash}, {"source_bag", a.bag}};
    writer.open(so, rosbag2_cpp::ConverterOptions{"cdr", "cdr"});
  }
  for (const auto & m : tf_static) {writer.write(m, "/tf_static", rclcpp::Time(0, 0, RCL_ROS_TIME));}

  // ---- pass 1b: request stamps, when they are delivered at stamp + latency
  const bool inject_requests = !a.requests_from.empty() && a.request_latency >= 0.0;
  std::vector<builtin_interfaces::msg::Time> request_stamps;
  if (inject_requests) {
    rosbag2_cpp::Reader rq_reader;
    rq_reader.open(a.bag);
    rosbag2_storage::StorageFilter filter;
    filter.topics = {a.requests_from};
    rq_reader.set_filter(filter);
    while (rq_reader.has_next()) {
      request_stamps.push_back(deserialize<nav_msgs::msg::Odometry>(rq_reader.read_next()).header.stamp);
    }
    std::sort(request_stamps.begin(), request_stamps.end(),
      [](const auto & x, const auto & y) {return stride_ros::toNs(x) < stride_ros::toNs(y);});
  }
  const stride::TimeNs request_latency = stride::fromSec(std::max(0.0, a.request_latency));
  std::size_t next_injected = 0;

  // ---- pass 2: replay
  rosbag2_cpp::Reader reader;
  reader.open(a.bag);
  {
    rosbag2_storage::StorageFilter filter;
    filter.topics = {topic_lidar, topic_imu, topic_joints, a.gt_topic, a.fastlio_topic};
    if (!topic_graph.empty()) {filter.topics.push_back(topic_graph);}
    if (!topic_deskew.empty()) {filter.topics.push_back(topic_deskew);}
    for (const auto & w : a.witnesses) {
      if (w != topic_graph) {filter.topics.push_back(w);}
    }
    if (!a.requests_from.empty() && !inject_requests) {filter.topics.push_back(a.requests_from);}
    if (!a.requests_imu.empty() && a.requests_imu != topic_imu) {filter.topics.push_back(a.requests_imu);}
    reader.set_filter(filter);
  }
  // The LiDAR topic's type in the bag decides the conversion: PointCloud2, or Livox CustomMsg
  // (livox_ros_driver2 or livox_ros_driver: same CDR layout).
  bool lidar_pc2 = false;
  for (const auto & tm : reader.get_all_topics_and_types()) {
    if (tm.name == topic_lidar) {lidar_pc2 = tm.type == "sensor_msgs/msg/PointCloud2";}
  }
#ifndef STRIDE_HAVE_LIVOX
  if (!lidar_pc2) {
    std::fprintf(stderr, "%s is not sensor_msgs/msg/PointCloud2 and this build has no "
      "livox_ros_driver2\n", topic_lidar.c_str());
    return 2;
  }
#endif
  stride_ros::PointCloud2Converter pc2_conv(pc2_opt);
  std::uint64_t input_errors = 0;
  // A converted scan: `pending` is processed next, `queued` follows it (--arrival stamp),
  // `incoming` takes the newest message. Swapped, never reallocated.
  struct HeldScan
  {
    std::vector<stride::RawPoint> pts;
    stride::RawScan scan;
    stride::TimeNs end{0}, arrival{0};
    bool full{false};
  };
  HeldScan pending, queued, incoming;
  for (HeldScan * h : {&pending, &queued, &incoming}) {
    h->pts.reserve(static_cast<std::size_t>(cfg.limits.max_raw_points));
  }
  std::uint64_t out_hash = 1469598103934665603ULL;
  std::uint64_t factors = 0, scans = 0, requests_fed = 0;
  stride::TimeNs t_first = -1, next_request = -1;
  const stride::TimeNs req_period = stride::fromSec(1.0 / a.request_rate);
  rclcpp::Serialization<stride_msgs::msg::LoFactor> ser_factor;
  // The CDR serializer skips alignment padding without writing it, so a fresh buffer hashes
  // whatever the allocator returned (seen on the Orin: same values, different hash, I59).
  // Serialize into one reused buffer that is zeroed first, so padding is always 0.
  rclcpp::SerializedMessage sm(4096);
  const auto wall0 = std::chrono::steady_clock::now();

  // Covariance-term sidecar (debug, calibration): per emitted factor, little endian:
  //   int64 t_i, int64 t_j [ns]; 7 x f64 T_ij (tx ty tz qx qy qz qw); u32 flags; u8 health;
  //   21 x f64 covariance (upper triangle, row major); u8 n; n x (u8 id, u8 mult, 21 x f64)
  std::FILE * sigma_out = nullptr;
  if (!a.sigma_terms.empty()) {
    sigma_out = std::fopen(a.sigma_terms.c_str(), "wb");
    if (sigma_out) {
      std::fwrite("STRSIG1\n", 1, 8, sigma_out);
      pipeline.setSigmaTerms(true);
    }
  }
  auto put_upper = [&](const stride::Mat6 & m) {
      double u[21];
      int k = 0;
      for (int r = 0; r < 6; ++r) {
        for (int c = r; c < 6; ++c) {u[k++] = m(r, c);}
      }
      std::fwrite(u, sizeof(double), 21, sigma_out);
    };
  auto drain_sigma_terms = [&]() {
      if (!sigma_out) {return;}
      const stride::SigmaTermsLog & lg = pipeline.sigmaTermsLog();
      for (int i = 0; i < lg.size; ++i) {
        const stride::SigmaTermsRecord & r = lg.items[static_cast<std::size_t>(i)];
        const std::int64_t ts[2] = {r.t_i, r.t_j};
        std::fwrite(ts, sizeof(std::int64_t), 2, sigma_out);
        const Eigen::Vector3d tr = r.T_ij.translation();
        const Eigen::Quaterniond q = r.T_ij.unit_quaternion();
        const double pose[7] = {tr.x(), tr.y(), tr.z(), q.x(), q.y(), q.z(), q.w()};
        std::fwrite(pose, sizeof(double), 7, sigma_out);
        std::fwrite(&r.flags, sizeof(std::uint32_t), 1, sigma_out);
        std::fwrite(&r.health, 1, 1, sigma_out);
        put_upper(r.covariance);
        const auto n = static_cast<std::uint8_t>(r.terms.n);
        std::fwrite(&n, 1, 1, sigma_out);
        for (int k = 0; k < r.terms.n; ++k) {
          const auto j = static_cast<std::size_t>(k);
          const std::uint8_t idm[2] = {r.terms.id[j], r.terms.mult[j]};
          std::fwrite(idm, 1, 2, sigma_out);
          put_upper(r.terms.M[j]);
        }
      }
      pipeline.clearSigmaTermsLog();
    };

  auto write_factors = [&](const stride::FactorList & list) {
      drain_sigma_terms();
      for (const stride::FactorOut & f : list) {
        const auto m = stride_ros::toMsg(f);
        writer.write(m, "/stride_lo/factor", rclcpp::Time(f.t_j, RCL_ROS_TIME));
        auto & raw_sm = sm.get_rcl_serialized_message();
        std::memset(raw_sm.buffer, 0, raw_sm.buffer_capacity);
        ser_factor.serialize_message(&m, &sm);
        out_hash = fnv(out_hash, sm.get_rcl_serialized_message().buffer, sm.size());
        ++factors;
      }
    };

  std::FILE * scan_log = nullptr;
  if (!a.scan_log.empty()) {
    scan_log = std::fopen(a.scan_log.c_str(), "w");
    if (scan_log) {
      std::fprintf(scan_log, "t_ref,verdict,total_ms,long_ms,long_status,long_overlap,long_inliers,"
        "long_chi2,raw_t,raw_r_deg,applied_t,applied_r_deg,conflict_ratio,dynamic_ratio,inserted,"
        "flushed,failed_submap,num_degenerate,map_voxels,old_share,guard_dev_m,"
        "guard_dev_deg,flags,reg_ms,extra_ms,map_ms,"
        // raw_t .. failed_submap above are long-map (I53) fields: 0 unless long_map.enable.
        // The columns below describe the main (local / persistent) map path.
        "map_updated,voxel,gate,inlier_ratio,residual_rms,seed_dev_t,gyro_dev_deg,graph_dev_m,resolve,reject_reason,state,chain_id,step_dt,solve_rx,solve_ry,solve_rz,solve_tx,solve_ty,solve_tz,seed_rx,seed_ry,seed_rz,seed_tx,seed_ty,seed_tz,num_registration,orient_rejected\n");
    }
  }
  std::FILE * cloud_dump = a.cloud_dump.empty() ? nullptr : std::fopen(a.cloud_dump.c_str(), "wb");
  std::vector<float> dump_xyz;
  stride::TimeNs first_scan_t = -1;
  std::vector<double> scan_ms;
  scan_ms.reserve(1 << 16);
  auto process_pending = [&]() {
      if (!pending.full) {return;}
      const stride::ScanResult & r = pipeline.process(pending.scan, pending.arrival);
      ++scans;
      scan_ms.push_back(r.timings.total);
      if (scan_log) {
        std::fprintf(scan_log, "%.6f,%s,%.3f,%.3f,%s,%d,%d,%.4g,%.5f,%.5f,%.5f,%.5f,%.4f,%.4f,%d,%d,%d,%d,%zu,%.4f,%.4f,%.3f,%u,%.2f,%.2f,%.2f,"
          "%d,%.3f,%.3f,%.4f,%.4f,%.4f,%.3f,%.4f,%d,%s,%s,%" PRIu64 ",%.4f,"
          "%.6f,%.6f,%.6f,%.5f,%.5f,%.5f,%.6f,%.6f,%.6f,%.5f,%.5f,%.5f,%d,%d\n",
          stride::toSec(r.t_ref), stride::toString(r.verdict), r.timings.total, r.timings.long_map,
          stride::toString(static_cast<stride::LongStatus>(r.long_status)), r.long_overlap, r.long_inliers,
          r.long_chi2, r.long_delta_raw.tail<3>().norm(), r.long_delta_raw.head<3>().norm() * stride::kRadToDeg,
          r.long_delta_applied.tail<3>().norm(), r.long_delta_applied.head<3>().norm() * stride::kRadToDeg,
          r.long_conflict_ratio, r.long_dynamic_ratio, r.long_inserted ? 1 : 0, r.long_flushed ? 1 : 0,
          r.long_failed_submap, r.num_degenerate, pipeline.localMap().size(), r.old_share,
          r.guard_dev_m, r.guard_dev_deg, r.flags, r.timings.registration, r.timings.extra_solves,
          r.timings.map, r.map_updated ? 1 : 0, r.voxel_size, r.gate, r.inlier_ratio, r.residual_rms,
          r.seed_dev_trans, r.gyro_dev_deg, r.graph_dev_m, r.resolve,
          stride::toString(r.reason), stride::toString(r.state), r.chain_id, r.step_dt,
          r.solve_step_base[0], r.solve_step_base[1], r.solve_step_base[2],
          r.solve_step_base[3], r.solve_step_base[4], r.solve_step_base[5],
          r.seed_step_base[0], r.seed_step_base[1], r.seed_step_base[2],
          r.seed_step_base[3], r.seed_step_base[4], r.seed_step_base[5],
          r.num_registration, r.num_orientation_rejected);
      }
      if (first_scan_t < 0) {first_scan_t = r.t_ref;}
      const double rel = stride::toSec(r.t_ref - first_scan_t);
      if (cloud_dump && rel >= a.dump_from && (a.dump_to < 0 || rel <= a.dump_to)) {
        const stride::Cloud & c = pipeline.deskewedCloud();
        const double t = stride::toSec(r.t_ref);
        const std::int32_t v = static_cast<std::int32_t>(r.verdict);
        const Eigen::Matrix<double, 4, 4, Eigen::RowMajor> Tl = r.T_odom_lidar.matrix();
        const Eigen::Matrix<double, 4, 4, Eigen::RowMajor> Tb = r.T_odom_base.matrix();
        const std::int32_t n = static_cast<std::int32_t>(c.size());
        dump_xyz.resize(3 * c.size());
        for (std::size_t i = 0; i < c.size(); ++i) {
          for (int k = 0; k < 3; ++k) {dump_xyz[3 * i + k] = static_cast<float>(c.points[i](k));}
        }
        std::fwrite(&t, sizeof t, 1, cloud_dump);
        std::fwrite(&v, sizeof v, 1, cloud_dump);
        std::fwrite(Tl.data(), sizeof(double), 16, cloud_dump);
        std::fwrite(Tb.data(), sizeof(double), 16, cloud_dump);
        std::fwrite(&n, sizeof n, 1, cloud_dump);
        std::fwrite(dump_xyz.data(), sizeof(float), dump_xyz.size(), cloud_dump);
      }
      write_factors(r.factors);
      if (r.pose_valid) {
        const auto o = stride_ros::toOdometry(r, "stride_odom", frame_base);
        writer.write(o, "/stride_lo/odometry", rclcpp::Time(r.t_ref, RCL_ROS_TIME));
        out_hash = fnv(out_hash, r.T_odom_base.data(), 7 * sizeof(double));
      }
      if (a.verbose) {
        std::printf("t=%9.3f %-10s %-8s %-24s reg=%5d inl=%.2f res=%.4f it=%d/%d deg=%d v=%.2f "
          "gate=%.3f emin=%.4f fac=%d %.1fms flags=0x%x dev=%.3fm/%.2fdeg step=%.3fm/%.2fdeg gyro=%.3fdeg/%.3fs imuhead=%.2fms end=%.2fms graph=%.3fm wit=%.3fm/%.2fdeg\n",
          stride::toSec(r.t_ref), stride::toString(r.state),
          stride::toString(r.verdict), stride::toString(r.reason), r.num_registration, r.inlier_ratio,
          r.residual_rms, r.iterations_coarse, r.iterations_fine, r.num_degenerate, r.voxel_size,
          r.gate, r.eigenvalues[0], r.factors.size, r.timings.total, r.flags, r.seed_dev_trans,
          r.seed_dev_rot_deg, r.max_step_trans, r.max_step_rot_deg, r.gyro_dev_deg, r.gyro_dt, r.imu_head_ms, r.scan_end_ms, r.graph_dev_m, r.witness_dev_m, r.witness_dev_deg);
      }
      pending.full = false;
    };

  auto promote = [&]() {
      if (pending.full || !queued.full) {return;}
      std::swap(pending, queued);
      queued.full = false;
    };

  auto inject_until = [&](stride::TimeNs now) {
      while (next_injected < request_stamps.size() &&
        stride_ros::toNs(request_stamps[next_injected]) + request_latency <= now)
      {
        const auto & st = request_stamps[next_injected++];
        pipeline.addNodeRequest(stride_ros::toNs(st));
        stride_msgs::msg::NodeRequest rq;
        rq.stamp = st;
        writer.write(rq, "/stride_lo/node_request", rclcpp::Time(st));
        ++requests_fed;
        write_factors(pipeline.answerRequests());
      }
    };

  while (reader.has_next()) {
    const auto bm = reader.read_next();
    const std::string & topic = bm->topic_name;
    const stride::TimeNs recv = static_cast<stride::TimeNs>(bm->recv_timestamp);
    if (inject_requests) {inject_until(recv);}
    if (!topic_deskew.empty() && topic == topic_deskew) {
      pipeline.addDeskewOdom(stride_ros::toGraphOdom(deserialize<nav_msgs::msg::Odometry>(bm)));
      if (topic != a.gt_topic && topic != topic_graph) {continue;}
    }
    if (topic == a.gt_topic || topic == a.fastlio_topic) {
      // copied for the evaluation (written with their own stamps as log time)
      const auto m = deserialize<nav_msgs::msg::Odometry>(bm);
      writer.write(m, topic, rclcpp::Time(m.header.stamp));
      continue;
    }
    if (topic == topic_lidar) {
      bool ok = true;
      if (lidar_pc2) {
        const auto msg = deserialize<sensor_msgs::msg::PointCloud2>(bm);
        const auto st = pc2_conv.convert(msg, incoming.pts, incoming.scan);
        if (st != stride_ros::PointCloud2Converter::Status::OK) {
          if (input_errors++ == 0) {
            std::fprintf(stderr, "PointCloud2 scan dropped: %s\n", stride_ros::PointCloud2Converter::toString(st));
          }
          ok = false;
        }
      } else {
#ifdef STRIDE_HAVE_LIVOX
        incoming.scan = stride_ros::toRawScan(deserialize<livox_ros_driver2::msg::CustomMsg>(bm), incoming.pts);
#endif
      }
      if (!ok) {continue;}
      const stride::TimeNs t0 = incoming.scan.t0;
      if (t_first < 0) {t_first = t0;}
      if (stride::toSec(t0 - t_first) < a.start) {continue;}
      if (a.duration > 0 && stride::toSec(t0 - t_first) > a.start + a.duration) {break;}
      std::uint32_t max_off = 0;
      for (std::size_t i = 0; i < incoming.scan.size; ++i) {
        max_off = std::max(max_off, incoming.scan.points[i].offset_ns);
      }
      incoming.end = t0 + static_cast<stride::TimeNs>(max_off);
      // --arrival stamp: a driver publishes when the revolution is complete, not at its last valid
      // return. A spinning LiDAR's last return moves by milliseconds from scan to scan (no return
      // at the end azimuth), which the clock-skew rule reads as an unstable clock (Hilti 2022:
      // 102 of 740 scans rejected). Arrive at the nominal scan end, or later if points run over.
      incoming.arrival = (a.arrival == "stamp") ?
        std::max(incoming.end, t0 + stride::fromSec(cfg.scan.period)) : recv;
      incoming.full = true;
      if (a.arrival == "stamp" && pending.full) {
        // Bags logged at the scan START stamp (e.g. rosbags-converted ROS 1 bags) hold the next
        // scan before the IMU that covers this one: wait for the IMU, at most one scan (I42).
        if (queued.full) {
          process_pending();
          promote();
        }
        std::swap(queued, incoming);
        incoming.full = false;
        continue;
      }
      process_pending();   // a newer scan arrived: the previous one goes now (IMU gap if any)
      std::swap(pending, incoming);
      incoming.full = false;
      continue;
    }
    if (topic == topic_imu || topic == a.requests_imu) {
      const auto m = deserialize<sensor_msgs::msg::Imu>(bm);
      const stride::TimeNs t = stride_ros::toNs(m.header.stamp);
      if (topic == topic_imu) {pipeline.addImu(stride_ros::toImuSample(m), a.arrival == "stamp" ? t : recv);}
      if (topic == a.requests_imu) {
        // like factor_graph_estimator: a keyframe every 1/rate s on an IMU stamp
        if (next_request < 0) {next_request = t;}
        if (t + 1000000 >= next_request) {
          pipeline.addNodeRequest(t);
          write_factors(pipeline.answerRequests());
          stride_msgs::msg::NodeRequest rq;
          rq.stamp = m.header.stamp;
          writer.write(rq, "/stride_lo/node_request", rclcpp::Time(t, RCL_ROS_TIME));
          ++requests_fed;
          next_request += req_period;
          if (next_request <= t) {next_request = t + req_period;}
        }
      }
    } else if (topic == topic_joints) {
      const auto m = deserialize<sensor_msgs::msg::JointState>(bm);
      stride::JointSample s;
      if (mapper) {
        mapper->convert(m, s);
      } else {
        s.t = stride_ros::toNs(m.header.stamp);
        s.n = static_cast<int>(std::min<std::size_t>(m.position.size(), stride::kMaxJoints));
        s.has_velocity = m.velocity.size() == m.position.size() && !m.velocity.empty();
        for (int j = 0; j < s.n; ++j) {s.q[j] = m.position[j]; s.qd[j] = s.has_velocity ? m.velocity[j] : 0.0;}
      }
      pipeline.addJoints(s);
    } else if (topic == topic_graph || std::find(a.witnesses.begin(), a.witnesses.end(), topic) !=
      a.witnesses.end())
    {
      const auto g = stride_ros::toGraphOdom(deserialize<nav_msgs::msg::Odometry>(bm));
      if (topic == topic_graph) {pipeline.addGraphOdom(g);}
      for (std::size_t i = 0; i < a.witnesses.size(); ++i) {
        if (a.witnesses[i] == topic) {pipeline.addWitness(static_cast<int>(i), g);}
      }
    } else if (topic == a.requests_from) {
      const auto m = deserialize<nav_msgs::msg::Odometry>(bm);
      pipeline.addNodeRequest(stride_ros::toNs(m.header.stamp));
      write_factors(pipeline.answerRequests());   // requests arriving after their scan
      stride_msgs::msg::NodeRequest rq;
      rq.stamp = m.header.stamp;
      writer.write(rq, "/stride_lo/node_request", rclcpp::Time(m.header.stamp));
      ++requests_fed;
    }
    // the pending scan goes as soon as the IMU covers it
    while (pending.full && pipeline.coverage(pending.end) == stride::Pipeline::Coverage::READY) {
      process_pending();
      promote();
    }
  }
  process_pending();
  promote();
  process_pending();
  if (inject_requests) {inject_until(std::numeric_limits<stride::TimeNs>::max() / 2);}
  writer.close();
  if (scan_log) {std::fclose(scan_log);}
  if (sigma_out) {
    drain_sigma_terms();
    std::fclose(sigma_out);
    const stride::SigmaTermsLog & lg = pipeline.sigmaTermsLog();
    if (lg.dropped > 0) {
      std::fprintf(stderr, "lo_replay: sigma terms: %" PRIu64 " records dropped (log full)\n",
        lg.dropped);
    }
  }
  if (cloud_dump) {std::fclose(cloud_dump);}
  pipeline.updatePercentiles();
  auto whole_pct = [&](double p) {
      if (scan_ms.empty()) {return 0.0;}
      std::vector<double> v = scan_ms;
      const auto k = static_cast<std::size_t>(std::lround(p * static_cast<double>(v.size() - 1)));
      std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(k), v.end());
      return v[k];
    };
  struct rusage ru {};
  getrusage(RUSAGE_SELF, &ru);
  const double peak_rss_mb = static_cast<double>(ru.ru_maxrss) / 1024.0;   // Linux: kB
  const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count();
  const stride::Diagnostics & d = pipeline.diagnostics();

  char outhash[32];
  std::snprintf(outhash, sizeof(outhash), "%016" PRIx64, out_hash);
  std::ofstream js(a.out + "/summary.json");
  js << "{\n"
     << "  \"bag\": \"" << a.bag << "\",\n"
     << "  \"config_hash\": \"" << hash << "\",\n"
     << "  \"output_hash\": \"" << outhash << "\",\n"
     << "  \"input_errors\": " << input_errors << ",\n"
     << "  \"scans\": " << d.scans << ", \"accepted\": " << d.accepted << ", \"degraded\": " << d.degraded
     << ", \"rejected\": " << d.rejected << ", \"skipped\": " << d.skipped << ",\n"
     << "  \"factors\": " << factors << ", \"requests_fed\": " << requests_fed
     << ", \"requests_answered\": " << d.requests_answered << ", \"availability\": " << d.availability() << ",\n"
     << "  \"losts\": " << d.losts << ", \"recoveries\": " << d.recoveries << ", \"chain_breaks\": " << d.chain_breaks << ",\n"
     << "  \"reinit_kept\": " << d.reinit_kept << ", \"moving_init\": " << (d.moving_init ? "true" : "false") << ",\n"
     << "  \"reinit_place_attempts\": " << d.reinit_place_attempts << ", \"reinit_place_inlier_ratio\": " << d.reinit_place_inlier_ratio
     << ", \"reinit_place_inlier_needed\": " << d.reinit_place_inlier_needed << ", \"reinit_place_residual_ratio\": " << d.reinit_place_residual_ratio << ",\n"
     << "  \"timing_median_ms\": " << d.timing_median_ms << ", \"timing_p99_ms\": " << d.timing_p99_ms
     << ", \"timing_max_ms\": " << d.timing_max_ms << ",\n"
     << "  \"deskew_fallbacks\": " << d.deskew_fallbacks << ", \"blocked_scans\": " << d.blocked_scans << ",\n"
     << "  \"graph_gated\": " << d.graph_gated << ", \"requests_missed\": " << d.requests_missed << ",\n"
     << "  \"reject_reasons\": {";
  bool first = true;
  for (std::size_t r = 1; r < d.reject_reasons.size(); ++r) {
    if (!d.reject_reasons[r]) {continue;}
    js << (first ? "" : ", ") << "\"" << stride::toString(static_cast<stride::RejectReason>(r)) << "\": " << d.reject_reasons[r];
    first = false;
  }
  js << "},\n  \"timing_all_p50_ms\": " << whole_pct(0.5) << ", \"timing_all_p99_ms\": "
     << whole_pct(0.99) << ", \"peak_rss_mb\": " << peak_rss_mb << ",\n";
  if (cfg.long_map.enable) {
    js << "  \"long_map\": {\"flushes\": " << d.long_flushes << ", \"resets\": " << d.long_resets
       << ", \"inserted\": " << d.long_inserted << ", \"voxels_end\": " << d.long_voxels
       << ", \"promoted_end\": " << d.long_promoted << ", \"status\": {";
    bool f1 = true;
    for (std::size_t k = 0; k < d.long_status.size(); ++k) {
      js << (f1 ? "" : ", ") << "\"" << stride::toString(static_cast<stride::LongStatus>(k)) << "\": "
         << d.long_status[k];
      f1 = false;
    }
    js << "}},\n";
  }
  js << "  \"wall_s\": " << wall << "\n}\n";
  js.close();
  std::printf("lo_replay: %" PRIu64 " scans, %" PRIu64 " factors (acc %" PRIu64 " deg %" PRIu64 " rej %" PRIu64
    "), losts %" PRIu64 ", chain breaks %" PRIu64 ", t_med %.1f ms p99 %.1f ms, %.1f s wall, output %s\n",
    scans, factors, d.accepted, d.degraded, d.rejected, d.losts, d.chain_breaks, d.timing_median_ms,
    d.timing_p99_ms, wall, outhash);
  if (d.rejected) {
    std::printf("  rejects:");
    for (std::size_t r = 1; r < d.reject_reasons.size(); ++r) {
      if (d.reject_reasons[r]) {std::printf(" %s=%" PRIu64, stride::toString(static_cast<stride::RejectReason>(r)), d.reject_reasons[r]);}
    }
    std::printf("\n");
  }
  return 0;
}
