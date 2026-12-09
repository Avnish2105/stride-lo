// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// lio_offline: run LioBackend on a recorded bag + STRIDE's output bag, deterministically.
//
//   ros2 run stride_lio_example lio_offline --bag <original bag> --stride <STRIDE output bag>
//       --out <prefix> [--legs] [--acc-noise 0.3162] ... (see usage())
//
// Inputs: /livox/imu, /tf_static (and /bridge/odom with --legs) from the original bag;
// /stride_lo/factor and /stride_lo/node_request from the STRIDE bag (lo_replay output).
// All messages are merged by an arrival time and fed to the backend in that order:
//   IMU, leg odometry: header stamp;  node request: its stamp (an IMU stamp);
//   factor: stamp_j + --lo-latency (lo_replay logs factors at stamp_j; the factor really exists
//   once the scan containing stamp_j is complete, ~0.1 s later). The latency only decides when a
//   node without a factor is given up on (causal output IMU-only), not the estimates themselves.
// Outputs (base frame, T_w_base = T_w_imu * imu_T_base):
//   <prefix>.tum            causal estimate per node (9th column: smoother epoch)
//   <prefix>_smoothed.tum   estimate when the node leaves the fixed-lag window
//   <prefix>.timing.csv     wall time per smoother update [ms] (not deterministic, by nature)
//   <prefix>.stats.json     parameters, input counts, backend statistics (deterministic)
// Same inputs -> byte-identical .tum / _smoothed.tum / .stats.json.
#include <algorithm>
#include <chrono>
#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <stride_msgs/msg/lo_factor.hpp>
#include <stride_msgs/msg/node_request.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/storage_filter.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2/buffer_core.h>
#include <tf2_msgs/msg/tf_message.hpp>

#include "stride_lio_example/lio_backend.hpp"

namespace {

struct Args
{
  std::string bag, stride, out;
  std::string imu_topic = "/livox/imu", leg_topic = "/bridge/odom";
  std::string factor_topic = "/stride_lo/factor", request_topic = "/stride_lo/node_request";
  std::string imu_frame = "livox_imu", base_frame = "base";
  double lo_latency = 0.1;
  bool states = false;   ///< also write <prefix>.states.csv (velocity, bias of every causal node)
  stride_lio::Params p;
};

void usage()
{
  const stride_lio::Params d;
  std::fprintf(stderr,
    "lio_offline --bag DIR --stride DIR --out PREFIX [options]\n"
    "  inputs : --imu-topic %s --leg-topic %s --factor-topic %s --request-topic %s\n"
    "           --imu-frame %s --base-frame %s --lo-latency 0.1 --states\n"
    "  imu    : --gravity %g --acc-noise %g --gyro-noise %g --acc-bias-rw %g --gyro-bias-rw %g\n"
    "           --integration-cov %g --imu-time-offset %g\n"
    "  lo     : --no-low-confidence --robust none|huber|cauchy --robust-k %g --cov-scale %g\n"
    "  legs   : --legs --leg-sigma-trans %g --leg-sigma-rot %g --leg-max-gap %g\n"
    "  init   : --init-window %g --no-init-gyro-bias --prior-sigma-tilt %g --prior-sigma-vel %g\n"
    "           --prior-sigma-acc-bias %g --prior-sigma-gyro-bias %g\n"
    "  solver : --lag %g --relin-threshold %g --iterations %d --causal-wait-nodes %d\n",
    "/livox/imu", "/bridge/odom", "/stride_lo/factor", "/stride_lo/node_request", "livox_imu", "base",
    d.gravity, d.acc_noise, d.gyro_noise, d.acc_bias_rw, d.gyro_bias_rw, d.integration_cov,
    d.imu_time_offset, d.robust_k, d.cov_scale, d.leg_sigma_trans, d.leg_sigma_rot, d.leg_max_gap,
    d.init_window, d.prior_sigma_tilt, d.prior_sigma_vel, d.prior_sigma_acc_bias,
    d.prior_sigma_gyro_bias, d.lag, d.relinearize_threshold, d.iterations, d.causal_wait_nodes);
}

bool parse(int argc, char ** argv, Args & a)
{
  stride_lio::Params & p = a.p;
  std::map<std::string, double *> dbl = {
    {"--gravity", &p.gravity}, {"--acc-noise", &p.acc_noise}, {"--gyro-noise", &p.gyro_noise},
    {"--acc-bias-rw", &p.acc_bias_rw}, {"--gyro-bias-rw", &p.gyro_bias_rw},
    {"--integration-cov", &p.integration_cov}, {"--imu-time-offset", &p.imu_time_offset},
    {"--robust-k", &p.robust_k}, {"--cov-scale", &p.cov_scale},
    {"--leg-sigma-trans", &p.leg_sigma_trans}, {"--leg-sigma-rot", &p.leg_sigma_rot},
    {"--leg-max-gap", &p.leg_max_gap}, {"--init-window", &p.init_window},
    {"--prior-sigma-tilt", &p.prior_sigma_tilt}, {"--prior-sigma-vel", &p.prior_sigma_vel},
    {"--prior-sigma-acc-bias", &p.prior_sigma_acc_bias},
    {"--prior-sigma-gyro-bias", &p.prior_sigma_gyro_bias}, {"--lag", &p.lag},
    {"--relin-threshold", &p.relinearize_threshold}, {"--lo-latency", &a.lo_latency}};
  std::map<std::string, int *> ints = {
    {"--iterations", &p.iterations}, {"--causal-wait-nodes", &p.causal_wait_nodes}};
  std::map<std::string, std::string *> strs = {
    {"--bag", &a.bag}, {"--stride", &a.stride}, {"--out", &a.out}, {"--imu-topic", &a.imu_topic},
    {"--leg-topic", &a.leg_topic}, {"--factor-topic", &a.factor_topic},
    {"--request-topic", &a.request_topic}, {"--imu-frame", &a.imu_frame},
    {"--base-frame", &a.base_frame}};
  for (int i = 1; i < argc; ++i) {
    const std::string k = argv[i];
    if (k == "--legs") {p.use_legs = true; continue;}
    if (k == "--no-low-confidence") {p.accept_low_confidence = false; continue;}
    if (k == "--no-init-gyro-bias") {p.init_gyro_bias = false; continue;}
    if (k == "--states") {a.states = true; continue;}
    if (k == "-h" || k == "--help") {return false;}
    if (i + 1 >= argc) {
      std::fprintf(stderr, "missing value for %s\n", k.c_str());
      return false;
    }
    const char * v = argv[++i];
    if (k == "--robust") {
      const auto r = stride_lio::robustFromString(v);
      if (!r) {std::fprintf(stderr, "--robust: none|huber|cauchy\n"); return false;}
      p.robust = *r;
    } else if (auto d = dbl.find(k); d != dbl.end()) {
      char * end = nullptr;
      *d->second = std::strtod(v, &end);
      if (end == v || *end != '\0') {std::fprintf(stderr, "bad number for %s: %s\n", k.c_str(), v); return false;}
    } else if (auto n = ints.find(k); n != ints.end()) {
      *n->second = std::atoi(v);
    } else if (auto s = strs.find(k); s != strs.end()) {
      *s->second = v;
    } else {
      std::fprintf(stderr, "unknown option %s\n", k.c_str());
      return false;
    }
  }
  if (a.bag.empty() || a.stride.empty() || a.out.empty()) {
    std::fprintf(stderr, "--bag, --stride and --out are required\n");
    return false;
  }
  return true;
}

template<class T>
T deserialize(const rosbag2_storage::SerializedBagMessage & m)
{
  static rclcpp::Serialization<T> ser;
  rclcpp::SerializedMessage sm(*m.serialized_data);
  T out;
  ser.deserialize_message(&sm, &out);
  return out;
}

std::int64_t ns(const builtin_interfaces::msg::Time & t) {return stride_gtsam::stampNs(t);}

gtsam::Pose3 toPose3(const geometry_msgs::msg::Pose & p)
{
  return gtsam::Pose3(gtsam::Rot3::Quaternion(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z),
    gtsam::Point3(p.position.x, p.position.y, p.position.z));
}

struct Event
{
  std::int64_t t;
  int type;   // 0 IMU, 1 leg, 2 request, 3 factor (tie order)
  std::size_t idx;
};

bool writeTum(const std::string & path, std::vector<stride_lio::NodeEstimate> v, const stride_lio::LioBackend & be)
{
  std::stable_sort(v.begin(), v.end(), [](const auto & x, const auto & y) {return x.t_ns < y.t_ns;});
  FILE * f = std::fopen(path.c_str(), "w");
  if (!f) {return false;}
  std::fprintf(f, "# timestamp x y z qx qy qz qw segment\n");
  for (const auto & e : v) {
    const gtsam::Pose3 T = be.toBase(e.T_w_imu);
    gtsam::Quaternion q = T.rotation().toQuaternion();
    if (q.w() < 0) {q.coeffs() *= -1.0;}
    std::fprintf(f, "%" PRId64 ".%09" PRId64 " %.6f %.6f %.6f %.9f %.9f %.9f %.9f %" PRIu64 "\n",
      static_cast<std::int64_t>(e.t_ns / 1000000000LL),
      static_cast<std::int64_t>(e.t_ns % 1000000000LL), T.x(), T.y(), T.z(), q.x(), q.y(), q.z(), q.w(),
      e.epoch);
  }
  std::fclose(f);
  return true;
}

}  // namespace

int main(int argc, char ** argv)
{
  Args a;
  if (!parse(argc, argv, a)) {
    usage();
    return 2;
  }

  // ---- original bag: IMU, tf_static, leg odometry
  std::vector<std::int64_t> imu_t;
  std::vector<gtsam::Vector3> imu_acc, imu_gyro;
  std::vector<std::int64_t> leg_t;
  std::vector<gtsam::Pose3> leg_T;
  tf2::BufferCore tf;
  bool have_tf = false;
  {
    rosbag2_cpp::Reader r;
    r.open(a.bag);
    rosbag2_storage::StorageFilter filter;
    filter.topics = {a.imu_topic, "/tf_static"};
    if (a.p.use_legs) {filter.topics.push_back(a.leg_topic);}
    r.set_filter(filter);
    while (r.has_next()) {
      const auto bm = r.read_next();
      if (bm->topic_name == a.imu_topic) {
        const auto m = deserialize<sensor_msgs::msg::Imu>(*bm);
        imu_t.push_back(ns(m.header.stamp));
        imu_acc.emplace_back(m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z);
        imu_gyro.emplace_back(m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z);
      } else if (bm->topic_name == "/tf_static") {
        const auto m = deserialize<tf2_msgs::msg::TFMessage>(*bm);
        for (const auto & t : m.transforms) {tf.setTransform(t, "bag", true);}
        have_tf = true;
      } else if (bm->topic_name == a.leg_topic) {
        const auto m = deserialize<nav_msgs::msg::Odometry>(*bm);
        leg_t.push_back(ns(m.header.stamp));
        leg_T.push_back(toPose3(m.pose.pose));
      }
    }
  }
  gtsam::Pose3 imu_T_base;
  if (a.imu_frame != a.base_frame) {
    if (!have_tf) {
      std::fprintf(stderr, "no /tf_static in %s\n", a.bag.c_str());
      return 1;
    }
    try {
      const auto ts = tf.lookupTransform(a.imu_frame, a.base_frame, tf2::TimePointZero);
      const auto & q = ts.transform.rotation;
      const auto & t = ts.transform.translation;
      imu_T_base = gtsam::Pose3(gtsam::Rot3::Quaternion(q.w, q.x, q.y, q.z), gtsam::Point3(t.x, t.y, t.z));
    } catch (const std::exception & e) {
      std::fprintf(stderr, "tf %s <- %s: %s\n", a.imu_frame.c_str(), a.base_frame.c_str(), e.what());
      return 1;
    }
  }

  // ---- STRIDE bag: factors and node requests
  std::vector<stride_msgs::msg::LoFactor> factors;
  std::vector<std::int64_t> requests;
  {
    rosbag2_cpp::Reader r;
    r.open(a.stride);
    rosbag2_storage::StorageFilter filter;
    filter.topics = {a.factor_topic, a.request_topic};
    r.set_filter(filter);
    while (r.has_next()) {
      const auto bm = r.read_next();
      if (bm->topic_name == a.factor_topic) {
        factors.push_back(deserialize<stride_msgs::msg::LoFactor>(*bm));
      } else {
        requests.push_back(ns(deserialize<stride_msgs::msg::NodeRequest>(*bm).stamp));
      }
    }
  }
  std::printf("lio_offline: %zu IMU, %zu requests, %zu factors, %zu leg odometry; imu_T_base t=(%.3f %.3f %.3f)\n",
    imu_t.size(), requests.size(), factors.size(), leg_t.size(), imu_T_base.x(), imu_T_base.y(),
    imu_T_base.z());

  // ---- merge by arrival time
  std::vector<Event> ev;
  ev.reserve(imu_t.size() + leg_t.size() + requests.size() + factors.size());
  for (std::size_t i = 0; i < imu_t.size(); ++i) {ev.push_back({imu_t[i], 0, i});}
  for (std::size_t i = 0; i < leg_t.size(); ++i) {ev.push_back({leg_t[i], 1, i});}
  for (std::size_t i = 0; i < requests.size(); ++i) {ev.push_back({requests[i], 2, i});}
  const std::int64_t lat = static_cast<std::int64_t>(std::llround(a.lo_latency * 1e9));
  for (std::size_t i = 0; i < factors.size(); ++i) {ev.push_back({ns(factors[i].stamp_j) + lat, 3, i});}
  std::stable_sort(ev.begin(), ev.end(), [](const Event & x, const Event & y) {
      return x.t != y.t ? x.t < y.t : x.type < y.type;
    });

  stride_lio::LioBackend be(a.p, imu_T_base);
  std::vector<stride_lio::NodeEstimate> causal, smoothed;
  const auto wall0 = std::chrono::steady_clock::now();
  for (const Event & e : ev) {
    switch (e.type) {
      case 0: be.addImu(imu_t[e.idx], imu_acc[e.idx], imu_gyro[e.idx]); break;
      case 1: be.addLegOdom(leg_t[e.idx], leg_T[e.idx]); break;
      case 2: be.addNodeRequest(requests[e.idx]); break;
      default: be.addLoFactor(factors[e.idx]); break;
    }
  }
  be.finish();
  const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count();
  causal = be.takeCausal();
  smoothed = be.takeSmoothed();
  std::vector<double> ms = be.takeUpdateMs();

  if (!writeTum(a.out + ".tum", causal, be) || !writeTum(a.out + "_smoothed.tum", smoothed, be)) {
    std::fprintf(stderr, "cannot write %s.tum\n", a.out.c_str());
    return 1;
  }
  if (a.states) {
    if (FILE * f = std::fopen((a.out + ".states.csv").c_str(), "w")) {
      std::fprintf(f, "# t,vx,vy,vz,bax,bay,baz,bgx,bgy,bgz,lo,epoch (causal, world velocity of the IMU)\n");
      for (const auto & e : causal) {
        const gtsam::Vector3 ba = e.bias.accelerometer(), bg = e.bias.gyroscope();
        std::fprintf(f, "%.9f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.6f,%.6f,%.6f,%d,%llu\n",
          static_cast<double>(e.t_ns) * 1e-9, e.v_w.x(), e.v_w.y(), e.v_w.z(), ba.x(), ba.y(), ba.z(),
          bg.x(), bg.y(), bg.z(), e.lo ? 1 : 0, static_cast<unsigned long long>(e.epoch));
      }
      std::fclose(f);
    }
  }
  if (FILE * f = std::fopen((a.out + ".timing.csv").c_str(), "w")) {
    std::fprintf(f, "# stride_lio_example smoother update wall time [ms], one per update\n");
    for (double v : ms) {std::fprintf(f, "%.4f\n", v);}
    std::fclose(f);
  }
  const stride_lio::Stats & s = be.stats();
  const stride_lio::Params & p = a.p;
  if (FILE * f = std::fopen((a.out + ".stats.json").c_str(), "w")) {
    std::fprintf(f, "{\n  \"params\": {\n");
    std::fprintf(f,
      "    \"gravity\": %.10g, \"acc_noise\": %.10g, \"gyro_noise\": %.10g, \"acc_bias_rw\": %.10g,\n"
      "    \"gyro_bias_rw\": %.10g, \"integration_cov\": %.10g, \"imu_time_offset\": %.10g,\n"
      "    \"accept_low_confidence\": %s, \"robust\": \"%s\", \"robust_k\": %.10g, \"cov_scale\": %.10g,\n"
      "    \"use_legs\": %s, \"leg_sigma_trans\": %.10g, \"leg_sigma_rot\": %.10g, \"leg_max_gap\": %.10g,\n"
      "    \"init_window\": %.10g, \"init_gyro_bias\": %s, \"prior_sigma_tilt\": %.10g,\n"
      "    \"prior_sigma_vel\": %.10g, \"prior_sigma_acc_bias\": %.10g, \"prior_sigma_gyro_bias\": %.10g,\n"
      "    \"lag\": %.10g, \"relinearize_threshold\": %.10g, \"iterations\": %d, \"causal_wait_nodes\": %d,\n"
      "    \"lo_latency\": %.10g\n  },\n",
      p.gravity, p.acc_noise, p.gyro_noise, p.acc_bias_rw, p.gyro_bias_rw, p.integration_cov,
      p.imu_time_offset, p.accept_low_confidence ? "true" : "false", stride_lio::toString(p.robust),
      p.robust_k, p.cov_scale, p.use_legs ? "true" : "false", p.leg_sigma_trans, p.leg_sigma_rot,
      p.leg_max_gap, p.init_window, p.init_gyro_bias ? "true" : "false", p.prior_sigma_tilt,
      p.prior_sigma_vel, p.prior_sigma_acc_bias, p.prior_sigma_gyro_bias, p.lag,
      p.relinearize_threshold, p.iterations, p.causal_wait_nodes, a.lo_latency);
    const auto u = [](std::uint64_t v) {return static_cast<unsigned long long>(v);};
    std::fprintf(f,
      "  \"inputs\": {\"imu\": %zu, \"requests\": %zu, \"factors\": %zu, \"leg_odometry\": %zu},\n"
      "  \"imu_T_base\": [%.9f, %.9f, %.9f],\n"
      "  \"stats\": {\n"
      "    \"imu\": %llu, \"imu_rejected\": %llu, \"imu_gaps\": %llu,\n"
      "    \"node_requests\": %llu, \"requests_rejected\": %llu, \"nodes\": %llu, \"nodes_in_graph\": %llu,\n"
      "    \"lo_received\": %llu, \"lo_used\": %llu, \"lo_degraded\": %llu, \"lo_low_confidence\": %llu,\n"
      "    \"lo_drop_stale\": %llu, \"lo_drop_out_of_order\": %llu, \"lo_drop_low_confidence\": %llu,\n"
      "    \"lo_drop_not_spd\": %llu, \"lo_drop_unmatched\": %llu, \"lo_drop_before_init\": %llu,\n"
      "    \"lo_drop_outside_window\": %llu, \"lo_drop_solver\": %llu,\n"
      "    \"chain_breaks\": %llu, \"restarts\": %llu, \"inits\": %llu, \"updates\": %llu,\n"
      "    \"leg_received\": %llu, \"leg_used\": %llu, \"leg_skipped\": %llu,\n"
      "    \"causal\": %zu, \"causal_lo\": %llu, \"causal_imu_only\": %llu, \"smoothed\": %zu,\n"
      "    \"last_restart_reason\": \"%s\"\n  }\n}\n",
      imu_t.size(), requests.size(), factors.size(), leg_t.size(), imu_T_base.x(), imu_T_base.y(),
      imu_T_base.z(), u(s.imu), u(s.imu_rejected), u(s.imu_gaps), u(s.node_requests),
      u(s.requests_rejected), u(s.nodes), u(s.nodes_in_graph), u(s.lo_received), u(s.lo_used),
      u(s.lo_degraded), u(s.lo_low_confidence), u(s.lo_drop_stale), u(s.lo_drop_out_of_order),
      u(s.lo_drop_low_confidence), u(s.lo_drop_not_spd), u(s.lo_drop_unmatched),
      u(s.lo_drop_before_init), u(s.lo_drop_outside_window), u(s.lo_drop_solver), u(s.chain_breaks),
      u(s.restarts), u(s.inits), u(s.updates), u(s.leg_received), u(s.leg_used), u(s.leg_skipped),
      causal.size(), u(s.causal_lo), u(s.causal_imu_only), smoothed.size(),
      [&] {
        std::string r = s.last_restart_reason;
        std::replace(r.begin(), r.end(), '"', '\'');
        std::replace(r.begin(), r.end(), '\\', '/');
        return r;
      }().c_str());
    std::fclose(f);
  }
  std::vector<double> sorted = ms;
  std::sort(sorted.begin(), sorted.end());
  const auto pct = [&](double q) {
      return sorted.empty() ? 0.0 : sorted[std::min(sorted.size() - 1, static_cast<std::size_t>(q * static_cast<double>(sorted.size())))];
    };
  std::printf("lio_offline: %zu causal (%llu IMU-only), %zu smoothed, LO used %llu / %llu, "
    "chain breaks %llu, restarts %llu; update median %.2f ms p99 %.2f ms max %.2f ms; wall %.1f s\n",
    causal.size(), static_cast<unsigned long long>(s.causal_imu_only), smoothed.size(),
    static_cast<unsigned long long>(s.lo_used), static_cast<unsigned long long>(s.lo_received),
    static_cast<unsigned long long>(s.chain_breaks), static_cast<unsigned long long>(s.restarts),
    pct(0.5), pct(0.99), sorted.empty() ? 0.0 : sorted.back(), wall);
  return 0;
}
