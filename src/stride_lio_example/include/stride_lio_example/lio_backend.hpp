// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// stride_lio_example: a LiDAR-inertial backend built the way STRIDE is meant to be consumed
// (docs/INTEGRATION.md: "your backend fuses its own IMU").
//
//  * state per graph node k: X(k) = pose of the IMU frame in a gravity-aligned world (z up),
//    V(k) = world velocity, B(k) = IMU bias;
//  * CombinedImuFactor between consecutive nodes (IMU preintegrated over exactly [t_k-1, t_k]);
//  * every usable STRIDE LoFactor -> BetweenFactor<Pose3>(X(i), X(j)) through stride_gtsam,
//    re-expressed in the IMU frame with imu_T_base; a chain break needs no special handling: no
//    factor ever connects two chains, the IMU factors bridge them;
//  * optional leg odometry (relative base motion between nodes) as a BetweenFactor (ablation);
//  * gtsam::IncrementalFixedLagSmoother keyed by node time, single-threaded, deterministic.
//
// The IMU never enters the LoFactor (CONTRIBUTING.md rule 1): STRIDE's factor is IMU-free, the fusion
// with the IMU happens here, in the consumer.
//
// Clock: node times are the NodeRequest stamps (= STRIDE's factor stamps, the LiDAR clock). An
// IMU sample with raw stamp t_raw is at t_raw + imu_time_offset in that clock (the same shift
// STRIDE applies, imu.time_offset).
//
// No ROS here except the stride_msgs::msg::LoFactor struct (header-only, no rclcpp) that the adapter
// converts.
#pragma once

#include <cstdint>
#include <deque>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/navigation/CombinedImuFactor.h>
#include <gtsam/navigation/ImuBias.h>
#include <gtsam/nonlinear/IncrementalFixedLagSmoother.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <stride_msgs/msg/lo_factor.hpp>

#include "stride_gtsam/adapter.hpp"

namespace stride_lio {

enum class Robust { NONE, HUBER, CAUCHY };

struct Params
{
  // ---- IMU (continuous-time densities, GTSAM convention: covariance = sigma^2 * I)
  double gravity = 9.81;               ///< [m/s^2], world z up
  double acc_noise = 0.3162;           ///< [m/s^2/sqrt(Hz)]  (FAST-LIO mid360 acc_cov 0.1 -> sqrt)
  double gyro_noise = 0.3162;          ///< [rad/s/sqrt(Hz)]  (gyr_cov 0.1 -> sqrt)
  double acc_bias_rw = 0.01;           ///< [m/s^3/sqrt(Hz)]  (b_acc_cov 1e-4 -> sqrt)
  double gyro_bias_rw = 0.01;          ///< [rad/s^2/sqrt(Hz)] (b_gyr_cov 1e-4 -> sqrt)
  double integration_cov = 1e-8;       ///< preintegration position integration covariance
  double imu_time_offset = -0.0095;    ///< [s] t = t_raw + offset (STRIDE imu.time_offset)

  // ---- LiDAR odometry factors
  bool accept_low_confidence = true;
  Robust robust = Robust::NONE;
  double robust_k = 1.345;             ///< kernel width in whitened units (Huber / Cauchy)
  double cov_scale = 1.0;              ///< Sigma_LO multiplier

  // ---- leg odometry (ablation)
  bool use_legs = false;
  double leg_sigma_trans = 0.01;       ///< [m] per 0.1 s, base frame, scaled with dt/0.1
  double leg_sigma_rot = 0.0035;       ///< [rad] per 0.1 s (0.2 deg)
  double leg_max_gap = 0.2;            ///< [s] skip a leg factor across a longer odometry gap

  // ---- initialisation (at the first node that a usable LoFactor touches)
  double init_window = 0.5;            ///< [s] mean accel (and gyro) before the init node
  bool init_gyro_bias = true;          ///< bias prior mean = mean gyro if the window is still
  double init_still_gyro = 0.05;       ///< [rad/s] per-axis gyro std below which it is "still"
  double prior_sigma_tilt = 0.01;      ///< [rad] roll/pitch
  double prior_sigma_yaw = 1e-6;       ///< [rad] (gauge)
  double prior_sigma_pos = 1e-6;       ///< [m]   (gauge)
  double prior_sigma_vel = 0.5;        ///< [m/s]
  double prior_sigma_acc_bias = 0.1;   ///< [m/s^2]
  double prior_sigma_gyro_bias = 0.01; ///< [rad/s]

  // ---- solver
  double lag = 3.0;                    ///< [s] fixed-lag window
  double relinearize_threshold = 0.01;
  int iterations = 1;                  ///< smoother update() calls per event (>1: extra GN steps)
  int causal_wait_nodes = 3;           ///< emit a node IMU-only once this many newer nodes exist
  double node_match_tol = 0.001;       ///< [s] factor stamp <-> node time
  // restart after a solver failure: priors at the last good estimate of the newest node
  double restart_sigma_rot = 0.02;     ///< [rad]
  double restart_sigma_pos = 0.05;     ///< [m]
  double restart_sigma_vel = 0.2;      ///< [m/s]
};

/// One node estimate (IMU frame in the world).
struct NodeEstimate
{
  std::int64_t t_ns{0};
  gtsam::Pose3 T_w_imu;
  gtsam::Vector3 v_w{gtsam::Vector3::Zero()};
  gtsam::imuBias::ConstantBias bias;
  bool lo{false};          ///< a LoFactor ended at this node before it was emitted
  std::uint64_t epoch{0};  ///< smoother epoch (increments on every restart / re-init)
};

struct Stats
{
  std::uint64_t imu{0}, imu_rejected{0}, imu_gaps{0};
  std::uint64_t node_requests{0}, requests_rejected{0}, nodes{0}, nodes_in_graph{0};
  std::uint64_t lo_received{0}, lo_used{0};
  std::uint64_t lo_drop_stale{0}, lo_drop_out_of_order{0}, lo_drop_low_confidence{0};
  std::uint64_t lo_drop_not_spd{0}, lo_drop_unmatched{0}, lo_drop_before_init{0};
  std::uint64_t lo_drop_outside_window{0}, lo_drop_solver{0};
  std::uint64_t lo_degraded{0}, lo_low_confidence{0};
  std::uint64_t chain_breaks{0}, restarts{0}, inits{0}, updates{0};
  std::uint64_t leg_received{0}, leg_used{0}, leg_skipped{0};
  std::uint64_t causal_lo{0}, causal_imu_only{0}, smoothed{0};
  std::string last_restart_reason;
};

class LioBackend
{
public:
  /// imu_T_base: pose of the base frame in the IMU frame (tf lookup target=imu, source=base).
  explicit LioBackend(const Params & p, const gtsam::Pose3 & imu_T_base = gtsam::Pose3());

  /// Raw IMU sample (stamp in the IMU clock; specific force [m/s^2], angular rate [rad/s]).
  void addImu(std::int64_t t_raw_ns, const gtsam::Vector3 & acc, const gtsam::Vector3 & gyro);
  /// A graph node time (the NodeRequest stamp sent to STRIDE). Created once the IMU covers it.
  void addNodeRequest(std::int64_t t_ns);
  /// A STRIDE factor. Held until its end node exists.
  void addLoFactor(const stride_msgs::msg::LoFactor & f);
  /// Leg odometry: base pose in the leg-odometry frame (only used if Params::use_legs).
  void addLegOdom(std::int64_t t_ns, const gtsam::Pose3 & T_odom_base);
  /// End of data: final update, every remaining node emitted (causal) and finalised (smoothed).
  void finish();

  /// Causal estimates (each node once, in time order) / smoothed (when a node leaves the window).
  std::vector<NodeEstimate> takeCausal();
  std::vector<NodeEstimate> takeSmoothed();
  /// Wall time of every smoother update [ms] (timing stats only, never used in decisions).
  std::vector<double> takeUpdateMs();

  const Stats & stats() const {return stats_;}
  const Params & params() const {return p_;}
  const gtsam::Pose3 & imuTBase() const {return imu_T_base_;}
  bool initialized() const {return initialized_;}
  /// Latest node estimate (after init), e.g. for a live odometry output.
  std::optional<NodeEstimate> latest() const;
  /// T_w_base = T_w_imu * imu_T_base.
  gtsam::Pose3 toBase(const gtsam::Pose3 & T_w_imu) const {return T_w_imu * imu_T_base_;}

private:
  enum class NodeState { PRE_INIT, STAGED, ACTIVE, DONE };
  struct Node
  {
    std::int64_t t{0};
    std::uint64_t idx{0};
    NodeState state{NodeState::PRE_INIT};
    bool causal_done{false};
    bool lo{false};
  };
  struct ImuSample
  {
    std::int64_t t;
    gtsam::Vector3 acc, gyro;
  };
  struct State
  {
    gtsam::Pose3 pose;
    gtsam::Vector3 vel{gtsam::Vector3::Zero()};
    gtsam::imuBias::ConstantBias bias;
  };

  void createNodes();
  void createNode(std::int64_t t);
  void processFactor(const stride_msgs::msg::LoFactor & f);
  bool tryInit(std::size_t pos_i);
  void stageNode(std::size_t pos);
  void processLegs();
  bool update();   ///< false: solver failure (restarted)
  void restart(const std::string & reason);
  void emitCausalUpTo(std::uint64_t idx_max);
  void finalise(Node & n);
  void pruneNodes();
  std::optional<std::size_t> findNode(std::int64_t t) const;   ///< position in nodes_
  bool inGraph(const Node & n) const {return n.state == NodeState::STAGED || n.state == NodeState::ACTIVE;}
  double keyTime(std::int64_t t) const {return static_cast<double>(t - t_origin_) * 1e-9;}
  gtsam::PreintegratedCombinedMeasurements preintegrate(std::int64_t ta, std::int64_t tb,
    const gtsam::imuBias::ConstantBias & bias);
  NodeEstimate estimateOf(const Node & n) const;
  gtsam::SharedNoiseModel robustify(const gtsam::SharedNoiseModel & m) const;

  Params p_;
  gtsam::Pose3 imu_T_base_;
  std::shared_ptr<gtsam::PreintegrationCombinedParams> imu_params_;
  std::unique_ptr<gtsam::IncrementalFixedLagSmoother> smoother_;

  std::deque<ImuSample> imu_;
  std::deque<std::int64_t> requests_;          ///< requested node times not yet covered by the IMU
  std::deque<Node> nodes_;                     ///< created nodes, time order
  std::deque<stride_msgs::msg::LoFactor> pending_; ///< factors whose end node does not exist yet
  std::deque<std::pair<std::int64_t, gtsam::Pose3>> legs_;
  std::deque<std::pair<std::uint64_t, std::uint64_t>> pending_legs_;   ///< node index pairs
  stride_gtsam::ChainTracker tracker_;

  std::map<std::uint64_t, State> cache_;       ///< estimate (or prediction) of nodes in the graph
  gtsam::NonlinearFactorGraph staged_graph_;
  gtsam::Values staged_values_;
  gtsam::FixedLagSmoother::KeyTimestampMap staged_ts_;

  bool initialized_{false};
  bool have_last_{false};
  State last_;                                 ///< newest estimate, kept across a failed re-init
  std::int64_t t_origin_{0};
  bool have_origin_{false};
  std::int64_t last_request_{std::numeric_limits<std::int64_t>::min()};
  std::uint64_t next_idx_{0};
  std::uint64_t epoch_{0};

  std::vector<NodeEstimate> causal_, smoothed_;
  std::vector<double> update_ms_;
  Stats stats_;
};

/// "none" | "huber" | "cauchy" -> Robust (nullopt if unknown).
std::optional<Robust> robustFromString(const std::string & s);
const char * toString(Robust r);

}  // namespace stride_lio
