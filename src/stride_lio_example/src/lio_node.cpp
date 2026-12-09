// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// lio_node: live LioBackend (IMU preintegration + STRIDE LoFactors, fixed-lag smoother).
//  * graph nodes every `node_period` s on IMU stamps; each node time is published as
//    stride_msgs/NodeRequest so STRIDE answers exactly at it (STRIDE: node_requests mode);
//  * subscribes the IMU, STRIDE's factors, optionally leg odometry (use_legs), and /tf_static for
//    imu_T_base (the backend starts once that transform is known);
//  * publishes ~/odometry (nav_msgs/Odometry, base frame, causal node estimate: the estimate right
//    after the factor ending at the node, or IMU-only after `causal_wait_nodes` nodes) and ~/path;
//  * optional ~/graph_odom for STRIDE's topics.graph_odom (publish_graph_odom, off by default).
// Single-threaded executor: all callbacks run in arrival order on one thread.
#include <chrono>
#include <memory>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <stride_msgs/msg/lo_factor.hpp>
#include <stride_msgs/msg/node_request.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "stride_lio_example/lio_backend.hpp"

namespace {

builtin_interfaces::msg::Time toStamp(std::int64_t ns)
{
  builtin_interfaces::msg::Time t;
  t.sec = static_cast<std::int32_t>(ns / 1000000000LL);
  t.nanosec = static_cast<std::uint32_t>(ns % 1000000000LL);
  return t;
}

geometry_msgs::msg::Pose toPose(const gtsam::Pose3 & T)
{
  geometry_msgs::msg::Pose p;
  const gtsam::Quaternion q = T.rotation().toQuaternion();
  p.position.x = T.x();
  p.position.y = T.y();
  p.position.z = T.z();
  p.orientation.w = q.w();
  p.orientation.x = q.x();
  p.orientation.y = q.y();
  p.orientation.z = q.z();
  return p;
}

gtsam::Pose3 toPose3(const geometry_msgs::msg::Pose & p)
{
  return gtsam::Pose3(gtsam::Rot3::Quaternion(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z),
    gtsam::Point3(p.position.x, p.position.y, p.position.z));
}

class LioNode : public rclcpp::Node
{
public:
  LioNode()
  : rclcpp::Node("lio_example")
  {
    stride_lio::Params & p = params_;
    p.gravity = declare_parameter("gravity", p.gravity);
    p.acc_noise = declare_parameter("acc_noise", p.acc_noise);
    p.gyro_noise = declare_parameter("gyro_noise", p.gyro_noise);
    p.acc_bias_rw = declare_parameter("acc_bias_rw", p.acc_bias_rw);
    p.gyro_bias_rw = declare_parameter("gyro_bias_rw", p.gyro_bias_rw);
    p.integration_cov = declare_parameter("integration_cov", p.integration_cov);
    p.imu_time_offset = declare_parameter("imu_time_offset", p.imu_time_offset);
    p.accept_low_confidence = declare_parameter("accept_low_confidence", p.accept_low_confidence);
    const auto robust = declare_parameter("robust", std::string(stride_lio::toString(p.robust)));
    p.robust = stride_lio::robustFromString(robust).value_or(stride_lio::Robust::NONE);
    p.robust_k = declare_parameter("robust_k", p.robust_k);
    p.cov_scale = declare_parameter("cov_scale", p.cov_scale);
    p.use_legs = declare_parameter("use_legs", p.use_legs);
    p.leg_sigma_trans = declare_parameter("leg_sigma_trans", p.leg_sigma_trans);
    p.leg_sigma_rot = declare_parameter("leg_sigma_rot", p.leg_sigma_rot);
    p.leg_max_gap = declare_parameter("leg_max_gap", p.leg_max_gap);
    p.init_window = declare_parameter("init_window", p.init_window);
    p.init_gyro_bias = declare_parameter("init_gyro_bias", p.init_gyro_bias);
    p.prior_sigma_tilt = declare_parameter("prior_sigma_tilt", p.prior_sigma_tilt);
    p.prior_sigma_vel = declare_parameter("prior_sigma_vel", p.prior_sigma_vel);
    p.prior_sigma_acc_bias = declare_parameter("prior_sigma_acc_bias", p.prior_sigma_acc_bias);
    p.prior_sigma_gyro_bias = declare_parameter("prior_sigma_gyro_bias", p.prior_sigma_gyro_bias);
    p.lag = declare_parameter("lag", p.lag);
    p.relinearize_threshold = declare_parameter("relinearize_threshold", p.relinearize_threshold);
    p.iterations = static_cast<int>(declare_parameter("iterations", static_cast<std::int64_t>(p.iterations)));
    p.causal_wait_nodes = static_cast<int>(declare_parameter("causal_wait_nodes",
      static_cast<std::int64_t>(p.causal_wait_nodes)));

    node_period_ns_ = static_cast<std::int64_t>(declare_parameter("node_period", 0.1) * 1e9);
    imu_frame_ = declare_parameter("imu_frame", std::string("livox_imu"));
    base_frame_ = declare_parameter("base_frame", std::string("base"));
    world_frame_ = declare_parameter("world_frame", std::string("lio_odom"));
    max_path_ = static_cast<std::size_t>(declare_parameter("max_path", 20000));
    const auto imu_topic = declare_parameter("imu_topic", std::string("/livox/imu"));
    const auto factor_topic = declare_parameter("factor_topic", std::string("/stride_lo/factor"));
    const auto request_topic = declare_parameter("request_topic", std::string("/stride_lo/node_request"));
    const auto leg_topic = declare_parameter("leg_topic", std::string("/bridge/odom"));
    // Feedback loop: STRIDE's topics.graph_odom is a translation SEED (and the input of its
    // optional translation consistency check, I49). This backend's estimate already contains
    // STRIDE's own factors, so feeding it back makes that check partly compare STRIDE with
    // itself, and a backend error can steer STRIDE's seed. The seed is sanity-gated and the
    // registration decides, so it is safe, but it is off by default; on GrandTour STRIDE takes
    // the robot's own leg+IMU estimator (/bridge/odom) instead, which is independent.
    const bool publish_graph_odom = declare_parameter("publish_graph_odom", false);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    request_pub_ = create_publisher<stride_msgs::msg::NodeRequest>(request_topic, rclcpp::QoS(100).reliable());
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("~/odometry", 50);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("~/path", 1);
    if (publish_graph_odom) {graph_pub_ = create_publisher<nav_msgs::msg::Odometry>("~/graph_odom", 50);}
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(imu_topic, rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::Imu::ConstSharedPtr & m) {onImu(*m);});
    factor_sub_ = create_subscription<stride_msgs::msg::LoFactor>(factor_topic, rclcpp::QoS(100).reliable(),
        [this](const stride_msgs::msg::LoFactor::ConstSharedPtr & m) {onFactor(*m);});
    if (p.use_legs) {
      leg_sub_ = create_subscription<nav_msgs::msg::Odometry>(leg_topic, rclcpp::QoS(50),
          [this](const nav_msgs::msg::Odometry::ConstSharedPtr & m) {onLeg(*m);});
    }
    path_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this] {publishPath();});
    RCLCPP_INFO(get_logger(), "nodes every %.3f s on %s, factors from %s, requests to %s, legs %s",
      static_cast<double>(node_period_ns_) * 1e-9, imu_topic.c_str(), factor_topic.c_str(),
      request_topic.c_str(), p.use_legs ? leg_topic.c_str() : "off");
  }

private:
  /// The backend starts once imu_T_base is known.
  bool ready()
  {
    if (backend_) {return true;}
    gtsam::Pose3 E;
    if (imu_frame_ != base_frame_) {
      try {
        const auto ts = tf_buffer_->lookupTransform(imu_frame_, base_frame_, tf2::TimePointZero);
        const auto & q = ts.transform.rotation;
        const auto & t = ts.transform.translation;
        E = gtsam::Pose3(gtsam::Rot3::Quaternion(q.w, q.x, q.y, q.z), gtsam::Point3(t.x, t.y, t.z));
      } catch (const tf2::TransformException & e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "waiting for tf %s <- %s: %s",
          imu_frame_.c_str(), base_frame_.c_str(), e.what());
        return false;
      }
    }
    backend_ = std::make_unique<stride_lio::LioBackend>(params_, E);
    RCLCPP_INFO(get_logger(), "imu_T_base t=(%.3f %.3f %.3f): backend started", E.x(), E.y(), E.z());
    return true;
  }

  void onImu(const sensor_msgs::msg::Imu & m)
  {
    if (!ready()) {return;}
    const std::int64_t t = stride_gtsam::stampNs(m.header.stamp);
    last_gyro_ = gtsam::Vector3(m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z);
    backend_->addImu(t, gtsam::Vector3(m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z),
      last_gyro_);
    // like factor_graph_estimator: a node every node_period on an IMU stamp
    if (next_node_ns_ == 0) {next_node_ns_ = t;}
    if (t + 1000000 >= next_node_ns_) {
      stride_msgs::msg::NodeRequest rq;
      rq.stamp = m.header.stamp;
      request_pub_->publish(rq);
      backend_->addNodeRequest(t);
      next_node_ns_ += node_period_ns_;
      if (next_node_ns_ <= t) {next_node_ns_ = t + node_period_ns_;}
    }
    drain();
  }

  void onFactor(const stride_msgs::msg::LoFactor & f)
  {
    if (!backend_) {return;}
    backend_->addLoFactor(f);
    drain();
  }

  void onLeg(const nav_msgs::msg::Odometry & m)
  {
    if (!backend_) {return;}
    backend_->addLegOdom(stride_gtsam::stampNs(m.header.stamp), toPose3(m.pose.pose));
    drain();
  }

  void drain()
  {
    const auto causal = backend_->takeCausal();
    backend_->takeSmoothed();    // live: the causal output is what is published
    backend_->takeUpdateMs();
    const gtsam::Pose3 & E = backend_->imuTBase();
    for (const auto & e : causal) {
      const gtsam::Pose3 T = backend_->toBase(e.T_w_imu);
      // base twist: angular rate from the latest gyro (bias-corrected), linear velocity of the
      // base origin = v_imu + w x r (r = base origin in the IMU frame), both in the base frame
      const gtsam::Vector3 w_imu = last_gyro_ - e.bias.gyroscope();
      const gtsam::Vector3 v_imu_body = e.T_w_imu.rotation().unrotate(e.v_w);
      const gtsam::Vector3 v_base_imuframe = v_imu_body + w_imu.cross(E.translation());
      const gtsam::Vector3 v_base = E.rotation().unrotate(v_base_imuframe);
      const gtsam::Vector3 w_base = E.rotation().unrotate(w_imu);
      nav_msgs::msg::Odometry o;
      o.header.stamp = toStamp(e.t_ns);
      o.header.frame_id = world_frame_;
      o.child_frame_id = base_frame_;
      o.pose.pose = toPose(T);
      o.twist.twist.linear.x = v_base.x();
      o.twist.twist.linear.y = v_base.y();
      o.twist.twist.linear.z = v_base.z();
      o.twist.twist.angular.x = w_base.x();
      o.twist.twist.angular.y = w_base.y();
      o.twist.twist.angular.z = w_base.z();
      odom_pub_->publish(o);
      if (graph_pub_) {graph_pub_->publish(o);}
      geometry_msgs::msg::PoseStamped ps;
      ps.header = o.header;
      ps.pose = o.pose.pose;
      path_.poses.push_back(ps);
      if (path_.poses.size() > max_path_) {path_.poses.erase(path_.poses.begin());}
    }
  }

  void publishPath()
  {
    if (path_.poses.empty()) {return;}
    path_.header.frame_id = world_frame_;
    path_.header.stamp = path_.poses.back().header.stamp;
    path_pub_->publish(path_);
    const stride_lio::Stats & s = backend_->stats();
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000,
      "lio: %lu nodes, LO used %lu / %lu, %lu IMU-only nodes, %lu chain breaks, %lu restarts",
      static_cast<unsigned long>(s.nodes), static_cast<unsigned long>(s.lo_used),
      static_cast<unsigned long>(s.lo_received), static_cast<unsigned long>(s.causal_imu_only),
      static_cast<unsigned long>(s.chain_breaks), static_cast<unsigned long>(s.restarts));
  }

  stride_lio::Params params_;
  std::unique_ptr<stride_lio::LioBackend> backend_;
  std::int64_t node_period_ns_{100000000}, next_node_ns_{0};
  std::string imu_frame_, base_frame_, world_frame_;
  std::size_t max_path_{20000};
  gtsam::Vector3 last_gyro_{gtsam::Vector3::Zero()};
  nav_msgs::msg::Path path_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<stride_msgs::msg::NodeRequest>::SharedPtr request_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_, graph_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<stride_msgs::msg::LoFactor>::SharedPtr factor_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr leg_sub_;
  rclcpp::TimerBase::SharedPtr path_timer_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LioNode>());
  rclcpp::shutdown();
  return 0;
}
