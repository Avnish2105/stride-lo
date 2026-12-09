// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
//
// twist_bridge: stride_msgs/LoFactor -> geometry_msgs/TwistWithCovarianceStamped, for filters
// (robot_localization ekf_node, your own EKF) that take a velocity, not a relative pose.
//
// Each factor T_ij becomes the average body twist over [t_i, t_j] (stride_factor::toTwist):
// exact for a constant twist, covariance J Sigma J^T / dt^2 re-ordered to ROS [v w]. Directions
// STRIDE could not observe keep their huge variance, so the filter ignores them there. Stamp:
// the middle of the interval (where an average velocity is the true one if acceleration is
// constant) by default, or its end. Factors are independent velocity measurements, so chain
// breaks do not matter here; duplicates and reordered factors are dropped.
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <stride_factor/chain_tracker.hpp>
#include <stride_factor/factor.hpp>
#include <stride_msgs/msg/lo_factor.hpp>

namespace {

using geometry_msgs::msg::TwistWithCovarianceStamped;
using stride_msgs::msg::LoFactor;

class TwistBridge : public rclcpp::Node
{
public:
  TwistBridge()
  : rclcpp::Node("stride_twist_bridge")
  {
    frame_id_ = declare_parameter("frame_id", std::string("base_link"));
    const std::string stamp = declare_parameter("stamp", std::string("mid"));
    if (stamp != "mid" && stamp != "end") {
      throw std::invalid_argument("stamp must be mid or end");
    }
    stamp_mid_ = stamp == "mid";
    drop_low_confidence_ = declare_parameter("drop_low_confidence", false);
    // Pose of STRIDE's base frame in the frame_id frame [x y z qx qy qz qw] (identity when
    // frame_id is STRIDE's base frame).
    const auto e = declare_parameter("body_T_base", std::vector<double>{0, 0, 0, 0, 0, 0, 1});
    if (e.size() != 7) {throw std::invalid_argument("body_T_base needs 7 values");}
    body_T_base_.linear() = Eigen::Quaterniond(e[6], e[3], e[4], e[5]).normalized().toRotationMatrix();
    body_T_base_.translation() = Eigen::Vector3d(e[0], e[1], e[2]);
    identity_ = body_T_base_.isApprox(Eigen::Isometry3d::Identity());

    pub_ = create_publisher<TwistWithCovarianceStamped>(
      declare_parameter("output_topic", std::string("~/twist")), rclcpp::QoS(100).reliable());
    sub_ = create_subscription<LoFactor>(
      declare_parameter("factor_topic", std::string("/stride_lo/factor")),
      rclcpp::QoS(100).reliable(), [this](LoFactor::ConstSharedPtr m) {onFactor(*m);});
  }

private:
  void onFactor(const LoFactor & m)
  {
    if (!stride_factor::ChainTracker::usable(tracker_.observe(m))) {return;}
    stride_factor::Factor f;
    if (!stride_factor::fromMsg(m, f)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "unusable LoFactor dropped");
      return;
    }
    if (drop_low_confidence_ && f.health == stride_factor::LOW_CONFIDENCE) {return;}
    if (!identity_) {f = stride_factor::inFrame(f, body_T_base_);}
    stride_factor::Twist tw;
    if (!stride_factor::toTwist(f, tw)) {return;}
    const stride_factor::Vec6 v = stride_factor::toRosOrder(tw.xi);
    const stride_factor::Mat6 C = stride_factor::toRosOrder(tw.covariance);

    TwistWithCovarianceStamped out;
    const std::int64_t t = stamp_mid_ ? f.t_i_ns + (f.t_j_ns - f.t_i_ns) / 2 : f.t_j_ns;
    out.header.stamp = rclcpp::Time(t, RCL_ROS_TIME);
    out.header.frame_id = frame_id_;
    out.twist.twist.linear.x = v(0);
    out.twist.twist.linear.y = v(1);
    out.twist.twist.linear.z = v(2);
    out.twist.twist.angular.x = v(3);
    out.twist.twist.angular.y = v(4);
    out.twist.twist.angular.z = v(5);
    for (Eigen::Index r = 0; r < 6; ++r) {
      for (Eigen::Index c = 0; c < 6; ++c) {
        out.twist.covariance[static_cast<std::size_t>(6 * r + c)] = C(r, c);
      }
    }
    pub_->publish(out);
  }

  std::string frame_id_;
  bool stamp_mid_{true};
  bool drop_low_confidence_{false};
  bool identity_{true};
  Eigen::Isometry3d body_T_base_{Eigen::Isometry3d::Identity()};
  stride_factor::ChainTracker tracker_;
  rclcpp::Publisher<TwistWithCovarianceStamped>::SharedPtr pub_;
  rclcpp::Subscription<LoFactor>::SharedPtr sub_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TwistBridge>());
  rclcpp::shutdown();
  return 0;
}
