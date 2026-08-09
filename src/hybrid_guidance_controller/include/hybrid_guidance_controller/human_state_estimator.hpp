#ifndef HYBRID_GUIDANCE_CONTROLLER__HUMAN_STATE_ESTIMATOR_HPP_
#define HYBRID_GUIDANCE_CONTROLLER__HUMAN_STATE_ESTIMATOR_HPP_

#include <memory>
#include <mutex>
#include <string>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

#include "hybrid_guidance_controller/state_types.hpp"


namespace hybrid_guidance_controller
{

class HumanStateEstimator
{
public:
  HumanStateEstimator(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
    const std::string & topic,
    const std::string & expected_frame,
    double speed_filter_alpha,
    double max_speed);

  HumanState getState() const;

  bool isFresh(double max_age_seconds) const;

private:
  void odomCallback(
    const nav_msgs::msg::Odometry::SharedPtr msg);

  static double quaternionToYaw(
    const geometry_msgs::msg::Quaternion & q);

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr
    subscription_;

  rclcpp::Clock::SharedPtr clock_;

  rclcpp::Logger logger_;

  std::string expected_frame_;

  double speed_filter_alpha_{0.2};
  double max_speed_{1.5};

  mutable std::mutex mutex_;

  HumanState state_;

  double last_x_{0.0};
  double last_y_{0.0};

  rclcpp::Time last_receive_time_{0, 0, RCL_ROS_TIME};

  bool have_previous_sample_{false};
};

}  // namespace hybrid_guidance_controller

#endif
