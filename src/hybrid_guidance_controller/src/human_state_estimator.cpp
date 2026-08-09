#include "hybrid_guidance_controller/human_state_estimator.hpp"

#include <algorithm>
#include <cmath>


namespace hybrid_guidance_controller
{

HumanStateEstimator::HumanStateEstimator(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
  const std::string & topic,
  const std::string & expected_frame,
  const double speed_filter_alpha,
  const double max_speed)
: clock_(node->get_clock()),
  logger_(node->get_logger()),
  expected_frame_(expected_frame),
  speed_filter_alpha_(
    std::clamp(speed_filter_alpha, 0.0, 1.0)),
  max_speed_(max_speed)
{
  subscription_ =
    node->create_subscription<nav_msgs::msg::Odometry>(
    topic,
    rclcpp::SensorDataQoS(),
    std::bind(
      &HumanStateEstimator::odomCallback,
      this,
      std::placeholders::_1));

  RCLCPP_INFO(
    logger_,
    "HumanStateEstimator subscribing to %s",
    topic.c_str());
}


double HumanStateEstimator::quaternionToYaw(
  const geometry_msgs::msg::Quaternion & q)
{
  const double siny_cosp =
    2.0 * (q.w * q.z + q.x * q.y);

  const double cosy_cosp =
    1.0 - 2.0 * (q.y * q.y + q.z * q.z);

  return std::atan2(
    siny_cosp,
    cosy_cosp);
}


void HumanStateEstimator::odomCallback(
  const nav_msgs::msg::Odometry::SharedPtr msg)
{
  if (
    !expected_frame_.empty() &&
    msg->header.frame_id != expected_frame_)
  {
    RCLCPP_WARN_THROTTLE(
      logger_,
      *clock_,
      2000,
      "Ignoring human odometry in frame '%s'; expected '%s'",
      msg->header.frame_id.c_str(),
      expected_frame_.c_str());

    return;
  }

  const rclcpp::Time now =
    clock_->now();

  const double x =
    msg->pose.pose.position.x;

  const double y =
    msg->pose.pose.position.y;

  const double yaw =
    quaternionToYaw(
    msg->pose.pose.orientation);

  /*
   * 优先使用 odometry 自身给出的 twist。
   * 如果 twist 基本为 0，则用连续位置样本估计速度。
   */
  const double twist_speed =
    std::hypot(
    msg->twist.twist.linear.x,
    msg->twist.twist.linear.y);

  double raw_speed =
    twist_speed;

  std::lock_guard<std::mutex> lock(mutex_);

  if (have_previous_sample_) {
    const double dt =
      (now - last_receive_time_).seconds();

    if (
      twist_speed < 1e-3 &&
      dt > 1e-3 &&
      dt < 1.0)
    {
      raw_speed =
        std::hypot(
        x - last_x_,
        y - last_y_) / dt;
    }
  }

  raw_speed =
    std::clamp(
    raw_speed,
    0.0,
    max_speed_);

  if (!state_.valid) {
    state_.measured_speed =
      raw_speed;
  } else {
    state_.measured_speed =
      speed_filter_alpha_ * raw_speed +
      (1.0 - speed_filter_alpha_) *
      state_.measured_speed;
  }

  state_.x = x;
  state_.y = y;
  state_.yaw = yaw;
  state_.frame_id =
    msg->header.frame_id;
  state_.valid = true;

  last_x_ = x;
  last_y_ = y;
  last_receive_time_ = now;

  have_previous_sample_ = true;
}


HumanState HumanStateEstimator::getState() const
{
  std::lock_guard<std::mutex> lock(mutex_);

  return state_;
}


bool HumanStateEstimator::isFresh(
  const double max_age_seconds) const
{
  std::lock_guard<std::mutex> lock(mutex_);

  if (!state_.valid) {
    return false;
  }

  const double age =
    (clock_->now() -
    last_receive_time_).seconds();

  return age <= max_age_seconds;
}

}  // namespace hybrid_guidance_controller
