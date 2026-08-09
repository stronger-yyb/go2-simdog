#ifndef HYBRID_GUIDANCE_CONTROLLER__HYBRID_GUIDANCE_CONTROLLER_HPP_
#define HYBRID_GUIDANCE_CONTROLLER__HYBRID_GUIDANCE_CONTROLLER_HPP_

#include <memory>
#include <string>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/path.hpp"

#include "nav2_core/controller.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"

#include "tf2_ros/buffer.h"

#include "std_msgs/msg/float64.hpp"

#include "hybrid_guidance_controller/human_state_estimator.hpp"
#include "hybrid_guidance_controller/path_processor.hpp"
#include "hybrid_guidance_controller/smooth_local_planner.hpp"
#include "hybrid_guidance_controller/state_types.hpp"


namespace hybrid_guidance_controller
{

class HybridGuidanceController
  : public nav2_core::Controller
{
public:
  HybridGuidanceController() = default;

  ~HybridGuidanceController() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    const std::shared_ptr<tf2_ros::Buffer> tf,
    const std::shared_ptr<
      nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;

  void activate() override;

  void deactivate() override;

  geometry_msgs::msg::TwistStamped
  computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;

  void setPlan(
    const nav_msgs::msg::Path & path) override;

  void setSpeedLimit(
    const double & speed_limit,
    const bool & percentage) override;

private:
  // ---------- 辅助函数 ----------
  nav_msgs::msg::Path extractLocalPath(
    const geometry_msgs::msg::PoseStamped &
    reference_pose) const;

  static double quaternionToYaw(
    const geometry_msgs::msg::Quaternion & q);

  // ---------- 运动控制 ----------
  geometry_msgs::msg::Twist computeDogTrackingCommand(
    const HumanState & human,
    const DogState & dog,
    const SmoothCandidate & candidate,
    const double human_speed) const;

  // ---------- 成员变量 ----------
  // 路径与状态
  nav_msgs::msg::Path global_plan_;

  std::string plugin_name_;

  rclcpp::Logger logger_{
    rclcpp::get_logger(
      "HybridGuidanceController")};

  rclcpp::Clock::SharedPtr clock_;

  std::shared_ptr<tf2_ros::Buffer> tf_;

  std::shared_ptr<
    nav2_costmap_2d::Costmap2DROS>
    costmap_ros_;

  // ---------- 路径处理参数 ----------
  double local_path_length_{5.0};
  double path_sample_resolution_{0.05};
  double human_state_timeout_{0.5};

  // ---------- 规划器组件 ----------
  std::unique_ptr<PathProcessor>
    path_processor_;

  std::unique_ptr<HumanStateEstimator>
    human_state_estimator_;

  std::unique_ptr<SmoothLocalPlanner>
    smooth_local_planner_;

  // ---------- 发布器 ----------
  rclcpp_lifecycle::LifecyclePublisher<
    nav_msgs::msg::Path>::SharedPtr
    local_reference_pub_;

  rclcpp_lifecycle::LifecyclePublisher<
    nav_msgs::msg::Path>::SharedPtr
    resampled_reference_pub_;

  rclcpp_lifecycle::LifecyclePublisher<
    nav_msgs::msg::Path>::SharedPtr
    selected_human_path_pub_;

  rclcpp_lifecycle::LifecyclePublisher<
    nav_msgs::msg::Path>::SharedPtr
    selected_dog_path_pub_;

  rclcpp_lifecycle::LifecyclePublisher<
    std_msgs::msg::Float64>::SharedPtr
    selected_human_speed_pub_;

  // ---------- 运动控制参数 (新增) ----------
  double leash_horizontal_length_{1.20};

  bool enable_motion_{false};

  double dog_lookahead_distance_{0.20};
  double dog_position_gain_{0.80};
  double dog_yaw_gain_{1.20};

  double tether_length_gain_{0.80};
  double max_tether_correction_{0.12};

  double dog_max_cmd_vx_{0.50};
  double dog_max_cmd_vy_{0.30};
  double dog_max_cmd_wz_{0.50};
};

}  // namespace hybrid_guidance_controller

#endif
