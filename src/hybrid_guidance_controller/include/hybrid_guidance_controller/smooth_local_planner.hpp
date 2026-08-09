#ifndef HYBRID_GUIDANCE_CONTROLLER__SMOOTH_LOCAL_PLANNER_HPP_
#define HYBRID_GUIDANCE_CONTROLLER__SMOOTH_LOCAL_PLANNER_HPP_

#include <cstddef>
#include <string>
#include <vector>

#include "nav_msgs/msg/path.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"

#include "hybrid_guidance_controller/path_processor.hpp"
#include "hybrid_guidance_controller/state_types.hpp"


namespace hybrid_guidance_controller
{

struct SmoothPlannerConfig
{
  double sample_resolution{0.05};

  // 几何
  double leash_horizontal_length{1.20};

  // 已经包含安全余量
  double human_collision_radius{0.48};
  double dog_collision_radius{0.50};

  // 人
  double nominal_human_speed{0.40};
  double min_human_speed{0.15};
  double speed_step{0.10};
  double human_max_yaw_rate{0.60};

  // 狗
  double dog_max_speed{0.80};
  double dog_max_lateral_speed{0.35};
  double dog_max_crab_angle{0.523599};  // 30 deg

  // 曲率安全系数
  double curvature_safety_factor{0.90};

  // 当前 S 模式进入条件
  double taut_tolerance{0.20};

  // 人方向与当前绳方向最大允许差
  double max_tether_human_angle{0.349066};  // 20 deg
};


struct SmoothCandidate
{
  nav_msgs::msg::Path human_path;
  nav_msgs::msg::Path dog_path;

  std::vector<double> curvature;

  double lateral_offset{0.0};
  double heading_offset{0.0};

  double planned_human_speed{0.0};

  double max_abs_curvature{0.0};
  double max_dog_speed{0.0};
  double max_dog_lateral_speed{0.0};
  double max_crab_angle{0.0};

  bool kinematic_feasible{false};

  bool human_collision_free{false};
  bool dog_collision_free{false};
  bool rope_collision_free{false};

  bool feasible{false};

  double cost{0.0};
};


struct SmoothPlanResult
{
  bool success{false};

  SmoothCandidate best_candidate;

  double selected_speed{0.0};
  double curvature_limit{0.0};

  std::size_t generated_count{0};
  std::size_t kinematic_feasible_count{0};
  std::size_t collision_feasible_count{0};

  std::string message;
};


class SmoothLocalPlanner
{
public:
  explicit SmoothLocalPlanner(
    const SmoothPlannerConfig & config);

  SmoothPlanResult plan(
    const HumanState & human,
    const DogState & dog,
    const nav_msgs::msg::Path & reference_path,
    nav2_costmap_2d::Costmap2D * costmap);

private:
  std::vector<double> buildSpeedAttempts(
    double measured_speed) const;

  double computeCurvatureLimit(
    double human_speed) const;

  nav_msgs::msg::Path generateQuinticCandidate(
    const geometry_msgs::msg::PoseStamped & start_pose,
    const geometry_msgs::msg::PoseStamped & goal_pose) const;

  nav_msgs::msg::Path deriveDogPath(
    const nav_msgs::msg::Path & human_path) const;

  bool checkKinematics(
    SmoothCandidate & candidate,
    double human_speed,
    double curvature_limit) const;

  bool isCircleFree(
    double x,
    double y,
    double radius,
    nav2_costmap_2d::Costmap2D * costmap) const;

  bool isSegmentFree(
    double x0,
    double y0,
    double x1,
    double y1,
    nav2_costmap_2d::Costmap2D * costmap) const;

  bool checkCollisions(
    SmoothCandidate & candidate,
    nav2_costmap_2d::Costmap2D * costmap) const;

  double computeCandidateCost(
    const SmoothCandidate & candidate) const;

  static double quaternionToYaw(
    const geometry_msgs::msg::Quaternion & q);

  static void setYaw(
    geometry_msgs::msg::Quaternion & q,
    double yaw);

  static double angleDifference(
    double a,
    double b);

  SmoothPlannerConfig config_;

  PathProcessor path_processor_;
};

}  // namespace hybrid_guidance_controller

#endif
