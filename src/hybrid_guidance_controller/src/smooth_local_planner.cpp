#include "hybrid_guidance_controller/smooth_local_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "nav2_costmap_2d/cost_values.hpp"

namespace hybrid_guidance_controller
{

namespace
{

constexpr double EPS = 1e-9;
constexpr double PI = 3.14159265358979323846;

}  // namespace


SmoothLocalPlanner::SmoothLocalPlanner(
  const SmoothPlannerConfig & config)
: config_(config),
  path_processor_(config.sample_resolution)
{
}


double SmoothLocalPlanner::quaternionToYaw(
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


void SmoothLocalPlanner::setYaw(
  geometry_msgs::msg::Quaternion & q,
  const double yaw)
{
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(0.5 * yaw);
  q.w = std::cos(0.5 * yaw);
}


double SmoothLocalPlanner::angleDifference(
  const double a,
  const double b)
{
  return std::atan2(
    std::sin(a - b),
    std::cos(a - b));
}


// ============================================================
// 修改: buildSpeedAttempts - 纯降速序列
// ============================================================
std::vector<double>
SmoothLocalPlanner::buildSpeedAttempts(
  const double /* measured_speed */) const
{
  std::vector<double> speeds;

  // 从 nominal 开始，逐步降速到 min
  double speed = config_.nominal_human_speed;

  while (speed > config_.min_human_speed + 1e-6)
  {
    speeds.push_back(speed);
    speed -= config_.speed_step;
  }

  // 确保 min 被包含
  if (
    speeds.empty() ||
    std::abs(speeds.back() - config_.min_human_speed) > 1e-6)
  {
    speeds.push_back(config_.min_human_speed);
  }

  return speeds;
}


double SmoothLocalPlanner::computeCurvatureLimit(
  const double human_speed) const
{
  if (human_speed <= EPS) {
    return 0.0;
  }

  if (
    config_.dog_max_speed <
    human_speed)
  {
    return 0.0;
  }

  const double limit_crab =
    std::tan(
    config_.dog_max_crab_angle) /
    config_.leash_horizontal_length;  // Lxy

  const double limit_lateral =
    config_.dog_max_lateral_speed /
    (config_.leash_horizontal_length *  // Lxy
    human_speed);

  const double limit_human_yaw =
    config_.human_max_yaw_rate /
    human_speed;

  const double ratio =
    config_.dog_max_speed /
    human_speed;

  const double speed_term =
    std::max(
    0.0,
    ratio * ratio - 1.0);

  const double limit_dog_speed =
    std::sqrt(speed_term) /
    config_.leash_horizontal_length;  // Lxy

  const double raw_limit =
    std::min(
    std::min(
      limit_crab,
      limit_lateral),
    std::min(
      limit_human_yaw,
      limit_dog_speed));

  return
    config_.curvature_safety_factor *
    raw_limit;
}


nav_msgs::msg::Path
SmoothLocalPlanner::generateQuinticCandidate(
  const geometry_msgs::msg::PoseStamped & start_pose,
  const geometry_msgs::msg::PoseStamped & goal_pose) const
{
  nav_msgs::msg::Path raw_path;

  raw_path.header =
    start_pose.header;

  const double x0 =
    start_pose.pose.position.x;

  const double y0 =
    start_pose.pose.position.y;

  const double x1 =
    goal_pose.pose.position.x;

  const double y1 =
    goal_pose.pose.position.y;

  const double yaw0 =
    quaternionToYaw(
    start_pose.pose.orientation);

  const double yaw1 =
    quaternionToYaw(
    goal_pose.pose.orientation);

  const double chord_length =
    std::hypot(
    x1 - x0,
    y1 - y0);

  if (chord_length < 0.10) {
    return raw_path;
  }

  /*
   * u ∈ [0, 1].
   *
   * f(0) = p0
   * f'(0) = tangent_scale * T0
   * f''(0) = 0
   *
   * f(1) = p1
   * f'(1) = tangent_scale * T1
   * f''(1) = 0
   */
  const double tangent_scale =
    chord_length;

  const double vx0 =
    tangent_scale *
    std::cos(yaw0);

  const double vy0 =
    tangent_scale *
    std::sin(yaw0);

  const double vx1 =
    tangent_scale *
    std::cos(yaw1);

  const double vy1 =
    tangent_scale *
    std::sin(yaw1);

  auto coefficients =
    [](
    const double p0,
    const double p1,
    const double v0,
    const double v1)
    {
      std::array<double, 6> a;

      const double delta =
        p1 - p0;

      a[0] = p0;
      a[1] = v0;
      a[2] = 0.0;

      a[3] =
        10.0 * delta -
        6.0 * v0 -
        4.0 * v1;

      a[4] =
        -15.0 * delta +
        8.0 * v0 +
        7.0 * v1;

      a[5] =
        6.0 * delta -
        3.0 * v0 -
        3.0 * v1;

      return a;
    };

  const auto ax =
    coefficients(
    x0,
    x1,
    vx0,
    vx1);

  const auto ay =
    coefficients(
    y0,
    y1,
    vy0,
    vy1);

  const int raw_steps =
    std::max(
    100,
    static_cast<int>(
      std::ceil(
        chord_length /
        config_.sample_resolution)) * 3);

  raw_path.poses.reserve(
    raw_steps + 1);

  for (
    int i = 0;
    i <= raw_steps;
    ++i)
  {
    const double u =
      static_cast<double>(i) /
      static_cast<double>(raw_steps);

    const double u2 = u * u;
    const double u3 = u2 * u;
    const double u4 = u3 * u;
    const double u5 = u4 * u;

    geometry_msgs::msg::PoseStamped pose;

    pose.header =
      raw_path.header;

    pose.pose.position.x =
      ax[0] +
      ax[1] * u +
      ax[2] * u2 +
      ax[3] * u3 +
      ax[4] * u4 +
      ax[5] * u5;

    pose.pose.position.y =
      ay[0] +
      ay[1] * u +
      ay[2] * u2 +
      ay[3] * u3 +
      ay[4] * u4 +
      ay[5] * u5;

    pose.pose.position.z = 0.0;

    pose.pose.orientation.w = 1.0;

    raw_path.poses.push_back(pose);
  }

  const ProcessedPath processed =
    path_processor_.process(raw_path);

  return processed.path;
}


nav_msgs::msg::Path
SmoothLocalPlanner::deriveDogPath(
  const nav_msgs::msg::Path & human_path) const
{
  nav_msgs::msg::Path dog_path;

  dog_path.header =
    human_path.header;

  dog_path.poses.reserve(
    human_path.poses.size());

  for (const auto & human_pose : human_path.poses) {
    const double yaw =
      quaternionToYaw(
      human_pose.pose.orientation);

    geometry_msgs::msg::PoseStamped dog_pose;

    dog_pose.header =
      dog_path.header;

    dog_pose.pose.position.x =
      human_pose.pose.position.x +
      config_.leash_horizontal_length *  // Lxy
      std::cos(yaw);

    dog_pose.pose.position.y =
      human_pose.pose.position.y +
      config_.leash_horizontal_length *  // Lxy
      std::sin(yaw);

    dog_pose.pose.position.z = 0.0;

    /*
     * 平滑牵引模式下先认为狗身体方向
     * 与人体路径切线方向一致。
     * 横向速度由 crab angle 表示。
     */
    dog_pose.pose.orientation =
      human_pose.pose.orientation;

    dog_path.poses.push_back(
      dog_pose);
  }

  return dog_path;
}


bool SmoothLocalPlanner::checkKinematics(
  SmoothCandidate & candidate,
  const double human_speed,
  const double curvature_limit) const
{
  candidate.max_abs_curvature = 0.0;
  candidate.max_dog_speed = 0.0;
  candidate.max_dog_lateral_speed = 0.0;
  candidate.max_crab_angle = 0.0;

  for (const double kappa : candidate.curvature) {
    const double abs_kappa =
      std::abs(kappa);

    const double dog_speed =
      human_speed *
      std::sqrt(
      1.0 +
      config_.leash_horizontal_length *
      config_.leash_horizontal_length *
      kappa *
      kappa);

    const double dog_lateral_speed =
      config_.leash_horizontal_length *  // Lxy
      human_speed *
      abs_kappa;

    const double crab_angle =
      std::abs(
      std::atan(
        config_.leash_horizontal_length *  // Lxy
        kappa));

    const double human_yaw_rate =
      human_speed *
      abs_kappa;

    candidate.max_abs_curvature =
      std::max(
      candidate.max_abs_curvature,
      abs_kappa);

    candidate.max_dog_speed =
      std::max(
      candidate.max_dog_speed,
      dog_speed);

    candidate.max_dog_lateral_speed =
      std::max(
      candidate.max_dog_lateral_speed,
      dog_lateral_speed);

    candidate.max_crab_angle =
      std::max(
      candidate.max_crab_angle,
      crab_angle);

    if (
      abs_kappa >
      curvature_limit + 1e-6)
    {
      return false;
    }

    if (
      dog_speed >
      config_.dog_max_speed + 1e-6)
    {
      return false;
    }

    if (
      dog_lateral_speed >
      config_.dog_max_lateral_speed + 1e-6)
    {
      return false;
    }

    if (
      crab_angle >
      config_.dog_max_crab_angle + 1e-6)
    {
      return false;
    }

    if (
      human_yaw_rate >
      config_.human_max_yaw_rate + 1e-6)
    {
      return false;
    }
  }

  candidate.kinematic_feasible =
    true;

  return true;
}


bool SmoothLocalPlanner::isCircleFree(
  const double x,
  const double y,
  const double radius,
  nav2_costmap_2d::Costmap2D * costmap) const
{
  if (!costmap) {
    return false;
  }

  unsigned int center_mx = 0;
  unsigned int center_my = 0;

  if (
    !costmap->worldToMap(
      x,
      y,
      center_mx,
      center_my))
  {
    return false;
  }

  const double resolution =
    costmap->getResolution();

  const int cell_radius =
    static_cast<int>(
    std::ceil(
      radius /
      resolution));

  const int size_x =
    static_cast<int>(
    costmap->getSizeInCellsX());

  const int size_y =
    static_cast<int>(
    costmap->getSizeInCellsY());

  for (
    int dx = -cell_radius;
    dx <= cell_radius;
    ++dx)
  {
    for (
      int dy = -cell_radius;
      dy <= cell_radius;
      ++dy)
    {
      const double distance =
        std::hypot(
        static_cast<double>(dx) *
        resolution,
        static_cast<double>(dy) *
        resolution);

      if (
        distance >
        radius +
        0.5 * resolution)
      {
        continue;
      }

      const int mx =
        static_cast<int>(center_mx) +
        dx;

      const int my =
        static_cast<int>(center_my) +
        dy;

      if (
        mx < 0 ||
        my < 0 ||
        mx >= size_x ||
        my >= size_y)
      {
        return false;
      }

      const unsigned char cost =
        costmap->getCost(
        static_cast<unsigned int>(mx),
        static_cast<unsigned int>(my));

      /*
       * 我们自己已经用圆半径处理了人的/狗的 footprint，
       * 因此这里只把 lethal / unknown 当作占用。
       */
      if (
        cost >=
        nav2_costmap_2d::LETHAL_OBSTACLE)
      {
        return false;
      }
    }
  }

  return true;
}


bool SmoothLocalPlanner::isSegmentFree(
  const double x0,
  const double y0,
  const double x1,
  const double y1,
  nav2_costmap_2d::Costmap2D * costmap) const
{
  if (!costmap) {
    return false;
  }

  const double length =
    std::hypot(
    x1 - x0,
    y1 - y0);

  const double step =
    std::max(
    0.01,
    0.5 *
    costmap->getResolution());

  const int samples =
    std::max(
    1,
    static_cast<int>(
      std::ceil(
        length /
        step)));

  for (
    int i = 0;
    i <= samples;
    ++i)
  {
    const double t =
      static_cast<double>(i) /
      static_cast<double>(samples);

    const double x =
      x0 +
      t * (x1 - x0);

    const double y =
      y0 +
      t * (y1 - y0);

    unsigned int mx = 0;
    unsigned int my = 0;

    if (
      !costmap->worldToMap(
        x,
        y,
        mx,
        my))
    {
      return false;
    }

    const unsigned char cost =
      costmap->getCost(mx, my);

    if (
      cost >=
      nav2_costmap_2d::LETHAL_OBSTACLE)
    {
      return false;
    }
  }

  return true;
}


bool SmoothLocalPlanner::checkCollisions(
  SmoothCandidate & candidate,
  nav2_costmap_2d::Costmap2D * costmap) const
{
  if (
    candidate.human_path.poses.size() !=
    candidate.dog_path.poses.size())
  {
    return false;
  }

  candidate.human_collision_free = true;
  candidate.dog_collision_free = true;
  candidate.rope_collision_free = true;

  for (
    std::size_t i = 0;
    i < candidate.human_path.poses.size();
    ++i)
  {
    const auto & hp =
      candidate.human_path.poses[i].
      pose.position;

    const auto & dp =
      candidate.dog_path.poses[i].
      pose.position;

    if (
      !isCircleFree(
        hp.x,
        hp.y,
        config_.human_collision_radius,
        costmap))
    {
      candidate.human_collision_free =
        false;

      return false;
    }

    if (
      !isCircleFree(
        dp.x,
        dp.y,
        config_.dog_collision_radius,
        costmap))
    {
      candidate.dog_collision_free =
        false;

      return false;
    }

    if (
      !isSegmentFree(
        hp.x,
        hp.y,
        dp.x,
        dp.y,
        costmap))
    {
      candidate.rope_collision_free =
        false;

      return false;
    }
  }

  return true;
}


double SmoothLocalPlanner::computeCandidateCost(
  const SmoothCandidate & candidate) const
{
  /*
   * 第一版：
   *  - 尽量靠近 reference
   *  - 尽量不改变终点方向
   *  - 尽量降低最大曲率
   */
  return
    2.0 *
    std::abs(
      candidate.lateral_offset) +
    0.5 *
    std::abs(
      candidate.heading_offset) +
    4.0 *
    candidate.max_abs_curvature;
}


SmoothPlanResult SmoothLocalPlanner::plan(
  const HumanState & human,
  const DogState & dog,
  const nav_msgs::msg::Path & reference_path,
  nav2_costmap_2d::Costmap2D * costmap)
{
  SmoothPlanResult result;

  if (
    !human.valid ||
    reference_path.poses.size() < 2 ||
    !costmap)
  {
    result.message =
      "invalid input";

    return result;
  }

  /*
   * 当前人 -> 狗的向量。
   * 在 taut smooth mode 中应该近似为长度 Lxy。
   */
  const double tether_dx =
    dog.x - human.x;

  const double tether_dy =
    dog.y - human.y;

  const double tether_distance =
    std::hypot(
    tether_dx,
    tether_dy);

  if (
    std::abs(
      tether_distance -
      config_.leash_horizontal_length) >  // Lxy
    config_.taut_tolerance)
  {
    result.message =
      "tether is not compatible with taut smooth mode";

    return result;
  }

  const double tether_yaw =
    std::atan2(
    tether_dy,
    tether_dx);

  const double human_tether_angle =
    std::abs(
    angleDifference(
      human.yaw,
      tether_yaw));

  if (
    human_tether_angle >
    config_.max_tether_human_angle)
  {
    result.message =
      "human/tether alignment outside smooth entry condition";

    return result;
  }

  geometry_msgs::msg::PoseStamped start_pose;

  start_pose.header =
    reference_path.header;

  start_pose.pose.position.x =
    human.x;

  start_pose.pose.position.y =
    human.y;

  start_pose.pose.position.z =
    0.0;

  /*
   * 关键：
   * smooth candidate 的初始切线使用当前绳方向，
   * 从而满足
   *
   * p_d(0) = p_h(0) + Lxy T(0)
   *
   * 与真实狗位置连续。
   */
  setYaw(
    start_pose.pose.orientation,
    tether_yaw);

  const auto & reference_goal =
    reference_path.poses.back();

  const double reference_goal_yaw =
    quaternionToYaw(
    reference_goal.pose.orientation);

  /*
   * 第一版候选集合：
   * 9 lateral offsets × 5 heading offsets = 45
   */
  const std::vector<double>
    lateral_offsets{
    0.0,
    0.20, -0.20,
    0.40, -0.40,
    0.60, -0.60,
    0.80, -0.80};

  const std::vector<double>
    heading_offsets{
    0.0,
    10.0 * PI / 180.0,
    -10.0 * PI / 180.0,
    20.0 * PI / 180.0,
    -20.0 * PI / 180.0};

  // ============================================================
  // 修改: 使用纯降速序列 (不再依赖 measured_speed)
  // ============================================================
  const std::vector<double>
    speed_attempts =
    buildSpeedAttempts(
    human.measured_speed);  // 参数虽然传入，但函数内部已忽略

  for (
    const double planned_speed :
    speed_attempts)
  {
    const double curvature_limit =
      computeCurvatureLimit(
      planned_speed);

    SmoothCandidate best_this_round;

    bool found_this_round = false;

    double best_cost =
      std::numeric_limits<double>::infinity();

    for (
      const double lateral :
      lateral_offsets)
    {
      for (
        const double heading :
        heading_offsets)
      {
        ++result.generated_count;

        geometry_msgs::msg::PoseStamped
          goal_pose =
          reference_goal;

        goal_pose.header =
          reference_path.header;

        const double normal_x =
          -std::sin(
          reference_goal_yaw);

        const double normal_y =
          std::cos(
          reference_goal_yaw);

        goal_pose.pose.position.x +=
          lateral *
          normal_x;

        goal_pose.pose.position.y +=
          lateral *
          normal_y;

        setYaw(
          goal_pose.pose.orientation,
          reference_goal_yaw +
          heading);

        SmoothCandidate candidate;

        candidate.lateral_offset =
          lateral;

        candidate.heading_offset =
          heading;

        candidate.planned_human_speed =
          planned_speed;

        candidate.human_path =
          generateQuinticCandidate(
          start_pose,
          goal_pose);

        if (
          candidate.human_path.poses.size() <
          3)
        {
          continue;
        }

        const ProcessedPath processed =
          path_processor_.process(
          candidate.human_path);

        candidate.human_path =
          processed.path;

        candidate.curvature =
          processed.curvatures;

        if (
          !checkKinematics(
            candidate,
            planned_speed,
            curvature_limit))
        {
          continue;
        }

        ++result.kinematic_feasible_count;

        candidate.dog_path =
          deriveDogPath(
          candidate.human_path);

        if (
          !checkCollisions(
            candidate,
            costmap))
        {
          continue;
        }

        ++result.collision_feasible_count;

        candidate.feasible = true;

        candidate.cost =
          computeCandidateCost(
          candidate);

        if (
          candidate.cost <
          best_cost)
        {
          best_cost =
            candidate.cost;

          best_this_round =
            candidate;

          found_this_round =
            true;
        }
      }
    }

    /*
     * 重要：
     * 高速度整轮 45 条全部测试完，
     * 有解就直接选这一速度下最优的。
     *
     * 只有整轮无解，才降速重新生成/检查候选。
     */
    if (found_this_round) {
      result.success = true;

      result.best_candidate =
        best_this_round;

      result.selected_speed =
        planned_speed;

      result.curvature_limit =
        curvature_limit;

      result.message =
        "smooth joint plan found";

      return result;
    }
  }

  result.message =
    "no jointly feasible smooth candidate";

  return result;
}

}  // namespace hybrid_guidance_controller
