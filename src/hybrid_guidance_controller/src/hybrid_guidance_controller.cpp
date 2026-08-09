#include "hybrid_guidance_controller/hybrid_guidance_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "pluginlib/class_list_macros.hpp"


namespace hybrid_guidance_controller
{

double HybridGuidanceController::quaternionToYaw(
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


// ============================================================
// computeDogTrackingCommand - 将路径转换为速度指令
// ============================================================
geometry_msgs::msg::Twist
HybridGuidanceController::computeDogTrackingCommand(
  const HumanState & human,
  const DogState & dog,
  const SmoothCandidate & candidate,
  const double human_speed) const
{
  geometry_msgs::msg::Twist command;

  const auto & dog_path =
    candidate.dog_path;

  if (
    dog_path.poses.size() < 2 ||
    candidate.curvature.empty())
  {
    return command;
  }

  // 1. 找当前狗离 dog path 最近的点
  std::size_t nearest_index = 0;
  double nearest_distance =
    std::numeric_limits<double>::infinity();

  for (
    std::size_t i = 0;
    i < dog_path.poses.size();
    ++i)
  {
    const double dx =
      dog_path.poses[i].pose.position.x -
      dog.x;

    const double dy =
      dog_path.poses[i].pose.position.y -
      dog.y;

    const double distance =
      std::hypot(dx, dy);

    if (distance < nearest_distance)
    {
      nearest_distance = distance;
      nearest_index = i;
    }
  }

  // 2. 沿路径向前取一个 preview 点
  std::size_t preview_index = nearest_index;
  double accumulated = 0.0;

  for (
    std::size_t i = nearest_index + 1;
    i < dog_path.poses.size();
    ++i)
  {
    const auto & p0 =
      dog_path.poses[i - 1].pose.position;

    const auto & p1 =
      dog_path.poses[i].pose.position;

    accumulated +=
      std::hypot(p1.x - p0.x, p1.y - p0.y);

    preview_index = i;

    if (accumulated >= dog_lookahead_distance_)
    {
      break;
    }
  }

  const auto & nearest_pose =
    dog_path.poses[nearest_index].pose;

  const auto & preview_pose =
    dog_path.poses[preview_index].pose;

  const double path_yaw =
    quaternionToYaw(preview_pose.orientation);

  const std::size_t curvature_index =
    std::min(
      preview_index,
      candidate.curvature.size() - 1);

  const double kappa =
    candidate.curvature[curvature_index];

  // 3. 理论前馈
  // vd = vh * T + Lxy * vh * kappa * N
  double velocity_world_x =
    human_speed * std::cos(path_yaw) -
    leash_horizontal_length_ * human_speed * kappa * std::sin(path_yaw);

  double velocity_world_y =
    human_speed * std::sin(path_yaw) +
    leash_horizontal_length_ * human_speed * kappa * std::cos(path_yaw);

  // 4. 对 dog path 做位置反馈
  const double error_x =
    nearest_pose.position.x - dog.x;

  const double error_y =
    nearest_pose.position.y - dog.y;

  velocity_world_x += dog_position_gain_ * error_x;
  velocity_world_y += dog_position_gain_ * error_y;

  // 5. 绳水平长度反馈
  const double tether_x =
    dog.x - human.x;

  const double tether_y =
    dog.y - human.y;

  const double tether_length =
    std::hypot(tether_x, tether_y);

  if (tether_length > 1e-6)
  {
    const double tether_error =
      tether_length - leash_horizontal_length_;

    double correction =
      -tether_length_gain_ * tether_error;

    correction =
      std::clamp(
        correction,
        -max_tether_correction_,
        max_tether_correction_);

    const double tether_unit_x =
      tether_x / tether_length;

    const double tether_unit_y =
      tether_y / tether_length;

    velocity_world_x += correction * tether_unit_x;
    velocity_world_y += correction * tether_unit_y;
  }

  // 6. world velocity -> dog body frame
  const double c = std::cos(dog.yaw);
  const double s = std::sin(dog.yaw);

  double body_vx =
    c * velocity_world_x +
    s * velocity_world_y;

  double body_vy =
    -s * velocity_world_x +
    c * velocity_world_y;

  // 7. yaw tracking
  const double yaw_error =
    std::atan2(
      std::sin(path_yaw - dog.yaw),
      std::cos(path_yaw - dog.yaw));

  double wz =
    human_speed * kappa +
    dog_yaw_gain_ * yaw_error;

  // 8. 命令限幅
  body_vx =
    std::clamp(
      body_vx,
      -dog_max_cmd_vx_,
      dog_max_cmd_vx_);

  body_vy =
    std::clamp(
      body_vy,
      -dog_max_cmd_vy_,
      dog_max_cmd_vy_);

  wz =
    std::clamp(
      wz,
      -dog_max_cmd_wz_,
      dog_max_cmd_wz_);

  command.linear.x = body_vx;
  command.linear.y = body_vy;
  command.angular.z = wz;

  return command;
}


void HybridGuidanceController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  const std::shared_ptr<tf2_ros::Buffer> tf,
  const std::shared_ptr<
    nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  auto node =
    parent.lock();

  if (!node) {
    throw std::runtime_error(
            "Failed to lock lifecycle node");
  }

  plugin_name_ =
    std::move(name);

  logger_ =
    node->get_logger();

  clock_ =
    node->get_clock();

  tf_ =
    tf;

  costmap_ros_ =
    costmap_ros;


  auto get_double =
    [&](
    const std::string & parameter_name,
    const double default_value)
    {
      const std::string full_name =
        plugin_name_ + "." +
        parameter_name;

      if (
        !node->has_parameter(
          full_name))
      {
        node->declare_parameter<double>(
          full_name,
          default_value);
      }

      double value =
        default_value;

      node->get_parameter(
        full_name,
        value);

      return value;
    };


  auto get_bool =
    [&](
    const std::string & parameter_name,
    const bool default_value)
    {
      const std::string full_name =
        plugin_name_ + "." +
        parameter_name;

      if (
        !node->has_parameter(
          full_name))
      {
        node->declare_parameter<bool>(
          full_name,
          default_value);
      }

      bool value =
        default_value;

      node->get_parameter(
        full_name,
        value);

      return value;
    };


  auto get_string =
    [&](
    const std::string & parameter_name,
    const std::string & default_value)
    {
      const std::string full_name =
        plugin_name_ + "." +
        parameter_name;

      if (
        !node->has_parameter(
          full_name))
      {
        node->declare_parameter<std::string>(
          full_name,
          default_value);
      }

      std::string value =
        default_value;

      node->get_parameter(
        full_name,
        value);

      return value;
    };


  // ---------- 路径处理参数 ----------
  local_path_length_ =
    get_double(
    "local_path_length",
    5.0);

  path_sample_resolution_ =
    get_double(
    "path_sample_resolution",
    0.05);

  human_state_timeout_ =
    get_double(
    "human_state_timeout",
    0.5);

  // ---------- 人体状态 ----------
  const std::string human_odom_topic =
    get_string(
    "human_odom_topic",
    "/human/odom");

  const std::string human_frame =
    get_string(
    "human_frame",
    "odom");

  const double speed_filter_alpha =
    get_double(
    "human_speed_filter_alpha",
    0.2);

  const double human_speed_estimate_max =
    get_double(
    "human_speed_estimate_max",
    1.5);

  // ---------- 运动控制参数 (新增) ----------
  enable_motion_ =
    get_bool(
    "enable_motion",
    false);

  dog_lookahead_distance_ =
    get_double(
    "dog_lookahead_distance",
    0.20);

  dog_position_gain_ =
    get_double(
    "dog_position_gain",
    0.80);

  dog_yaw_gain_ =
    get_double(
    "dog_yaw_gain",
    1.20);

  tether_length_gain_ =
    get_double(
    "tether_length_gain",
    0.80);

  max_tether_correction_ =
    get_double(
    "max_tether_correction",
    0.12);

  dog_max_cmd_vx_ =
    get_double(
    "dog_max_cmd_vx",
    0.50);

  dog_max_cmd_vy_ =
    get_double(
    "dog_max_cmd_vy",
    0.30);

  dog_max_cmd_wz_ =
    get_double(
    "dog_max_cmd_wz",
    0.50);

  // ---------- 路径处理器 ----------
  path_processor_ =
    std::make_unique<PathProcessor>(
    path_sample_resolution_);

  // ---------- 人体状态估计器 ----------
  human_state_estimator_ =
    std::make_unique<
    HumanStateEstimator>(
    node,
    human_odom_topic,
    human_frame,
    speed_filter_alpha,
    human_speed_estimate_max);

  // ---------- Smooth Planner 配置 ----------
  SmoothPlannerConfig config;

  config.sample_resolution =
    path_sample_resolution_;

  // 修正: leash_length -> leash_horizontal_length
  leash_horizontal_length_ =
    get_double(
    "leash_horizontal_length",
    1.20);

  config.leash_horizontal_length =
    leash_horizontal_length_;

  config.human_collision_radius =
    get_double(
    "human_collision_radius",
    0.48);

  config.dog_collision_radius =
    get_double(
    "dog_collision_radius",
    0.50);

  config.nominal_human_speed =
    get_double(
    "nominal_human_speed",
    0.40);

  config.min_human_speed =
    get_double(
    "min_human_speed",
    0.15);

  config.speed_step =
    get_double(
    "human_speed_step",
    0.10);

  config.human_max_yaw_rate =
    get_double(
    "human_max_yaw_rate",
    0.60);

  config.dog_max_speed =
    get_double(
    "dog_max_speed",
    0.80);

  config.dog_max_lateral_speed =
    get_double(
    "dog_max_lateral_speed",
    0.35);

  config.dog_max_crab_angle =
    get_double(
    "dog_max_crab_angle",
    0.523599);

  config.curvature_safety_factor =
    get_double(
    "curvature_safety_factor",
    0.90);

  config.taut_tolerance =
    get_double(
    "taut_tolerance",
    0.20);

  config.max_tether_human_angle =
    get_double(
    "max_tether_human_angle",
    0.349066);

  smooth_local_planner_ =
    std::make_unique<
    SmoothLocalPlanner>(
    config);

  // ---------- 发布器 ----------
  auto path_qos =
    rclcpp::QoS(
    rclcpp::KeepLast(1))
    .reliable()
    .transient_local();

  local_reference_pub_ =
    node->create_publisher<
    nav_msgs::msg::Path>(
    "/guidance/local_reference_path",
    path_qos);

  resampled_reference_pub_ =
    node->create_publisher<
    nav_msgs::msg::Path>(
    "/guidance/resampled_reference_path",
    path_qos);

  selected_human_path_pub_ =
    node->create_publisher<
    nav_msgs::msg::Path>(
    "/guidance/selected_human_path",
    path_qos);

  selected_dog_path_pub_ =
    node->create_publisher<
    nav_msgs::msg::Path>(
    "/guidance/selected_dog_path",
    path_qos);

  selected_human_speed_pub_ =
    node->create_publisher<
    std_msgs::msg::Float64>(
    "/guidance/selected_human_speed",
    path_qos);

  RCLCPP_INFO(
    logger_,
    "HybridGuidanceController configured");

  RCLCPP_INFO(
    logger_,
    "local_path_length = %.2f m",
    local_path_length_);

  RCLCPP_INFO(
    logger_,
    "path_sample_resolution = %.3f m",
    path_sample_resolution_);

  RCLCPP_INFO(
    logger_,
    "leash_horizontal_length = %.2f m",
    leash_horizontal_length_);

  RCLCPP_INFO(
    logger_,
    "enable_motion = %s",
    enable_motion_ ? "true" : "false");
}


void HybridGuidanceController::activate()
{
  if (local_reference_pub_) {
    local_reference_pub_->on_activate();
  }

  if (resampled_reference_pub_) {
    resampled_reference_pub_->on_activate();
  }

  if (selected_human_path_pub_) {
    selected_human_path_pub_->on_activate();
  }

  if (selected_dog_path_pub_) {
    selected_dog_path_pub_->on_activate();
  }

  if (selected_human_speed_pub_) {
    selected_human_speed_pub_->on_activate();
  }

  RCLCPP_INFO(
    logger_,
    "Activating HybridGuidanceController");
}


void HybridGuidanceController::deactivate()
{
  if (local_reference_pub_) {
    local_reference_pub_->on_deactivate();
  }

  if (resampled_reference_pub_) {
    resampled_reference_pub_->on_deactivate();
  }

  if (selected_human_path_pub_) {
    selected_human_path_pub_->on_deactivate();
  }

  if (selected_dog_path_pub_) {
    selected_dog_path_pub_->on_deactivate();
  }

  if (selected_human_speed_pub_) {
    selected_human_speed_pub_->on_deactivate();
  }

  RCLCPP_INFO(
    logger_,
    "Deactivating HybridGuidanceController");
}


void HybridGuidanceController::cleanup()
{
  global_plan_.poses.clear();

  path_processor_.reset();
  human_state_estimator_.reset();
  smooth_local_planner_.reset();

  local_reference_pub_.reset();
  resampled_reference_pub_.reset();
  selected_human_path_pub_.reset();
  selected_dog_path_pub_.reset();
  selected_human_speed_pub_.reset();
  tf_.reset();
  costmap_ros_.reset();

  RCLCPP_INFO(
    logger_,
    "Cleaning up HybridGuidanceController");
}


void HybridGuidanceController::setPlan(
  const nav_msgs::msg::Path & path)
{
  global_plan_ =
    path;

  RCLCPP_INFO(
    logger_,
    "Received reference path: %zu poses, frame='%s'",
    global_plan_.poses.size(),
    global_plan_.header.frame_id.c_str());
}


nav_msgs::msg::Path
HybridGuidanceController::extractLocalPath(
  const geometry_msgs::msg::PoseStamped &
  reference_pose) const
{
  nav_msgs::msg::Path local_path;

  local_path.header =
    global_plan_.header;

  if (global_plan_.poses.empty()) {
    return local_path;
  }

  if (
    global_plan_.header.frame_id !=
    reference_pose.header.frame_id)
  {
    RCLCPP_WARN(
      logger_,
      "Reference path frame '%s' != human frame '%s'",
      global_plan_.header.frame_id.c_str(),
      reference_pose.header.frame_id.c_str());

    return local_path;
  }


  std::size_t nearest_index = 0;

  double nearest_distance =
    std::numeric_limits<double>::infinity();


  for (
    std::size_t i = 0;
    i < global_plan_.poses.size();
    ++i)
  {
    const double dx =
      global_plan_.poses[i].
      pose.position.x -
      reference_pose.pose.position.x;

    const double dy =
      global_plan_.poses[i].
      pose.position.y -
      reference_pose.pose.position.y;

    const double distance =
      std::hypot(dx, dy);

    if (
      distance <
      nearest_distance)
    {
      nearest_distance =
        distance;

      nearest_index =
        i;
    }
  }


  double accumulated_length = 0.0;

  local_path.poses.push_back(
    global_plan_.poses[
      nearest_index]);


  for (
    std::size_t i =
      nearest_index + 1;
    i < global_plan_.poses.size();
    ++i)
  {
    const auto & previous =
      global_plan_.poses[i - 1].
      pose.position;

    const auto & current =
      global_plan_.poses[i].
      pose.position;

    accumulated_length +=
      std::hypot(
      current.x - previous.x,
      current.y - previous.y);

    local_path.poses.push_back(
      global_plan_.poses[i]);

    if (
      accumulated_length >=
      local_path_length_)
    {
      break;
    }
  }


  return local_path;
}


geometry_msgs::msg::TwistStamped
HybridGuidanceController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker *)
{
  geometry_msgs::msg::TwistStamped cmd_vel;

  cmd_vel.header.stamp =
    clock_->now();

  cmd_vel.header.frame_id =
    pose.header.frame_id;

  // 默认零速度 (fail-safe)
  cmd_vel.twist.linear.x = 0.0;
  cmd_vel.twist.linear.y = 0.0;
  cmd_vel.twist.angular.z = 0.0;


  if (global_plan_.poses.empty()) {
    return cmd_vel;
  }


  if (
    !human_state_estimator_ ||
    !human_state_estimator_->isFresh(
      human_state_timeout_))
  {
    RCLCPP_WARN_THROTTLE(
      logger_,
      *clock_,
      1000,
      "No fresh human state; smooth planning disabled");

    return cmd_vel;
  }


  const HumanState human =
    human_state_estimator_->getState();


  DogState dog;

  dog.x =
    pose.pose.position.x;

  dog.y =
    pose.pose.position.y;

  dog.yaw =
    quaternionToYaw(
    pose.pose.orientation);

  dog.vx =
    velocity.linear.x;

  dog.vy =
    velocity.linear.y;

  dog.wz =
    velocity.angular.z;


  geometry_msgs::msg::PoseStamped
    human_pose;

  human_pose.header.stamp =
    clock_->now();

  human_pose.header.frame_id =
    human.frame_id;

  human_pose.pose.position.x =
    human.x;

  human_pose.pose.position.y =
    human.y;

  human_pose.pose.position.z =
    0.0;


  /*
   * 关键修改：
   * reference path 现在根据“人”的当前位置截取，
   * 而不是根据狗的位置。
   */
  const nav_msgs::msg::Path
    local_reference =
    extractLocalPath(
    human_pose);


  if (
    local_reference_pub_ &&
    local_reference_pub_->is_activated())
  {
    local_reference_pub_->publish(
      local_reference);
  }


  if (
    local_reference.poses.size() <
    2)
  {
    return cmd_vel;
  }


  const ProcessedPath
    processed_reference =
    path_processor_->process(
    local_reference);


  if (
    resampled_reference_pub_ &&
    resampled_reference_pub_->
    is_activated())
  {
    resampled_reference_pub_->publish(
      processed_reference.path);
  }


  const auto start_time =
    std::chrono::steady_clock::now();


  SmoothPlanResult result =
    smooth_local_planner_->plan(
    human,
    dog,
    processed_reference.path,
    costmap_ros_->getCostmap());


  const auto end_time =
    std::chrono::steady_clock::now();

  const double elapsed_ms =
    std::chrono::duration<
    double,
    std::milli>(
    end_time - start_time).count();


  // ============================================================
  // 规划成功时处理
  // ============================================================
  if (result.success) {
    if (
      selected_human_path_pub_ &&
      selected_human_path_pub_->
      is_activated())
    {
      selected_human_path_pub_->publish(
        result.best_candidate.human_path);
    }

    if (
      selected_dog_path_pub_ &&
      selected_dog_path_pub_->
      is_activated())
    {
      selected_dog_path_pub_->publish(
        result.best_candidate.dog_path);
    }

    if (
      selected_human_speed_pub_ &&
      selected_human_speed_pub_->
      is_activated())
    {
      std_msgs::msg::Float64 speed_msg;

      speed_msg.data =
        result.selected_speed;

      selected_human_speed_pub_->
        publish(speed_msg);
    }

    // ============================================================
    // 新增: 如果 enable_motion == true，输出实际速度指令
    // ============================================================
    if (enable_motion_) {
      cmd_vel.twist =
        computeDogTrackingCommand(
          human,
          dog,
          result.best_candidate,
          result.selected_speed);
    }

    RCLCPP_INFO_THROTTLE(
      logger_,
      *clock_,
      1000,
      "Smooth plan OK: "
      "vh=%.2f m/s, "
      "kappa_limit=%.3f 1/m, "
      "max_kappa=%.3f 1/m, "
      "offset=%.2f m, "
      "generated=%zu, "
      "kinematic=%zu, "
      "collision_free=%zu, "
      "time=%.2f ms",
      result.selected_speed,
      result.curvature_limit,
      result.best_candidate.
      max_abs_curvature,
      result.best_candidate.
      lateral_offset,
      result.generated_count,
      result.kinematic_feasible_count,
      result.collision_feasible_count,
      elapsed_ms);
  }
  // ============================================================
  // 规划失败时处理
  // ============================================================
  else {
    /*
     * 清空 transient-local 中的旧路径，
     * 防止 RViz 误以为旧路线仍然有效。
     */
    nav_msgs::msg::Path empty;

    empty.header =
      processed_reference.path.header;

    if (
      selected_human_path_pub_ &&
      selected_human_path_pub_->
      is_activated())
    {
      selected_human_path_pub_->publish(
        empty);
    }

    if (
      selected_dog_path_pub_ &&
      selected_dog_path_pub_->
      is_activated())
    {
      selected_dog_path_pub_->publish(
        empty);
    }

    if (
      selected_human_speed_pub_ &&
      selected_human_speed_pub_->
      is_activated())
    {
      std_msgs::msg::Float64 speed_msg;

      speed_msg.data = 0.0;

      selected_human_speed_pub_->
        publish(speed_msg);
    }

    // 规划失败时强制输出零速度 (cmd_vel 已经是零)
    // 不需要额外操作

    RCLCPP_WARN_THROTTLE(
      logger_,
      *clock_,
      1000,
      "Smooth planning failed: %s, "
      "generated=%zu, "
      "kinematic=%zu, "
      "collision_free=%zu, "
      "time=%.2f ms",
      result.message.c_str(),
      result.generated_count,
      result.kinematic_feasible_count,
      result.collision_feasible_count,
      elapsed_ms);
  }


  return cmd_vel;
}


void HybridGuidanceController::setSpeedLimit(
  const double &,
  const bool &)
{
  /*
   * 后续再接 Nav2 speed limit。
   */
}

}  // namespace hybrid_guidance_controller


PLUGINLIB_EXPORT_CLASS(
  hybrid_guidance_controller::
  HybridGuidanceController,
  nav2_core::Controller)
