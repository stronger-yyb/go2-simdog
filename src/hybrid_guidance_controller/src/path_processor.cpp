#include "hybrid_guidance_controller/path_processor.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>


namespace hybrid_guidance_controller
{

namespace
{

constexpr double EPS = 1e-9;


double distance2D(
  const geometry_msgs::msg::Point & a,
  const geometry_msgs::msg::Point & b)
{
  return std::hypot(
    b.x - a.x,
    b.y - a.y);
}


geometry_msgs::msg::Point interpolatePoint(
  const geometry_msgs::msg::Point & p0,
  const geometry_msgs::msg::Point & p1,
  const double ratio)
{
  geometry_msgs::msg::Point p;

  p.x = p0.x + ratio * (p1.x - p0.x);
  p.y = p0.y + ratio * (p1.y - p0.y);
  p.z = p0.z + ratio * (p1.z - p0.z);

  return p;
}


void setYawQuaternion(
  geometry_msgs::msg::Quaternion & q,
  const double yaw)
{
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(yaw * 0.5);
  q.w = std::cos(yaw * 0.5);
}

}  // namespace


PathProcessor::PathProcessor(
  const double sample_resolution)
: sample_resolution_(sample_resolution)
{
  if (sample_resolution_ <= 0.0) {
    throw std::invalid_argument(
            "sample_resolution must be > 0");
  }
}


void PathProcessor::setSampleResolution(
  const double resolution)
{
  if (resolution <= 0.0) {
    throw std::invalid_argument(
            "sample_resolution must be > 0");
  }

  sample_resolution_ = resolution;
}


ProcessedPath PathProcessor::process(
  const nav_msgs::msg::Path & input_path) const
{
  ProcessedPath result;

  if (input_path.poses.empty()) {
    return result;
  }

  result.path = resamplePath(
    input_path,
    result.arc_lengths,
    result.total_length);

  result.yaws = computeYaw(result.path);

  result.curvatures =
    computeCurvature(result.path);

  result.max_abs_curvature = 0.0;

  for (const double kappa : result.curvatures) {
    result.max_abs_curvature =
      std::max(
      result.max_abs_curvature,
      std::abs(kappa));
  }

  return result;
}


nav_msgs::msg::Path PathProcessor::resamplePath(
  const nav_msgs::msg::Path & input_path,
  std::vector<double> & arc_lengths,
  double & total_length) const
{
  nav_msgs::msg::Path output;

  output.header = input_path.header;

  arc_lengths.clear();

  total_length = 0.0;


  if (input_path.poses.empty()) {
    return output;
  }


  /*
   * 先去掉连续重复点。
   */
  std::vector<geometry_msgs::msg::PoseStamped>
    clean_poses;

  clean_poses.reserve(input_path.poses.size());

  clean_poses.push_back(input_path.poses.front());


  for (
    std::size_t i = 1;
    i < input_path.poses.size();
    ++i)
  {
    const auto & previous =
      clean_poses.back().pose.position;

    const auto & current =
      input_path.poses[i].pose.position;

    if (distance2D(previous, current) > EPS) {
      clean_poses.push_back(input_path.poses[i]);
    }
  }


  if (clean_poses.size() == 1) {
    output.poses.push_back(clean_poses.front());

    arc_lengths.push_back(0.0);

    return output;
  }


  /*
   * 计算原始路径累计弧长。
   */
  std::vector<double> cumulative_length(
    clean_poses.size(),
    0.0);


  for (
    std::size_t i = 1;
    i < clean_poses.size();
    ++i)
  {
    cumulative_length[i] =
      cumulative_length[i - 1] +
      distance2D(
      clean_poses[i - 1].pose.position,
      clean_poses[i].pose.position);
  }


  total_length = cumulative_length.back();


  if (total_length < EPS) {
    output.poses.push_back(clean_poses.front());

    arc_lengths.push_back(0.0);

    return output;
  }


  /*
   * 在 s = 0, ds, 2ds ... 上重采样。
   */
  std::size_t segment_index = 0;


  for (
    double sample_s = 0.0;
    sample_s < total_length;
    sample_s += sample_resolution_)
  {
    while (
      segment_index + 1 < cumulative_length.size() &&
      cumulative_length[segment_index + 1] < sample_s)
    {
      ++segment_index;
    }


    if (segment_index + 1 >= clean_poses.size()) {
      break;
    }


    const double s0 =
      cumulative_length[segment_index];

    const double s1 =
      cumulative_length[segment_index + 1];

    const double segment_length =
      s1 - s0;


    double ratio = 0.0;

    if (segment_length > EPS) {
      ratio =
        (sample_s - s0) /
        segment_length;
    }


    ratio =
      std::clamp(ratio, 0.0, 1.0);


    geometry_msgs::msg::PoseStamped pose;

    pose.header = output.header;

    pose.pose.position =
      interpolatePoint(
      clean_poses[segment_index].pose.position,
      clean_poses[segment_index + 1].pose.position,
      ratio);

    pose.pose.orientation.w = 1.0;


    output.poses.push_back(pose);

    arc_lengths.push_back(sample_s);
  }


  /*
   * 最后一个原始点必须保留。
   */
  geometry_msgs::msg::PoseStamped final_pose =
    clean_poses.back();

  final_pose.header = output.header;


  if (output.poses.empty() ||
    distance2D(
      output.poses.back().pose.position,
      final_pose.pose.position) > EPS)
  {
    output.poses.push_back(final_pose);

    arc_lengths.push_back(total_length);
  }


  return output;
}


std::vector<double> PathProcessor::computeYaw(
  nav_msgs::msg::Path & path) const
{
  std::vector<double> yaws(
    path.poses.size(),
    0.0);


  if (path.poses.size() < 2) {
    return yaws;
  }


  for (
    std::size_t i = 0;
    i < path.poses.size();
    ++i)
  {
    double dx = 0.0;
    double dy = 0.0;


    if (i == 0) {
      dx =
        path.poses[1].pose.position.x -
        path.poses[0].pose.position.x;

      dy =
        path.poses[1].pose.position.y -
        path.poses[0].pose.position.y;
    }
    else if (i == path.poses.size() - 1) {
      dx =
        path.poses[i].pose.position.x -
        path.poses[i - 1].pose.position.x;

      dy =
        path.poses[i].pose.position.y -
        path.poses[i - 1].pose.position.y;
    }
    else {
      /*
       * 中央差分近似切线。
       */
      dx =
        path.poses[i + 1].pose.position.x -
        path.poses[i - 1].pose.position.x;

      dy =
        path.poses[i + 1].pose.position.y -
        path.poses[i - 1].pose.position.y;
    }


    const double yaw =
      std::atan2(dy, dx);

    yaws[i] = yaw;


    setYawQuaternion(
      path.poses[i].pose.orientation,
      yaw);
  }


  return yaws;
}


std::vector<double>
PathProcessor::computeCurvature(
  const nav_msgs::msg::Path & path) const
{
  std::vector<double> curvature(
    path.poses.size(),
    0.0);


  if (path.poses.size() < 3) {
    return curvature;
  }


  /*
   * 使用三点外接圆曲率：
   *
   * kappa =
   * 2 (a x b)
   * -------------------------
   * |a| |b| |p2 - p0|
   *
   * 保留符号：
   * 左转 > 0
   * 右转 < 0
   */
  for (
    std::size_t i = 1;
    i + 1 < path.poses.size();
    ++i)
  {
    const auto & p0 =
      path.poses[i - 1].pose.position;

    const auto & p1 =
      path.poses[i].pose.position;

    const auto & p2 =
      path.poses[i + 1].pose.position;


    const double ax = p1.x - p0.x;
    const double ay = p1.y - p0.y;

    const double bx = p2.x - p1.x;
    const double by = p2.y - p1.y;

    const double cx = p2.x - p0.x;
    const double cy = p2.y - p0.y;


    const double a_length =
      std::hypot(ax, ay);

    const double b_length =
      std::hypot(bx, by);

    const double c_length =
      std::hypot(cx, cy);


    const double denominator =
      a_length *
      b_length *
      c_length;


    if (denominator < EPS) {
      curvature[i] = 0.0;
      continue;
    }


    const double cross =
      ax * by -
      ay * bx;


    curvature[i] =
      2.0 * cross /
      denominator;
  }


  /*
   * 端点没有左右两个邻点，
   * 使用最近内部点曲率。
   */
  curvature.front() =
    curvature[1];

  curvature.back() =
    curvature[curvature.size() - 2];


  return curvature;
}

}  // namespace hybrid_guidance_controller
