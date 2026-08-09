#ifndef HYBRID_GUIDANCE_CONTROLLER__PATH_PROCESSOR_HPP_
#define HYBRID_GUIDANCE_CONTROLLER__PATH_PROCESSOR_HPP_

#include <vector>

#include "nav_msgs/msg/path.hpp"


namespace hybrid_guidance_controller
{

struct ProcessedPath
{
  nav_msgs::msg::Path path;

  std::vector<double> arc_lengths;
  std::vector<double> yaws;
  std::vector<double> curvatures;

  double total_length{0.0};
  double max_abs_curvature{0.0};
};


class PathProcessor
{
public:
  explicit PathProcessor(double sample_resolution = 0.05);

  void setSampleResolution(double resolution);

  ProcessedPath process(
    const nav_msgs::msg::Path & input_path) const;

private:
  nav_msgs::msg::Path resamplePath(
    const nav_msgs::msg::Path & input_path,
    std::vector<double> & arc_lengths,
    double & total_length) const;

  std::vector<double> computeYaw(
    nav_msgs::msg::Path & path) const;

  std::vector<double> computeCurvature(
    const nav_msgs::msg::Path & path) const;

  double sample_resolution_{0.05};
};

}  // namespace hybrid_guidance_controller

#endif
