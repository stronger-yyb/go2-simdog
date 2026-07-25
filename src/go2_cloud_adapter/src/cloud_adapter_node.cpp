#include <cmath>
#include <cstddef>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Core>

#include <pcl/filters/crop_box.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <pcl_conversions/pcl_conversions.h>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>


class Go2CloudAdapter : public rclcpp::Node
{
public:
  Go2CloudAdapter()
  : Node("go2_cloud_adapter")
  {
    input_topic_ = declare_parameter<std::string>(
      "input_topic", "/velodyne_points");

    output_topic_ = declare_parameter<std::string>(
      "output_topic", "/planning/cloud");

    expected_frame_ = declare_parameter<std::string>(
      "expected_frame", "velodyne");

    min_range_ = declare_parameter<double>("min_range", 0.30);
    max_range_ = declare_parameter<double>("max_range", 8.00);

    voxel_leaf_size_ = declare_parameter<double>(
      "voxel_leaf_size", 0.05);

    enable_self_filter_ = declare_parameter<bool>(
      "enable_self_filter", true);

    self_min_x_ = declare_parameter<double>("self_min_x", -0.65);
    self_max_x_ = declare_parameter<double>("self_max_x", 0.20);

    self_min_y_ = declare_parameter<double>("self_min_y", -0.35);
    self_max_y_ = declare_parameter<double>("self_max_y", 0.35);

    self_min_z_ = declare_parameter<double>("self_min_z", -0.65);
    self_max_z_ = declare_parameter<double>("self_max_z", 0.10);

    log_every_n_frames_ = declare_parameter<int>(
      "log_every_n_frames", 30);

    validate_parameters();

    // Gazebo 激光点云通常采用传感器 QoS。
    subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(
        &Go2CloudAdapter::cloud_callback,
        this,
        std::placeholders::_1));

    // 输出使用 reliable，便于后续与不同 QoS 的规划器连接。
    auto output_qos = rclcpp::QoS(rclcpp::KeepLast(5));
    output_qos.reliable();

    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      output_topic_,
      output_qos);

    RCLCPP_INFO(
      get_logger(),
      "Input cloud: %s",
      input_topic_.c_str());

    RCLCPP_INFO(
      get_logger(),
      "Output cloud: %s",
      output_topic_.c_str());

    RCLCPP_INFO(
      get_logger(),
      "Expected frame: %s",
      expected_frame_.c_str());

    RCLCPP_INFO(
      get_logger(),
      "Range filter: %.2f m to %.2f m",
      min_range_,
      max_range_);

    RCLCPP_INFO(
      get_logger(),
      "Voxel leaf size: %.3f m",
      voxel_leaf_size_);
  }

private:
  void validate_parameters() const
  {
    if (min_range_ < 0.0) {
      throw std::invalid_argument("min_range must be non-negative");
    }

    if (max_range_ <= min_range_) {
      throw std::invalid_argument(
        "max_range must be greater than min_range");
    }

    if (voxel_leaf_size_ < 0.0) {
      throw std::invalid_argument(
        "voxel_leaf_size must be non-negative");
    }

    if (self_min_x_ >= self_max_x_ ||
        self_min_y_ >= self_max_y_ ||
        self_min_z_ >= self_max_z_)
    {
      throw std::invalid_argument(
        "Self-filter minimum values must be smaller than maximum values");
    }
  }

  static bool has_xyz_fields(
    const sensor_msgs::msg::PointCloud2 & message)
  {
    bool has_x = false;
    bool has_y = false;
    bool has_z = false;

    for (const auto & field : message.fields) {
      if (field.name == "x") {
        has_x = true;
      } else if (field.name == "y") {
        has_y = true;
      } else if (field.name == "z") {
        has_z = true;
      }
    }

    return has_x && has_y && has_z;
  }

  void cloud_callback(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr message)
  {
    ++frame_count_;

    if (!has_xyz_fields(*message)) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(),
        *get_clock(),
        5000,
        "Input PointCloud2 does not contain x, y and z fields");
      return;
    }

    if (!expected_frame_.empty() &&
        message->header.frame_id != expected_frame_)
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        5000,
        "Input frame is '%s', expected '%s'. "
        "The cloud will remain in its original frame.",
        message->header.frame_id.c_str(),
        expected_frame_.c_str());
    }

    auto input_cloud =
      std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();

    try {
      pcl::fromROSMsg(*message, *input_cloud);
    } catch (const std::exception & error) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(),
        *get_clock(),
        5000,
        "Failed to convert PointCloud2 to PCL: %s",
        error.what());
      return;
    }

    const std::size_t input_size = input_cloud->size();

    /*
     * 第一步：移除 NaN 和 Inf。
     */
    auto finite_cloud =
      std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();

    std::vector<int> finite_indices;

    pcl::removeNaNFromPointCloud(
      *input_cloud,
      *finite_cloud,
      finite_indices);

    /*
     * 第二步：欧氏距离裁剪。
     *
     * 点云仍处于传感器坐标系，因此距离是以 Velodyne 为中心计算。
     */
    auto range_filtered_cloud =
      std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();

    range_filtered_cloud->points.reserve(finite_cloud->size());

    const double min_range_squared = min_range_ * min_range_;
    const double max_range_squared = max_range_ * max_range_;

    for (const auto & point : finite_cloud->points) {
      const double range_squared =
        static_cast<double>(point.x) * point.x +
        static_cast<double>(point.y) * point.y +
        static_cast<double>(point.z) * point.z;

      if (range_squared >= min_range_squared &&
          range_squared <= max_range_squared)
      {
        range_filtered_cloud->points.push_back(point);
      }
    }

    range_filtered_cloud->width =
      static_cast<std::uint32_t>(
        range_filtered_cloud->points.size());

    range_filtered_cloud->height = 1;
    range_filtered_cloud->is_dense = true;

    /*
     * 第三步：去除机器人自身点云。
     *
     * CropBox 的 negative=true 表示删除盒子内部的点，
     * 保留盒子外部的点。
     *
     * 盒子坐标位于 Velodyne 坐标系。
     */
    auto self_filtered_cloud =
      std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();

    if (enable_self_filter_) {
      pcl::CropBox<pcl::PointXYZ> crop_box;

      crop_box.setInputCloud(range_filtered_cloud);

      crop_box.setMin(
        Eigen::Vector4f(
          static_cast<float>(self_min_x_),
          static_cast<float>(self_min_y_),
          static_cast<float>(self_min_z_),
          1.0F));

      crop_box.setMax(
        Eigen::Vector4f(
          static_cast<float>(self_max_x_),
          static_cast<float>(self_max_y_),
          static_cast<float>(self_max_z_),
          1.0F));

      crop_box.setNegative(true);
      crop_box.filter(*self_filtered_cloud);
    } else {
      *self_filtered_cloud = *range_filtered_cloud;
    }

    /*
     * 第四步：体素降采样。
     */
    auto output_cloud =
      std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();

    if (voxel_leaf_size_ > 0.0) {
      pcl::VoxelGrid<pcl::PointXYZ> voxel_filter;

      voxel_filter.setInputCloud(self_filtered_cloud);

      const float leaf =
        static_cast<float>(voxel_leaf_size_);

      voxel_filter.setLeafSize(leaf, leaf, leaf);
      voxel_filter.filter(*output_cloud);
    } else {
      *output_cloud = *self_filtered_cloud;
    }

    sensor_msgs::msg::PointCloud2 output_message;
    pcl::toROSMsg(*output_cloud, output_message);

    // 保留原始采集时间和坐标系。
    output_message.header = message->header;

    publisher_->publish(output_message);

    if (log_every_n_frames_ > 0 &&
        frame_count_ % static_cast<std::size_t>(
          log_every_n_frames_) == 0)
    {
      RCLCPP_INFO(
        get_logger(),
        "Cloud points: input=%zu, finite=%zu, range=%zu, "
        "self_filtered=%zu, output=%zu",
        input_size,
        finite_cloud->size(),
        range_filtered_cloud->size(),
        self_filtered_cloud->size(),
        output_cloud->size());
    }

    if (output_cloud->empty()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        5000,
        "Processed cloud is empty. Check the range and self-filter parameters.");
    }
  }

  std::string input_topic_;
  std::string output_topic_;
  std::string expected_frame_;

  double min_range_;
  double max_range_;
  double voxel_leaf_size_;

  bool enable_self_filter_;

  double self_min_x_;
  double self_max_x_;
  double self_min_y_;
  double self_max_y_;
  double self_min_z_;
  double self_max_z_;

  int log_every_n_frames_;

  std::size_t frame_count_{0};

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr
    subscription_;

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
    publisher_;
};


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    rclcpp::spin(std::make_shared<Go2CloudAdapter>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(
      rclcpp::get_logger("go2_cloud_adapter"),
      "Node initialization failed: %s",
      error.what());

    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
