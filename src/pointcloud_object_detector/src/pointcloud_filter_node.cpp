
#include "pointcloud_object_detector.hpp"

#include <chrono>
#include <cmath>
#include <cstddef>
#include <functional>
#include <memory>
#include <vector>

#include <Eigen/Core>

#include <pcl/filters/crop_box.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <pcl_conversions/pcl_conversions.h>

PointCloudObjectDetector::PointCloudObjectDetector()
: Node("pointcloud_object_detector")
{
  // Topic parameters.
  input_topic_ = declare_parameter<std::string>(
    "input_topic",
    "/lidar/points");

  roi_topic_ = declare_parameter<std::string>(
    "roi_topic",
    "/lidar/roi_cloud");

  filtered_topic_ = declare_parameter<std::string>(
    "filtered_topic",
    "/lidar/filtered_cloud");

  // Voxel-grid parameter.
  voxel_size_ = declare_parameter<double>(
    "voxel_size",
    0.05);

  // Broad initial ROI values.
  roi_x_min_ = declare_parameter<double>(
    "roi_x_min",
    -10.0);

  roi_x_max_ = declare_parameter<double>(
    "roi_x_max",
    10.0);

  roi_y_min_ = declare_parameter<double>(
    "roi_y_min",
    -10.0);

  roi_y_max_ = declare_parameter<double>(
    "roi_y_max",
    10.0);

  roi_z_min_ = declare_parameter<double>(
    "roi_z_min",
    -2.0);

  roi_z_max_ = declare_parameter<double>(
    "roi_z_max",
    3.0);

  if (voxel_size_ <= 0.0) {
    RCLCPP_WARN(
      get_logger(),
      "Invalid voxel size %.3f. Using 0.05 m instead.",
      voxel_size_);

    voxel_size_ = 0.05;
  }

  // Best-effort subscription is compatible with both reliable and
  // best-effort sensor publishers.
  const auto input_qos = rclcpp::SensorDataQoS();

  // The output only needs to keep the newest processed cloud.
  auto output_qos = rclcpp::QoS(rclcpp::KeepLast(1));
  output_qos.reliable();
  output_qos.durability_volatile();

  roi_publisher_ =
    create_publisher<sensor_msgs::msg::PointCloud2>(
      roi_topic_,
      output_qos);

  filtered_publisher_ =
    create_publisher<sensor_msgs::msg::PointCloud2>(
      filtered_topic_,
      output_qos);

  pointcloud_subscription_ =
    create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_,
      input_qos,
      std::bind(
        &PointCloudObjectDetector::pointCloudCallback,
        this,
        std::placeholders::_1));

  RCLCPP_INFO(
    get_logger(),
    "Point-cloud filtering node started.");

  RCLCPP_INFO(
    get_logger(),
    "Input topic: %s",
    input_topic_.c_str());

  RCLCPP_INFO(
    get_logger(),
    "ROI output topic: %s",
    roi_topic_.c_str());

  RCLCPP_INFO(
    get_logger(),
    "Voxel output topic: %s",
    filtered_topic_.c_str());

  RCLCPP_INFO(
    get_logger(),
    "Voxel size: %.3f m",
    voxel_size_);

  RCLCPP_INFO(
    get_logger(),
    "ROI: x=[%.2f, %.2f], y=[%.2f, %.2f], z=[%.2f, %.2f]",
    roi_x_min_,
    roi_x_max_,
    roi_y_min_,
    roi_y_max_,
    roi_z_min_,
    roi_z_max_);
}

void PointCloudObjectDetector::pointCloudCallback(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr message)
{
  const auto processing_start =
    std::chrono::steady_clock::now();

  // Convert ROS PointCloud2 into a PCL XYZ cloud.
  auto input_cloud =
    std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();

  pcl::fromROSMsg(*message, *input_cloud);

  const std::size_t input_count = input_cloud->size();

  if (input_cloud->empty()) {
    RCLCPP_WARN(
      get_logger(),
      "Received an empty point cloud.");

    return;
  }

  // Remove points containing NaN coordinates.
  auto valid_cloud =
    std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();

  std::vector<int> valid_indices;

  pcl::removeNaNFromPointCloud(
    *input_cloud,
    *valid_cloud,
    valid_indices);

  const std::size_t valid_count = valid_cloud->size();

  // Apply region-of-interest filtering.
  pcl::CropBox<pcl::PointXYZ> crop_box;
  crop_box.setInputCloud(valid_cloud);

  crop_box.setMin(
    Eigen::Vector4f(
      static_cast<float>(roi_x_min_),
      static_cast<float>(roi_y_min_),
      static_cast<float>(roi_z_min_),
      1.0F));

  crop_box.setMax(
    Eigen::Vector4f(
      static_cast<float>(roi_x_max_),
      static_cast<float>(roi_y_max_),
      static_cast<float>(roi_z_max_),
      1.0F));

  auto roi_cloud =
    std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();

  crop_box.filter(*roi_cloud);

  const std::size_t roi_count = roi_cloud->size();

  // Publish the ROI-filtered cloud separately.
  sensor_msgs::msg::PointCloud2 roi_message;
  pcl::toROSMsg(*roi_cloud, roi_message);

  // Preserve the original frame and timestamp.
  roi_message.header = message->header;

  roi_publisher_->publish(roi_message);

  // Apply voxel-grid downsampling.
  pcl::VoxelGrid<pcl::PointXYZ> voxel_grid;
  voxel_grid.setInputCloud(roi_cloud);

  const float leaf_size =
    static_cast<float>(voxel_size_);

  voxel_grid.setLeafSize(
    leaf_size,
    leaf_size,
    leaf_size);

  auto filtered_cloud =
    std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();

  voxel_grid.filter(*filtered_cloud);

  const std::size_t filtered_count =
    filtered_cloud->size();

  // Convert the result back to ROS PointCloud2.
  sensor_msgs::msg::PointCloud2 filtered_message;
  pcl::toROSMsg(*filtered_cloud, filtered_message);

  filtered_message.header = message->header;

  filtered_publisher_->publish(filtered_message);

  const auto processing_end =
    std::chrono::steady_clock::now();

  const double processing_time_ms =
    std::chrono::duration<double, std::milli>(
      processing_end - processing_start).count();

  const double roi_reduction_percentage =
    input_count > 0 ?
    100.0 *
    (1.0 -
    static_cast<double>(roi_count) /
    static_cast<double>(input_count)) :
    0.0;

  const double total_reduction_percentage =
    input_count > 0 ?
    100.0 *
    (1.0 -
    static_cast<double>(filtered_count) /
    static_cast<double>(input_count)) :
    0.0;

  RCLCPP_INFO(
    get_logger(),
    "Points: input=%zu, valid=%zu, ROI=%zu, voxel=%zu | "
    "ROI reduction=%.1f%%, total reduction=%.1f%% | "
    "processing time=%.2f ms",
    input_count,
    valid_count,
    roi_count,
    filtered_count,
    roi_reduction_percentage,
    total_reduction_percentage,
    processing_time_ms);
}

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  auto node =
    std::make_shared<PointCloudObjectDetector>();

  rclcpp::spin(node);

  rclcpp::shutdown();

  return 0;
}
