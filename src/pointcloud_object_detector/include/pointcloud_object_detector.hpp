
#ifndef POINTCLOUD_OBJECT_DETECTOR_HPP_
#define POINTCLOUD_OBJECT_DETECTOR_HPP_

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

class PointCloudObjectDetector : public rclcpp::Node
{
public:
  PointCloudObjectDetector();

private:
  void pointCloudCallback(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr message);

  std::string input_topic_;
  std::string roi_topic_;
  std::string filtered_topic_;

  double voxel_size_;

  double roi_x_min_;
  double roi_x_max_;
  double roi_y_min_;
  double roi_y_max_;
  double roi_z_min_;
  double roi_z_max_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr
    pointcloud_subscription_;

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
    roi_publisher_;

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
    filtered_publisher_;
};

#endif  // POINTCLOUD_OBJECT_DETECTOR_HPP_
