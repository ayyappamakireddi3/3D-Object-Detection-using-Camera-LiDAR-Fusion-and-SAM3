#ifndef SAM3_LIDAR_FUSION__SAM3_LIDAR_FUSION_NODE_HPP_
#define SAM3_LIDAR_FUSION__SAM3_LIDAR_FUSION_NODE_HPP_

#include <cstddef>
#include <deque>
#include <memory>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/header.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>
#include <sobits_interfaces/msg/detect_mask_array.hpp>
#include <tf2_ros/transform_broadcaster.h>

class Sam3LidarFusionNode : public rclcpp::Node
{
public:
  Sam3LidarFusionNode();

private:
  std::vector<double> rotation_vector_;
  std::vector<double> translation_vector_;

  static constexpr std::size_t MAX_MASK_BUFFER_SIZE = 100;
  static constexpr double WARNING_TIME_DIFFERENCE_SECONDS = 5.0;

  static double stampToSeconds(const builtin_interfaces::msg::Time & stamp);
  void maskCallback(const sobits_interfaces::msg::DetectMaskArray::SharedPtr msg);
  void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg);
  sobits_interfaces::msg::DetectMaskArray::SharedPtr findClosestMask(
    double cloud_stamp, double & selected_mask_stamp, double & smallest_time_difference);
  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void publishEmptyCloud(const std_msgs::msg::Header & header);

  rclcpp::Subscription<sobits_interfaces::msg::DetectMaskArray>::SharedPtr mask_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_subscription_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr object_cloud_publisher_;
  rclcpp::Publisher<vision_msgs::msg::Detection3DArray>::SharedPtr detection_publisher_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  std::deque<sobits_interfaces::msg::DetectMaskArray::SharedPtr> mask_buffer_;
  sensor_msgs::msg::CameraInfo::SharedPtr latest_camera_info_;
  bool camera_info_logged_ = false;
};
#endif  // SAM3_LIDAR_FUSION__SAM3_LIDAR_FUSION_NODE_HPP_
