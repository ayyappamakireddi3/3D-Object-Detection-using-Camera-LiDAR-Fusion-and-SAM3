#include "sam3_lidar_fusion/sam3_lidar_fusion_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <vision_msgs/msg/object_hypothesis_with_pose.hpp>
#include <pcl/common/centroid.h>
#include <pcl/common/common.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl_conversions/pcl_conversions.h>
#include <opencv2/opencv.hpp>

namespace
{
using Cloud = pcl::PointCloud<pcl::PointXYZ>;

void finalizeCloud(Cloud & cloud)
{
  cloud.width = static_cast<uint32_t>(cloud.points.size());
  cloud.height = 1; // Mark the cloud as unorganized.
  cloud.is_dense = false;
}

struct CleaningStats
{
  bool used_outlier_filter = false;
  bool used_cluster = false;
  std::size_t filtered_point_count = 0;
  std::size_t cluster_count = 0;
  std::size_t largest_cluster_size = 0;
};

Cloud::Ptr cleanObjectCloud(const Cloud & raw_object_cloud, CleaningStats & stats)
{
  constexpr std::size_t MIN_POINTS_FOR_OUTLIER_FILTER = 20;
  constexpr int SOR_MEAN_K = 10;
  constexpr double SOR_STDDEV_MUL = 1.0;
  constexpr std::size_t MIN_POINTS_FOR_CLUSTERING = 10;
  constexpr double CLUSTER_TOLERANCE = 0.12;
  constexpr int MIN_CLUSTER_SIZE = 5;
  constexpr int MAX_CLUSTER_SIZE = 100000;

  Cloud::Ptr raw_cloud(new Cloud(raw_object_cloud));
  Cloud::Ptr filtered_cloud(new Cloud);
  const std::size_t raw_point_count = raw_cloud->points.size();
  if (raw_point_count >= MIN_POINTS_FOR_OUTLIER_FILTER) {
    pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
    sor.setInputCloud(raw_cloud); // Set the cloud for outlier removal.
    const int adaptive_mean_k =
      std::min<int>(SOR_MEAN_K, static_cast<int>(raw_point_count - 1));
    sor.setMeanK(std::max(adaptive_mean_k, 2));
    sor.setStddevMulThresh(SOR_STDDEV_MUL);
    sor.filter(*filtered_cloud); // Remove statistical outliers.
    stats.used_outlier_filter = !filtered_cloud->empty();
  }
  if (!stats.used_outlier_filter) {
    *filtered_cloud = *raw_cloud; // Keep raw points if filtering is unusable.
  }
  finalizeCloud(*filtered_cloud);
  stats.filtered_point_count = filtered_cloud->points.size();

  Cloud::Ptr final_object_cloud(new Cloud);
  if (stats.filtered_point_count >= MIN_POINTS_FOR_CLUSTERING) {
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
    tree->setInputCloud(filtered_cloud);
    std::vector<pcl::PointIndices> cluster_indices;
    pcl::EuclideanClusterExtraction<pcl::PointXYZ> cluster_extraction;
    cluster_extraction.setClusterTolerance(CLUSTER_TOLERANCE); // Set the maximum neighbor distance.
    cluster_extraction.setMinClusterSize(MIN_CLUSTER_SIZE);
    cluster_extraction.setMaxClusterSize(MAX_CLUSTER_SIZE);
    cluster_extraction.setSearchMethod(tree);
    cluster_extraction.setInputCloud(filtered_cloud);
    cluster_extraction.extract(cluster_indices); // Group nearby points into clusters.
    stats.cluster_count = cluster_indices.size();

    const pcl::PointIndices * largest_cluster = nullptr;
    for (const auto & cluster : cluster_indices) {
      if (cluster.indices.size() > stats.largest_cluster_size) {
        stats.largest_cluster_size = cluster.indices.size();
        largest_cluster = &cluster; // Select the largest cluster.
      }
    }
    if (largest_cluster != nullptr && !largest_cluster->indices.empty()) {
      final_object_cloud->points.reserve(largest_cluster->indices.size());
      for (const int point_index : largest_cluster->indices) {
        if (point_index < 0 ||
          static_cast<std::size_t>(point_index) >= filtered_cloud->points.size())
        {
          continue;
        }
        final_object_cloud->points.push_back(
          filtered_cloud->points[static_cast<std::size_t>(point_index)]);
      }
      stats.used_cluster = !final_object_cloud->empty();
    }
  }
  if (!stats.used_cluster) {
    *final_object_cloud = *filtered_cloud; // Keep filtered points if no cluster is usable.
    stats.largest_cluster_size = final_object_cloud->points.size();
  }
  finalizeCloud(*final_object_cloud);
  return final_object_cloud;
}
}  // namespace

Sam3LidarFusionNode::Sam3LidarFusionNode()
: Node("sam3_lidar_fusion_node")
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  rotation_vector_ = declare_parameter<std::vector<double>>(
    "rotation_vector", {1.2, -1.2, 1.2}, descriptor);
  translation_vector_ = declare_parameter<std::vector<double>>(
    "translation_vector", {0.0, 0.0, 0.0}, descriptor);
  for (const auto * values : {&rotation_vector_, &translation_vector_}) {
    if (values->size() != 3 || !std::all_of(
        values->begin(), values->end(), [](double v) {return std::isfinite(v);}))
    {
      throw std::invalid_argument(
        "rotation_vector and translation_vector must each contain three finite doubles");
    }
  }

  auto reliable_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
  mask_subscription_ = create_subscription<sobits_interfaces::msg::DetectMaskArray>(
    declare_parameter<std::string>("mask_topic", "/segmentation/object_masks"), reliable_qos,
    std::bind(&Sam3LidarFusionNode::maskCallback, this, std::placeholders::_1)); // Receive SAM3 masks.
  cloud_subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    declare_parameter<std::string>("roi_topic", "/lidar/roi_cloud"), reliable_qos,
    std::bind(&Sam3LidarFusionNode::cloudCallback, this, std::placeholders::_1)); // Receive the ROI cloud.
  camera_info_subscription_ = create_subscription<sensor_msgs::msg::CameraInfo>(
    declare_parameter<std::string>("camera_info_topic", "/camera/camera_info"), reliable_qos,
    std::bind(&Sam3LidarFusionNode::cameraInfoCallback, this, std::placeholders::_1)); // Receive camera calibration.
  object_cloud_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
    declare_parameter<std::string>("object_cloud_topic", "/fusion/object_cloud"), reliable_qos);
  detection_publisher_ = create_publisher<vision_msgs::msg::Detection3DArray>(
    declare_parameter<std::string>("detections_topic", "/fusion/detections_3d"), reliable_qos);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  RCLCPP_INFO(get_logger(), "SAM3 LiDAR Fusion node started.");
  RCLCPP_INFO(get_logger(), "Input LiDAR cloud: %s", cloud_subscription_->get_topic_name());
  RCLCPP_INFO(get_logger(), "Input SAM3 masks: %s", mask_subscription_->get_topic_name());
  RCLCPP_INFO(get_logger(),
    "Publishing combined object cloud: %s", object_cloud_publisher_->get_topic_name());
  RCLCPP_INFO(get_logger(), "Publishing 3D detections: %s", detection_publisher_->get_topic_name());
  RCLCPP_INFO(get_logger(), "Publishing object TF frames for cleaned detections.");
  RCLCPP_INFO(get_logger(), "SAM3 mask buffer size: %zu", MAX_MASK_BUFFER_SIZE);
}

double Sam3LidarFusionNode::stampToSeconds(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9; // Convert the timestamp to seconds.
}

void Sam3LidarFusionNode::maskCallback(
  const sobits_interfaces::msg::DetectMaskArray::SharedPtr msg)
{
  mask_buffer_.push_back(msg); // Store the incoming masks.
  while (mask_buffer_.size() > MAX_MASK_BUFFER_SIZE) {
    mask_buffer_.pop_front(); // Discard the oldest buffered masks.
  }
  const double mask_stamp = stampToSeconds(msg->header.stamp);
  RCLCPP_INFO(get_logger(), "SAM3 masks received: %zu mask(s) | stamp=%.3f | buffer=%zu",
    msg->masks.size(), mask_stamp, mask_buffer_.size());
}

void Sam3LidarFusionNode::cameraInfoCallback(
  const sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
  latest_camera_info_ = msg; // Store the latest camera calibration.
  if (!camera_info_logged_) {
    RCLCPP_INFO(get_logger(),
      "CameraInfo received: %ux%u, fx=%.3f fy=%.3f cx=%.3f cy=%.3f",
      msg->width, msg->height, msg->k[0], msg->k[4], msg->k[2], msg->k[5]);
    camera_info_logged_ = true;
  }
}

sobits_interfaces::msg::DetectMaskArray::SharedPtr Sam3LidarFusionNode::findClosestMask(
  const double cloud_stamp, double & selected_mask_stamp, double & smallest_time_difference)
{
  sobits_interfaces::msg::DetectMaskArray::SharedPtr selected_mask = nullptr;
  selected_mask_stamp = 0.0;
  smallest_time_difference = std::numeric_limits<double>::max();
  for (const auto & candidate : mask_buffer_) {
    if (!candidate) {
      continue;
    }
    const double candidate_stamp = stampToSeconds(candidate->header.stamp);
    const double difference = std::fabs(cloud_stamp - candidate_stamp); // Measure the timestamp gap.
    if (difference < smallest_time_difference) { // Keep the first mask when gaps tie.
      smallest_time_difference = difference;
      selected_mask = candidate; // Select the closest masks in time.
      selected_mask_stamp = candidate_stamp;
    }
  }
  return selected_mask;
}

void Sam3LidarFusionNode::cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  RCLCPP_INFO(get_logger(), "ROI LiDAR cloud received: width=%u height=%u frame=%s",
    msg->width, msg->height, msg->header.frame_id.c_str());
  if (!latest_camera_info_) {
    RCLCPP_WARN(get_logger(), "CameraInfo has not been received yet.");
    return;
  }
  if (mask_buffer_.empty()) {
    RCLCPP_WARN(get_logger(), "SAM3 mask buffer is empty.");
    return;
  }

  const double cloud_stamp = stampToSeconds(msg->header.stamp);
  double selected_mask_stamp = 0.0;
  double smallest_time_difference = 0.0;
  auto selected_mask = findClosestMask(
    cloud_stamp, selected_mask_stamp, smallest_time_difference); // Find masks nearest to this cloud.
  if (!selected_mask) {
    RCLCPP_WARN(get_logger(), "Could not select a SAM3 mask from the buffer.");
    return;
  }
  const double signed_delta = cloud_stamp - selected_mask_stamp;
  RCLCPP_INFO(get_logger(),
    "Synchronization: LiDAR=%.3f SAM3=%.3f delta=%+.3f s | abs=%.3f s | buffer=%zu",
    cloud_stamp, selected_mask_stamp, signed_delta,
    smallest_time_difference, mask_buffer_.size());
  if (smallest_time_difference > WARNING_TIME_DIFFERENCE_SECONDS) {
    RCLCPP_WARN(get_logger(),
      "Closest SAM3 mask is %.3f s from LiDAR cloud. Fusion will continue for diagnostics.",
      smallest_time_difference);
  }
  if (selected_mask->masks.empty()) {
    RCLCPP_WARN(get_logger(), "Selected SAM3 message contains 0 masks.");
    publishEmptyCloud(msg->header);
    return;
  }

  const int image_width = static_cast<int>(latest_camera_info_->width);
  const int image_height = static_cast<int>(latest_camera_info_->height);
  if (image_width <= 0 || image_height <= 0) {
    RCLCPP_ERROR(get_logger(), "Invalid camera image dimensions.");
    return;
  }

  const std::size_t mask_count = selected_mask->masks.size();
  std::vector<cv::Mat> instance_masks;
  std::vector<std::string> instance_ids;
  instance_masks.reserve(mask_count);
  instance_ids.reserve(mask_count);
  for (std::size_t mask_index = 0; mask_index < mask_count; ++mask_index) {
    const auto & mask = selected_mask->masks[mask_index];
    cv::Mat binary_mask = cv::Mat::zeros(image_height, image_width, CV_8UC1); // Create an empty image mask.
    const std::size_t pixel_count = std::min(mask.pixel_x.size(), mask.pixel_y.size());
    std::size_t valid_pixel_count = 0;
    for (std::size_t pixel_index = 0; pixel_index < pixel_count; ++pixel_index) {
      const int x = mask.pixel_x[pixel_index];
      const int y = mask.pixel_y[pixel_index];
      if (x >= 0 && x < image_width && y >= 0 && y < image_height) {
        binary_mask.at<uint8_t>(y, x) = 255; // Mark an object pixel.
        ++valid_pixel_count;
      }
    }
    instance_masks.push_back(std::move(binary_mask));
    std::string instance_id = mask.instance_id;
    if (instance_id.empty()) {
      instance_id = "object_" + std::to_string(mask_index); // Create a fallback object ID.
    }
    instance_ids.push_back(instance_id);
    RCLCPP_INFO(get_logger(), "SAM3 instance[%zu]: id='%s' pixels=%zu valid_pixels=%zu",
      mask_index, instance_id.c_str(), pixel_count, valid_pixel_count);
  }

  Cloud input_cloud;
  pcl::fromROSMsg(*msg, input_cloud); // Convert the ROI cloud to PCL.
  if (input_cloud.empty()) {
    RCLCPP_WARN(get_logger(), "ROI LiDAR cloud is empty.");
    publishEmptyCloud(msg->header);
    return;
  }

  cv::Mat camera_matrix = cv::Mat::zeros(3, 3, CV_64F);
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      camera_matrix.at<double>(row, col) = latest_camera_info_->k[3 * row + col]; // Copy the camera intrinsics.
    }
  }
  cv::Mat distortion_coefficients = cv::Mat::zeros(1, 5, CV_64F);
  const std::size_t distortion_count = std::min<std::size_t>(latest_camera_info_->d.size(), 5);
  for (std::size_t i = 0; i < distortion_count; ++i) {
    distortion_coefficients.at<double>(0, static_cast<int>(i)) = latest_camera_info_->d[i]; // Copy lens distortion values.
  }
  const cv::Mat rotation_vector(rotation_vector_);
  const cv::Mat translation_vector(translation_vector_);

  std::vector<cv::Point3f> points_3d;
  std::vector<std::size_t> original_indices;
  points_3d.reserve(input_cloud.points.size());
  original_indices.reserve(input_cloud.points.size());
  std::size_t finite_count = 0;
  std::size_t forward_count = 0;
  for (std::size_t i = 0; i < input_cloud.points.size(); ++i) {
    const auto & point = input_cloud.points[i];
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }
    ++finite_count;
    if (point.x <= 0.0f) { // Skip points outside the forward region.
      continue;
    }
    ++forward_count;
    points_3d.emplace_back(point.x, point.y, point.z);
    original_indices.push_back(i); // Keep the original point index.
  }
  if (points_3d.empty()) {
    RCLCPP_WARN(get_logger(), "No valid forward LiDAR points available.");
    publishEmptyCloud(msg->header);
    return;
  }

  std::vector<cv::Point2f> projected_points;
  try {
    cv::projectPoints(points_3d, rotation_vector, translation_vector,
      camera_matrix, distortion_coefficients, projected_points); // Project LiDAR points into the image.
  } catch (const cv::Exception & exception) {
    RCLCPP_ERROR(get_logger(), "OpenCV projectPoints failed: %s", exception.what());
    return;
  }

  std::vector<Cloud> object_clouds(mask_count);
  std::size_t inside_image_count = 0;
  std::size_t raw_combined_count = 0;
  for (std::size_t projection_index = 0;
    projection_index < projected_points.size(); ++projection_index)
  {
    const cv::Point2f & projected = projected_points[projection_index];
    if (!std::isfinite(projected.x) || !std::isfinite(projected.y)) {
      continue;
    }
    const int u = cvRound(projected.x); // Get the pixel column.
    const int v = cvRound(projected.y); // Get the pixel row.
    if (u < 0 || u >= image_width || v < 0 || v >= image_height) {
      continue;
    }
    ++inside_image_count;
    const pcl::PointXYZ & lidar_point = input_cloud.points[original_indices[projection_index]];
    bool matched = false;
    for (std::size_t mask_index = 0; mask_index < mask_count; ++mask_index) {
      if (instance_masks[mask_index].at<uint8_t>(v, u) == 0) {
        continue;
      }
      object_clouds[mask_index].points.push_back(lidar_point); // Add the point to this object.
      matched = true;
    }
    if (matched) {
      ++raw_combined_count; // Count each matched point once.
    }
  }
  for (auto & cloud : object_clouds) {
    finalizeCloud(cloud);
  }

  RCLCPP_INFO(get_logger(), "==================================================");
  RCLCPP_INFO(get_logger(), "Processing 3D objects and generating ROS outputs.");
  std::vector<std::string> object_summary(mask_count);
  for (std::size_t i = 0; i < mask_count; ++i) {
    object_summary[i] =
      instance_ids[i] + " : 3D distance unavailable";
  }

  Cloud combined_clean_object_cloud;
  vision_msgs::msg::Detection3DArray detections_msg;
  detections_msg.header = msg->header;
  for (std::size_t mask_index = 0; mask_index < mask_count; ++mask_index) {
    const auto & raw_object_cloud = object_clouds[mask_index];
    const std::size_t raw_point_count = raw_object_cloud.points.size();
    if (raw_point_count == 0) {
      RCLCPP_WARN(get_logger(),
        "Object '%s': raw_points=0 -> no 3D position available", instance_ids[mask_index].c_str());
      continue;
    }

    CleaningStats stats;
    const auto final_object_cloud = cleanObjectCloud(raw_object_cloud, stats); // Clean the object cloud.
    const std::size_t final_point_count = final_object_cloud->points.size();
    if (final_point_count == 0) {
      RCLCPP_WARN(get_logger(),
        "Object '%s': no points remain after cleaning.", instance_ids[mask_index].c_str());
      continue;
    }
    Eigen::Vector4f centroid = Eigen::Vector4f::Zero();
    pcl::compute3DCentroid(*final_object_cloud, centroid); // Calculate the object centroid.
    const double centroid_x = static_cast<double>(centroid[0]);
    const double centroid_y = static_cast<double>(centroid[1]);
    const double centroid_z = static_cast<double>(centroid[2]);
    pcl::PointXYZ min_point;
    pcl::PointXYZ max_point;
    pcl::getMinMax3D(*final_object_cloud, min_point, max_point); // Find the bounding-box limits.
    const double bbox_size_x = static_cast<double>(max_point.x - min_point.x);
    const double bbox_size_y = static_cast<double>(max_point.y - min_point.y);
    const double bbox_size_z = static_cast<double>(max_point.z - min_point.z);
    const double distance_3d = std::sqrt(
      centroid_x * centroid_x + centroid_y * centroid_y + centroid_z * centroid_z); // Calculate distance from the cloud origin.
    std::ostringstream distance_text;
    distance_text << std::fixed << std::setprecision(3) << distance_3d;
    object_summary[mask_index] = instance_ids[mask_index] +
      " : distance=" + distance_text.str() +
      " m (LiDAR origin to cleaned centroid)";

    const double horizontal_distance = std::sqrt(centroid_x * centroid_x + centroid_y * centroid_y);
    const double bearing_radians = std::atan2(centroid_y, centroid_x); // Calculate the horizontal bearing.
    constexpr double PI = 3.14159265358979323846;
    const double bearing_degrees = bearing_radians * 180.0 / PI;

    RCLCPP_INFO(get_logger(), "Object '%s':", instance_ids[mask_index].c_str());
    RCLCPP_INFO(get_logger(), "  cleaning: raw=%zu -> filtered=%zu -> final=%zu",
      raw_point_count, stats.filtered_point_count, final_point_count);
    RCLCPP_INFO(get_logger(),
      "  outlier_filter=%s | clusters=%zu | cluster_selected=%s | selected_cluster_points=%zu",
      stats.used_outlier_filter ? "yes" : "fallback/not-used", stats.cluster_count,
      stats.used_cluster ? "yes" : "fallback", stats.largest_cluster_size);
    RCLCPP_INFO(get_logger(), "  centroid [LiDAR frame]: X=%.3f m Y=%.3f m Z=%.3f m",
      centroid_x, centroid_y, centroid_z);
    RCLCPP_INFO(get_logger(),
      "  distance_3D=%.3f m horizontal_distance=%.3f m bearing=%.2f deg",
      distance_3d, horizontal_distance, bearing_degrees);
    RCLCPP_INFO(get_logger(), "  bbox min: X=%.3f Y=%.3f Z=%.3f m",
      static_cast<double>(min_point.x), static_cast<double>(min_point.y),
      static_cast<double>(min_point.z));
    RCLCPP_INFO(get_logger(), "  bbox max: X=%.3f Y=%.3f Z=%.3f m",
      static_cast<double>(max_point.x), static_cast<double>(max_point.y),
      static_cast<double>(max_point.z));
    RCLCPP_INFO(get_logger(), "  bbox size: X=%.3f m Y=%.3f m Z=%.3f m",
      bbox_size_x, bbox_size_y, bbox_size_z);

    combined_clean_object_cloud.points.insert(combined_clean_object_cloud.points.end(),
      final_object_cloud->points.begin(), final_object_cloud->points.end()); // Append points, including overlaps.
    vision_msgs::msg::Detection3D detection;
    detection.header = msg->header;
    detection.id = instance_ids[mask_index];
    vision_msgs::msg::ObjectHypothesisWithPose hypothesis;
    hypothesis.hypothesis.class_id = instance_ids[mask_index];
    hypothesis.hypothesis.score = 1.0; // Assign the fixed detection score.
    hypothesis.pose.pose.position.x = centroid_x;
    hypothesis.pose.pose.position.y = centroid_y;
    hypothesis.pose.pose.position.z = centroid_z;
    hypothesis.pose.pose.orientation.x = 0.0;
    hypothesis.pose.pose.orientation.y = 0.0;
    hypothesis.pose.pose.orientation.z = 0.0;
    hypothesis.pose.pose.orientation.w = 1.0;
    detection.results.push_back(hypothesis);
    detection.bbox.center.position.x = // Use the bounding-box midpoint.
      0.5 * (static_cast<double>(min_point.x) + static_cast<double>(max_point.x));
    detection.bbox.center.position.y =
      0.5 * (static_cast<double>(min_point.y) + static_cast<double>(max_point.y));
    detection.bbox.center.position.z =
      0.5 * (static_cast<double>(min_point.z) + static_cast<double>(max_point.z));
    detection.bbox.center.orientation.x = 0.0;
    detection.bbox.center.orientation.y = 0.0;
    detection.bbox.center.orientation.z = 0.0;
    detection.bbox.center.orientation.w = 1.0;
    detection.bbox.size.x = bbox_size_x;
    detection.bbox.size.y = bbox_size_y;
    detection.bbox.size.z = bbox_size_z;
    detections_msg.detections.push_back(detection); // Store the 3D detection.

    geometry_msgs::msg::TransformStamped object_transform;
    object_transform.header = msg->header;
    std::string tf_child_frame = "sam3_" + instance_ids[mask_index];
    for (char & character : tf_child_frame) {
      const bool valid_character =
        (character >= 'a' && character <= 'z') ||
        (character >= 'A' && character <= 'Z') ||
        (character >= '0' && character <= '9') || character == '_';
      if (!valid_character) {
        character = '_'; // Replace unsupported frame-name characters.
      }
    }
    object_transform.child_frame_id = tf_child_frame;
    object_transform.transform.translation.x = centroid_x;
    object_transform.transform.translation.y = centroid_y;
    object_transform.transform.translation.z = centroid_z;
    object_transform.transform.rotation.x = 0.0;
    object_transform.transform.rotation.y = 0.0;
    object_transform.transform.rotation.z = 0.0;
    object_transform.transform.rotation.w = 1.0;
    tf_broadcaster_->sendTransform(object_transform); // Publish the object centroid as TF.
    RCLCPP_INFO(get_logger(), "  ROS output: Detection3D id='%s' TF='%s'",
      instance_ids[mask_index].c_str(), tf_child_frame.c_str());
  }
  finalizeCloud(combined_clean_object_cloud);
  RCLCPP_INFO(get_logger(), "==================================================");

  const std::size_t total_count = input_cloud.points.size();
  const std::size_t clean_combined_count = combined_clean_object_cloud.points.size();
  const double projection_coverage = forward_count > 0 ?
    100.0 * static_cast<double>(inside_image_count) / static_cast<double>(forward_count) : 0.0;
  const double mask_match_percentage = inside_image_count > 0 ?
    100.0 * static_cast<double>(raw_combined_count) / static_cast<double>(inside_image_count) : 0.0;
  RCLCPP_INFO(get_logger(),
    "Fusion result: total=%zu finite=%zu forward=%zu "
    "inside_image=%zu raw_object_points=%zu clean_object_points=%zu",
    total_count, finite_count, forward_count,
    inside_image_count, raw_combined_count, clean_combined_count);
  RCLCPP_INFO(get_logger(),
    "Projection coverage: %.2f%% | SAM3 matched: %.2f%% of projected LiDAR points",
    projection_coverage, mask_match_percentage);

  sensor_msgs::msg::PointCloud2 output_msg;
  pcl::toROSMsg(combined_clean_object_cloud, output_msg); // Convert object points to a ROS cloud.
  output_msg.header = msg->header; // Keep the cloud frame and timestamp.
  object_cloud_publisher_->publish(output_msg); // Publish the object cloud.
  RCLCPP_INFO(get_logger(),
    "Published %zu CLEAN combined object point(s) -> /fusion/object_cloud",
    clean_combined_count);
  detection_publisher_->publish(detections_msg); // Publish the 3D detections.
  RCLCPP_INFO(get_logger(),
    "Published %zu Detection3D object(s) -> /fusion/detections_3d",
    detections_msg.detections.size());

  RCLCPP_INFO(get_logger(), "Identified objects:");
  for (const auto & object : object_summary) {
    RCLCPP_INFO(get_logger(), "  %s", object.c_str());
  }
}

void Sam3LidarFusionNode::publishEmptyCloud(const std_msgs::msg::Header & header)
{
  Cloud empty_cloud;
  finalizeCloud(empty_cloud);
  sensor_msgs::msg::PointCloud2 output_msg;
  pcl::toROSMsg(empty_cloud, output_msg);
  output_msg.header = header;
  object_cloud_publisher_->publish(output_msg); // Publish the object cloud.
  vision_msgs::msg::Detection3DArray empty_detections;
  empty_detections.header = header;
  detection_publisher_->publish(empty_detections); // Publish an empty detection list.
  RCLCPP_INFO(get_logger(), "Published empty object cloud.");
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Sam3LidarFusionNode>();
  rclcpp::spin(node); // Process incoming messages.
  rclcpp::shutdown();
  return 0;
}
