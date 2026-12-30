# 3D Object Detection and Localization Using Camera–LiDAR Fusion and SAM3

![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E)
![Recommended Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04_recommended-E95420)
![C++](https://img.shields.io/badge/Language-C%2B%2B-00599C)
![OpenCV](https://img.shields.io/badge/Projection-OpenCV-5263CE)
![PCL](https://img.shields.io/badge/Point_clouds-PCL-287847)

I built this to answer a simple question about the chairs in the image below. How far away is each one? SAM3 gives each chair its own mask. I project the LiDAR points into the image, then use the points inside each mask to estimate the chair's position and a 3D bounding box in the LiDAR frame.

**Author** Ayyappa Makireddi ([@ayyappamakireddi3](https://github.com/ayyappamakireddi3))

## Experimental results

![Separate masks on office chairs at left and selected LiDAR returns at right](docs/images/chairs.png)

On the left, SAM3 labels four chairs, including one partly outside the image. On the right, the white points show the LiDAR returns selected by the masks.

| Door | Wall | Floor |
| --- | --- | --- |
| ![Door mask](docs/images/door-mask.png) | ![Wall mask](docs/images/wall-mask.png) | ![Floor mask](docs/images/floor-mask.png) |
| ![Door returns](docs/images/door-cloud.png) | ![Wall returns](docs/images/wall-cloud.png) | ![Floor returns](docs/images/floor-cloud.png) |

The top row shows camera masks and the bottom row shows selected LiDAR points. These screenshots show which points the masks picked up. Without synchronized timestamps or reference distances, they cannot tell us the position error.

## How it works

```mermaid
flowchart LR
  Camera --> SAM["Modified ROS 2 SAM3"]
  SAM -->|Instance masks| Match
  LiDAR --> ROI["Crop to region of interest"]
  ROI --> Project
  Calibration["CameraInfo + extrinsics"] --> Project
  Project -->|Pixels and point indices| Match
  Match --> Clean["Remove outliers and select cluster"]
  Clean --> Cloud["Object cloud"]
  Clean --> Detections["3D detections"]
```

## Build and launch

Start with a ROS 2 Jazzy development environment with colcon, rosdep, OpenCV and PCL. A modified ROS 2 SAM3 node and the matching `sobits_interfaces` package are external dependencies. Source the workspace providing `sobits_interfaces` before building. The segmentation node must publish `sobits_interfaces/msg/DetectMaskArray`.

From the repository root, run

```bash
source /opt/ros/jazzy/setup.bash
ros2 interface show sobits_interfaces/msg/DetectMaskArray
rosdep install --from-paths src --ignore-src --skip-keys sobits_interfaces -r -y
colcon build --symlink-install
source install/setup.bash
```

Start the sensor drivers and segmentation node separately. The following launch file starts both the ROI filter and fusion node. Set the topic arguments to match your publishers.

```bash
ros2 launch sam3_lidar_fusion sam3_lidar_fusion.launch.xml \
  input_topic:=/lidar/points \
  camera_info_topic:=/camera/camera_info \
  mask_topic:=/segmentation/object_masks
```

For standalone filtering with an additional voxel-filtered output, run the following separately. Running both launches with default topics creates duplicate ROI publishers.

```bash
ros2 launch pointcloud_object_detector pointcloud_object_detector.launch.xml
```

## Topics and verification

| Launch argument | Default topic | Purpose |
| --- | --- | --- |
| `input_topic` | `/lidar/points` | Raw point cloud |
| `roi_topic` | `/lidar/roi_cloud` | Cropped cloud shared by filter and fusion |
| `filtered_topic` | `/lidar/filtered_cloud` | Standalone voxel filter output |
| `camera_info_topic` | `/camera/camera_info` | Camera model for the mask image |
| `mask_topic` | `/segmentation/object_masks` | Instance masks |
| `object_cloud_topic` | `/fusion/object_cloud` | Combined retained points |
| `detections_topic` | `/fusion/detections_3d` | Detection3DArray with poses and boxes |

In another terminal with the workspace sourced, inspect the outputs.

```bash
ros2 topic hz /fusion/object_cloud
ros2 topic echo /fusion/detections_3d --once
rviz2
```

In RViz, set Fixed Frame to the input cloud frame. Add PointCloud2 displays for the ROI and object clouds, using different colors. If detections are empty, check the mask timestamps, image dimensions and calibration. If no messages arrive, inspect publisher QoS with `ros2 topic info -v`. The fusion subscriptions request reliable delivery.

## Calibration and tuning

Copy [extrinsics.yaml](src/sam3_lidar_fusion/config/extrinsics.yaml) and set the transform from the cloud frame to the camera optical frame. The original defaults are a Rodrigues rotation vector of `[1.2, -1.2, 1.2]` radians and translation of `[0.0, 0.0, 0.0]` metres. Use your own sensor calibration for a different mounting arrangement.

```bash
ros2 launch sam3_lidar_fusion sam3_lidar_fusion.launch.xml \
  extrinsics_file:="$HOME/extrinsics.yaml"
```

Restart the node after changing the file. The camera matrix and distortion coefficients come from CameraInfo. Adjust `roi_x_min`, `roi_x_max` and the corresponding Y and Z arguments at launch. Projection assumes positive X points forward in the cloud frame.

## From pixels to 3D

1. **Transform.** For a cloud point $p$, compute $p_c = R p + t$, where $R$ comes from the Rodrigues vector.
2. **Project.** Divide camera-frame X and Y by depth Z. OpenCV applies lens distortion and the camera intrinsics to obtain pixel coordinates.
3. **Associate.** Round the pixel coordinates and test each instance mask. Retain the original cloud-frame point for a matching foreground pixel.
4. **Clean.** With at least 20 points, statistical outlier removal uses 10 neighbours and a one-standard-deviation threshold. With at least 10 filtered points, Euclidean clustering uses a 0.12 m tolerance and accepts clusters of 5 to 100,000 points. The node keeps the largest valid cluster. If none qualifies, the filtered points remain. These thresholds are [C++ constants](src/sam3_lidar_fusion/src/sam3_lidar_fusion_node.cpp).
5. **Localize.** The centroid is the mean of retained points. For per-axis extrema $a$ and $b$, the box center is $(a+b)/2$ and its dimensions are $b-a$. Uneven sampling can shift the centroid away from the box center.

## Limitations

The closest buffered mask can still be stale for moving objects. Calibration error and occlusion can place background returns inside a mask, and the largest cluster can belong to the background. Sparse returns may underestimate object size. Measure latency on the target hardware before relying on live results. Future improvements include stricter timestamp matching and tracking across frames.
