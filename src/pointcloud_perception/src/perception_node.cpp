#include "pointcloud_perception/perception_node.hpp"

#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <string>
#include <vector>

#include "pointcloud_perception/ransac.hpp"
#include "pointcloud_perception/types.hpp"

using namespace std::chrono_literals;

namespace pointcloud_perception {

PerceptionNode::PerceptionNode() : Node("perception_node") {
  cloud_pub_ = this->create_publisher<PointCloud2>("/points/raw", 10);
  filtered_cloud_pub_ =
      this->create_publisher<PointCloud2>("/points/filtered", 10);

  // Ransac publishers
  obstacles_pub_ = this->create_publisher<PointCloud2>("/points/obstacles", 10);
  ground_pub_ = this->create_publisher<PointCloud2>("/points/ground", 10);

  // Defining some obstacles
  std::vector<ObstacleBox> boxes;
  ObstacleBox box1;
  box1.max_bound = Point3f(1, 2, 3);
  box1.min_bound = Point3f(0, 1, 0);
  boxes.push_back(box1);
  ObstacleBox box2;
  box2.max_bound = Point3f(5, 4, 2);
  box2.min_bound = Point3f(2, 3, 0);
  boxes.push_back(box2);
  ObstacleBox box3;
  box3.max_bound = Point3f(5, 3, 5);
  box3.min_bound = Point3f(-2, -4, 0);
  boxes.push_back(box3);

  temp_cloud_ = generate_scene(200000, boxes, 1000);

  RCLCPP_INFO(this->get_logger(), "Generated scene with %zu points",
              temp_cloud_.size());

  auto start = std::chrono::steady_clock::now();
  PointCloud cropped_cloud =
      crop_to_region_of_interest_box(temp_cloud_, Point3f(0, 0, 0), 9, 9, 9);

  RCLCPP_INFO(this->get_logger(), "Cropped scene to %zu points",
              cropped_cloud.size());

  scene_cloud_ = voxel_downsample_point_cloud(cropped_cloud, 0.02);
  auto end = std::chrono::steady_clock::now();

  RCLCPP_INFO(this->get_logger(), "Downsampled scene to %zu points",
              scene_cloud_.size());

  double millis =
      std::chrono::duration<double, std::milli>(end - start).count();
  float reduction_ratio = 0.0f;
  if (temp_cloud_.size() != 0) {
    reduction_ratio =
        static_cast<float>(temp_cloud_.size() - scene_cloud_.size()) /
        static_cast<float>(temp_cloud_.size());
  }
  RCLCPP_INFO(
      this->get_logger(),
      "Reduced initial point cloud from %zu points to %zu points (reduction "
      "ratio %.2f%%) \nTime taken to crop and downsample points: %.2f millis",
      temp_cloud_.size(), scene_cloud_.size(), reduction_ratio * 100.0f,
      millis);

  RansacConfig config;
  ground_segmentation_ = calculate_ransac(scene_cloud_, config);

  // Publish at 10Hz
  timer_ = this->create_wall_timer(100ms, [this] {
    PointCloud2 point_cloud2 = to_point_cloud2(temp_cloud_);
    PointCloud2 filtered_point_cloud2 = to_point_cloud2(scene_cloud_);
    cloud_pub_->publish(point_cloud2);
    filtered_cloud_pub_->publish(filtered_point_cloud2);

    PointCloud2 obstacles_point_cloud =
        to_point_cloud2(ground_segmentation_.obstacles);
    PointCloud2 ground_point_cloud =
        to_point_cloud2(ground_segmentation_.ground);
    obstacles_pub_->publish(obstacles_point_cloud);
    ground_pub_->publish(ground_point_cloud);
  });
}

PointCloud2 PerceptionNode::to_point_cloud2(const PointCloud& point_cloud) {
  // PointCloud2 stores points as PointFields, which can contain
  // color data as well as coordinate data
  PointCloud2 point_cloud2;
  point_cloud2.header.frame_id = "base_link";
  point_cloud2.header.stamp = this->now();

  sensor_msgs::PointCloud2Modifier modifier(point_cloud2);
  modifier.setPointCloud2FieldsByString(
      1, "xyz");  // "1" = passing 1 group string ("xyz")

  modifier.resize(point_cloud.size());

  sensor_msgs::PointCloud2Iterator<float> iter_x(point_cloud2, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(point_cloud2, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(point_cloud2, "z");

  for (Point3f point : point_cloud) {
    *iter_x = point.x();
    *iter_y = point.y();
    *iter_z = point.z();
    ++iter_x;
    ++iter_y;
    ++iter_z;
  }

  return point_cloud2;
}

PointCloud PerceptionNode::to_point_cloud(const PointCloud2& point_cloud2) {
  RCLCPP_INFO(this->get_logger(),
              "Still need to implement point cloud conversion: %zu points",
              point_cloud2.data.size());
  PointCloud point_cloud;
  return point_cloud;
}
}  // namespace pointcloud_perception