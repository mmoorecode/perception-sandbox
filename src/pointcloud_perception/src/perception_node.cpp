#include "pointcloud_perception/perception_node.hpp"

#include <Eigen/src/Geometry/Transform.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <string>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "pointcloud_perception/ransac.hpp"
#include "pointcloud_perception/types.hpp"

using namespace std::chrono_literals;

namespace pointcloud_perception {

/*
Demo code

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
    PointCloud2 point_cloud2 = to_point_cloud2(temp_cloud_, "base_link",
this->now()); PointCloud2 filtered_point_cloud2 = to_point_cloud2(scene_cloud_,
"base_link", this->now()); cloud_pub_->publish(point_cloud2);
    filtered_cloud_pub_->publish(filtered_point_cloud2);

    PointCloud2 obstacles_point_cloud =
        to_point_cloud2(ground_segmentation_.obstacles, "base_link",
this->now()); PointCloud2 ground_point_cloud =
        to_point_cloud2(ground_segmentation_.ground, "base_link", this->now());
    obstacles_pub_->publish(obstacles_point_cloud);
    ground_pub_->publish(ground_point_cloud);
  });
*/

PerceptionNode::PerceptionNode() : Node("perception_node") {
  // Decide whether or not to use synthetic data
  const bool use_synthetic =
      this->declare_parameter<bool>("use_synthetic", true);

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

  // General Publisher
  filtered_cloud_pub_ =
      this->create_publisher<PointCloud2>("/points/filtered", 10);

  // Ransac publishers
  obstacles_pub_ = this->create_publisher<PointCloud2>("/points/obstacles", 10);
  ground_pub_ = this->create_publisher<PointCloud2>("/points/ground", 10);

  if (use_synthetic) {
    cloud_pub_ = this->create_publisher<PointCloud2>("/points/raw", 10);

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

    temp_cloud_ = generate_scene(200000, boxes);
    scene_cloud_ = temp_cloud_;

    // Creating a transform to simulate the sensor viewport tilt
    Eigen::Isometry3f identity = Eigen::Isometry3f::Identity();
    // Translate 0.5m up
    identity.translate(Eigen::Vector3f(0.0f, 0.0f, 0.5f));
    // Pitch 15deg down about Y
    identity.rotate(Eigen::AngleAxis<float>(float(15 * M_PI / 180),
                                            Eigen::Vector3f::UnitY()));
    // Invert
    Eigen::Isometry3f inverse = identity.inverse();

    tilted_cloud_ = transform_point_cloud(scene_cloud_, inverse);

    // Publish at 10Hz
    timer_ = this->create_wall_timer(100ms, [this] {
      PointCloud2 tilted_cloud2 =
          to_point_cloud2(tilted_cloud_, "sensor_link", this->now());
      cloud_pub_->publish(tilted_cloud2);
      process_cloud(tilted_cloud2);
    });
  } else {
    cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/points/raw", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
          this->process_cloud(*msg);
        });
  }
}

PointCloud2 PerceptionNode::to_point_cloud2(const PointCloud& point_cloud,
                                            const std::string& frame_id,
                                            const rclcpp::Time& stamp) {
  // PointCloud2 stores points as PointFields, which can contain
  // color data as well as coordinate data
  PointCloud2 point_cloud2;
  point_cloud2.header.frame_id = frame_id;
  point_cloud2.header.stamp = stamp;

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
  PointCloud point_cloud;
  sensor_msgs::PointCloud2ConstIterator<float> iter_x(point_cloud2, "x");
  sensor_msgs::PointCloud2ConstIterator<float> iter_y(point_cloud2, "y");
  sensor_msgs::PointCloud2ConstIterator<float> iter_z(point_cloud2, "z");

  point_cloud.reserve(point_cloud2.width * point_cloud2.height);
  while (iter_x != iter_x.end()) {
    if (std::isfinite(*iter_x) && std::isfinite(*iter_y) &&
        std::isfinite(*iter_z)) {
      Point3f pt(*iter_x, *iter_y, *iter_z);
      point_cloud.push_back(pt);
    }
    ++iter_x;
    ++iter_y;
    ++iter_z;
  }

  return point_cloud;
}

void PerceptionNode::process_cloud(const PointCloud2& msg) {
  PointCloud cloud = to_point_cloud(msg);

  if (msg.header.frame_id != "base_link") {
    try {
      geometry_msgs::msg::TransformStamped transform =
          tf_buffer_->lookupTransform("base_link", msg.header.frame_id,
                                      msg.header.stamp,
                                      tf2::durationFromSec(0.1));

      Eigen::Isometry3f iso = tf2::transformToEigen(transform).cast<float>();

      cloud = transform_point_cloud(cloud, iso);
    } catch (const tf2::TransformException& ex) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                           "TF lookup failed: %s", ex.what());
      return;
    }
  }

  PointCloud cropped_cloud =
      crop_to_region_of_interest_box(cloud, Point3f(0, 0, 0), 9, 9, 9);

  PointCloud filtered_cloud = voxel_downsample_point_cloud(cropped_cloud, 0.02);

  RansacConfig config;
  ground_segmentation_ = calculate_ransac(filtered_cloud, config);

  PointCloud2 filtered =
      to_point_cloud2(filtered_cloud, "base_link", msg.header.stamp);
  PointCloud2 ground = to_point_cloud2(ground_segmentation_.ground, "base_link",
                                       msg.header.stamp);
  PointCloud2 obstacles = to_point_cloud2(ground_segmentation_.obstacles,
                                          "base_link", msg.header.stamp);

  filtered_cloud_pub_->publish(filtered);
  ground_pub_->publish(ground);
  obstacles_pub_->publish(obstacles);
}
}  // namespace pointcloud_perception