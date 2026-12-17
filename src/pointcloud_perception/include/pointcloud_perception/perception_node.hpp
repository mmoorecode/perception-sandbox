#pragma once
#include <memory>
#include <pointcloud_perception/types.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "pointcloud_perception/ransac.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

using PointCloud2 = sensor_msgs::msg::PointCloud2;

namespace pointcloud_perception {
class PerceptionNode : public rclcpp::Node {
 public:
  PerceptionNode();
  PointCloud2 to_point_cloud2(const PointCloud& point_cloud,
                              const std::string& frame_id,
                              const rclcpp::Time& stamp);
  PointCloud to_point_cloud(const PointCloud2& point_cloud);
  void process_cloud(const PointCloud2& msg);

 private:
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<PointCloud2>::SharedPtr filtered_cloud_pub_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  const sensor_msgs::msg::PointCloud2::SharedPtr msg;

  PointCloud scene_cloud_;
  PointCloud temp_cloud_;
  PointCloud tilted_cloud_;

  rclcpp::Publisher<PointCloud2>::SharedPtr obstacles_pub_;
  rclcpp::Publisher<PointCloud2>::SharedPtr ground_pub_;
  GroundSegmentation ground_segmentation_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};
}  // namespace pointcloud_perception