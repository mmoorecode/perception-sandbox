#pragma once
#include <pointcloud_perception/types.hpp>
#include <rclcpp/rclcpp.hpp>

#include "pointcloud_perception/ransac.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

using PointCloud2 = sensor_msgs::msg::PointCloud2;

namespace pointcloud_perception {
class PerceptionNode : public rclcpp::Node {
 public:
  PerceptionNode();
  PointCloud2 to_point_cloud2(const PointCloud& point_cloud);
  PointCloud to_point_cloud(const PointCloud2& point_cloud);

 private:
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<PointCloud2>::SharedPtr filtered_cloud_pub_;
  PointCloud scene_cloud_;
  PointCloud temp_cloud_;
  
  rclcpp::Publisher<PointCloud2>::SharedPtr obstacles_pub_;
  rclcpp::Publisher<PointCloud2>::SharedPtr ground_pub_;
  GroundSegmentation ground_segmentation_;
};
}  // namespace pointcloud_perception