#pragma once
#include <pointcloud_perception/types.hpp>
#include "sensor_msgs/msg/point_cloud2.hpp"
#include <rclcpp/rclcpp.hpp>

using PointCloud2 = sensor_msgs::msg::PointCloud2;

namespace pointcloud_perception
{
    class PerceptionNode : public rclcpp::Node
    {
        public:
            PerceptionNode();
            PointCloud2 to_point_cloud2(PointCloud point_cloud);
            PointCloud to_point_cloud(PointCloud2 point_cloud);
        private:
            rclcpp::TimerBase::SharedPtr timer_;
            rclcpp::Publisher<PointCloud2>::SharedPtr cloud_pub_;
            rclcpp::Publisher<PointCloud2>::SharedPtr filtered_cloud_pub_;
            PointCloud scene_cloud_;
            PointCloud temp_cloud_;
    };
}