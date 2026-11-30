#pragma once
#include <rclcpp/rclcpp.hpp>

namespace pointcloud_perception
{
    class PerceptionNode : public rclcpp::Node
    {
        public:
            PerceptionNode();
        private:
            rclcpp::TimerBase::SharedPtr timer_;
    };
}