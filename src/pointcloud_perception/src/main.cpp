#include <rclcpp/rclcpp.hpp>
#include "pointcloud_perception/perception_node.hpp"

using namespace std::chrono_literals;


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<pointcloud_perception::PerceptionNode>());

  rclcpp::shutdown();
  return 0;
}