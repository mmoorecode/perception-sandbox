#include "pointcloud_perception/perception_node.hpp"
#include "pointcloud_perception/types.hpp"
#include <rclcpp/rclcpp.hpp>
#include <vector>
#include <string>

using namespace std::chrono_literals;

namespace pointcloud_perception
{
    // Code taken from https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Using-Parameters-In-A-Class-CPP.html
    
            PerceptionNode::PerceptionNode() : Node("perception_node")
            {
                this->declare_parameter("my_parameter", "my baby, hello my honey");
                pointcloud_perception::Types types;
                std::vector<Eigen::Vector3f> points = types.generate_random_pointcloud(20000);
                RCLCPP_INFO(this->get_logger(), "Point count %zu x %f y %f z %f", points.size(), points.at(24).x(), points.at(24).y(), points.at(24).z());

                auto timer_callback = [this](){
                    std::string my_param = this->get_parameter("my_parameter").as_string();

                    RCLCPP_INFO(this->get_logger(), "Hello %s!", my_param.c_str());

                    std::vector<rclcpp::Parameter> all_new_parameters{rclcpp::Parameter("my_parameter", "my ragtime gal")};
                    this->set_parameters(all_new_parameters);
                };
                timer_ = this->create_wall_timer(1000ms, timer_callback);
            }
}