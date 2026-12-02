#include "pointcloud_perception/perception_node.hpp"
#include "pointcloud_perception/types.hpp"
#include <rclcpp/rclcpp.hpp>
#include <vector>
#include <string>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

using namespace std::chrono_literals;

namespace pointcloud_perception
{
    // Code taken from https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Using-Parameters-In-A-Class-CPP.html
    //Test code
    /*
     this->declare_parameter("my_parameter", "my baby, hello my honey");
                PointCloud points = generate_scene(20000);
                // Convert points to PointCloud2 so RViz can use it


                RCLCPP_INFO(this->get_logger(), "Point count %zu x %f y %f z %f", points.size(), points.at(24).x(), points.at(24).y(), points.at(24).z());

                auto timer_callback = [this](){
                    std::string my_param = this->get_parameter("my_parameter").as_string();

                    RCLCPP_INFO(this->get_logger(), "Hello %s!", my_param.c_str());

                    std::vector<rclcpp::Parameter> all_new_parameters{rclcpp::Parameter("my_parameter", "my ragtime gal")};
                    this->set_parameters(all_new_parameters);
                };
                timer_ = this->create_wall_timer(1000ms, timer_callback);
    */
    
            PerceptionNode::PerceptionNode() : Node("perception_node")
            {
               cloud_pub_ = this->create_publisher<PointCloud2>("/points/raw", 10);
               filtered_cloud_pub_= this->create_publisher<PointCloud2>("/points/filtered", 10);
               temp_cloud_ = generate_scene(200000);

               RCLCPP_INFO(this->get_logger(), "Generated scene with %zu points", temp_cloud_.size());

               PointCloud cropped_cloud = crop_to_region_of_interest_box(temp_cloud_, Point3f(0, 0, 0), 9, 9, 9);

               RCLCPP_INFO(this->get_logger(), "Cropped scene to %zu points", cropped_cloud.size());

               scene_cloud_ = voxel_downsample_point_cloud(cropped_cloud, 0.02);

               RCLCPP_INFO(this->get_logger(), "Downsampled scene to %zu points", scene_cloud_.size());

               // Publish at 10Hz
               timer_ = this->create_wall_timer(100ms, [this] {
                PointCloud2 point_cloud2 = to_point_cloud2(temp_cloud_);
                PointCloud2 filtered_point_cloud2 = to_point_cloud2(scene_cloud_);
                cloud_pub_->publish(point_cloud2);
                filtered_cloud_pub_->publish(filtered_point_cloud2);
               });
            }

            PointCloud2 PerceptionNode::to_point_cloud2(PointCloud point_cloud)
            {
                // PointCloud2 stores points as PointFields, which can contain
                // color data as well as coordinate data
                PointCloud2 point_cloud2;
                point_cloud2.header.frame_id = "base_link";
                point_cloud2.header.stamp = this->now();

                sensor_msgs::PointCloud2Modifier modifier(point_cloud2);
                modifier.setPointCloud2FieldsByString(1, "xyz"); // "1" = passing 1 group string ("xyz")

                modifier.resize(point_cloud.size());

                sensor_msgs::PointCloud2Iterator<float> iter_x(point_cloud2, "x");
                sensor_msgs::PointCloud2Iterator<float> iter_y(point_cloud2, "y");
                sensor_msgs::PointCloud2Iterator<float> iter_z(point_cloud2, "z");

                for (Point3f point: point_cloud)
                {
                    *iter_x = point.x();
                    *iter_y = point.y();
                    *iter_z = point.z();
                    ++iter_x;
                    ++iter_y;
                    ++iter_z;
                }

                return point_cloud2;
            }

            PointCloud PerceptionNode::to_point_cloud(PointCloud2 point_cloud2)
            {
                RCLCPP_INFO(this->get_logger(), "Still need to implement point cloud conversion: %s points", point_cloud2.data.data());
                PointCloud point_cloud;
                return point_cloud;
            }
}