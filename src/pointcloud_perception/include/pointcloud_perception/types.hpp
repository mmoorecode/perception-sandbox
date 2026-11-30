#pragma once
#include <cstddef>
#include <eigen3/Eigen/Eigen>

namespace pointcloud_perception
{
    using Point3f = Eigen::Vector3f;
    using PointCloud = std::vector<Point3f>;
    
    struct ObstacleBox
    {
        public:
            // Defines two points catty-corner to one another that demarcate
            // the extremities of a box
            Point3f min_bound;
            Point3f max_bound;
    };

    struct Ground
    {
        public:
            Point3f min_bound;
            Point3f max_bound;
            float noise = 0.015;

    };

    PointCloud generate_box_point_cloud(ObstacleBox box);
    PointCloud generate_scene(std::size_t num_ground_points);
}