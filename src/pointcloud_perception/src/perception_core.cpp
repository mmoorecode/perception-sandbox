#include "pointcloud_perception/types.hpp"
#include <cstddef>
#include <random>

namespace pointcloud_perception
{
    PointCloud generate_scene(std::size_t num_ground_points)
    {
        PointCloud points;

        // Defining some obstacles
        ObstacleBox box1;
        box1.max_bound = Point3f(1, 2, 3);
        box1.min_bound = Point3f(0, 1, 2);
        ObstacleBox box2;
        box2.max_bound = Point3f(5, 4, 2);
        box2.min_bound = Point3f(2, 3, 1);
        ObstacleBox box3;
        box3.max_bound = Point3f(10, 15, 20);
        box3.min_bound = Point3f(5, 0, 5);
        points.push_back(box1.max_bound);  //TODO: calculate all of the corners of the boxes
        points.push_back(box1.min_bound);
        points.push_back(box2.max_bound);
        points.push_back(box2.min_bound);
        points.push_back(box3.max_bound);
        points.push_back(box3.min_bound);

        // Defining the ground plane with some noise
        Ground ground;
        ground.min_bound = Point3f(0, 0, 0);
        ground.max_bound = Point3f(100, 100, 0);
        // Generating points for the ground
        std::mt19937 rng(80);
        std::uniform_real_distribution<float> dis_x(ground.min_bound.x(), ground.max_bound.x());
        std::uniform_real_distribution<float> dis_y(ground.min_bound.y(), ground.max_bound.y());
        float z_mean = (ground.max_bound.z() - ground.min_bound.z()) / 2.0f;
        std::normal_distribution<float> dis_z(z_mean, ground.noise);
        for (std::size_t i = 0; i < num_ground_points; i++)
        {
            float x = dis_x(rng);
            float y = dis_y(rng);
            float z = dis_z(rng);

            Point3f vector = Point3f(x, y, z);

            points.push_back(vector);
        }

        return points;
    }
}