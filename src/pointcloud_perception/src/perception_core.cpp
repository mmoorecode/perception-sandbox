#include "pointcloud_perception/types.hpp"
#include <cstddef>
#include <random>
#include <vector>

namespace pointcloud_perception
{
    PointCloud generate_scene(std::size_t num_ground_points)
    {
        PointCloud points;

        // Defining some obstacles
        std::vector<ObstacleBox> boxes;
        ObstacleBox box1;
        box1.max_bound = Point3f(1, 2, 3);
        box1.min_bound = Point3f(0, 1, 2);
        boxes.push_back(box1);
        ObstacleBox box2;
        box2.max_bound = Point3f(5, 4, 2);
        box2.min_bound = Point3f(2, 3, 1);
        boxes.push_back(box2);
        ObstacleBox box3;
        box3.max_bound = Point3f(10, 15, 20);
        box3.min_bound = Point3f(5, 0, 5);
        boxes.push_back(box3);

        // Iterating over the boxes, generating point clouds for them
        for (ObstacleBox box : boxes)
        {
            PointCloud box_points = generate_box_point_cloud(box);
            points.insert(points.end(), box_points.begin(), box_points.end());
        }

        // Defining the ground plane with some noise
        Ground ground;
        ground.min_bound = Point3f(0, 0, 0);
        ground.max_bound = Point3f(100, 100, 0);
        // Generating points for the ground
        std::mt19937 rng(80);
        std::uniform_real_distribution<float> dis_x(ground.min_bound.x(), ground.max_bound.x());
        std::uniform_real_distribution<float> dis_y(ground.min_bound.y(), ground.max_bound.y());
        float z_mean = (ground.max_bound.z() + ground.min_bound.z()) / 2.0f;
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

    PointCloud generate_box_point_cloud(ObstacleBox box)
    {
        PointCloud points;

        // Six sides for a box, 100 points per side.  One of the bounds stays static for a side
        std::mt19937 rng(80);
        std::uniform_real_distribution<float> box_dis_x(box.min_bound.x(), box.max_bound.x());
        std::uniform_real_distribution<float> box_dis_y(box.min_bound.y(), box.max_bound.y());
        std::uniform_real_distribution<float> box_dis_z(box.min_bound.z(), box.max_bound.z());
        for (std::size_t i = 0; i < 100; i++)
        {
            float x1 = box.min_bound.x();
            float y1 = box_dis_y(rng);
            float z1 = box_dis_z(rng);
            Point3f vector1 = Point3f(x1, y1, z1);
            points.push_back(vector1);

            float x2 = box.max_bound.x();
            float y2 = box_dis_y(rng);
            float z2 = box_dis_z(rng);
            Point3f vector2 = Point3f(x2, y2, z2);
            points.push_back(vector2);

            float x3 = box_dis_x(rng);
            float y3 = box.min_bound.y();
            float z3 = box_dis_z(rng);
            Point3f vector3 = Point3f(x3, y3, z3);
            points.push_back(vector3);

            float x4 = box_dis_x(rng);
            float y4 = box.max_bound.y();
            float z4 = box_dis_z(rng);
            Point3f vector4 = Point3f(x4, y4, z4);
            points.push_back(vector4);

            float x5 = box_dis_x(rng);
            float y5 = box_dis_y(rng);
            float z5 = box.min_bound.z();
            Point3f vector5 = Point3f(x5, y5, z5);
            points.push_back(vector5);

            float x6 = box_dis_x(rng);
            float y6 = box_dis_y(rng);
            float z6 = box.max_bound.z();
            Point3f vector6 = Point3f(x6, y6, z6);
            points.push_back(vector6);
        }

        return points;
    }
}