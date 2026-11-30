#include "pointcloud_perception/types.hpp"
#include <cstddef>
#include <eigen3/Eigen/Eigen>
#include <eigen3/Eigen/src/Core/Matrix.h>
#include <cstdlib>

namespace pointcloud_perception
{
    Types::Types(){}

    std::vector<Eigen::Vector3f> Types::generate_random_pointcloud(std::size_t size)
    {
        std::vector<Eigen::Vector3f> points;
        for (std::size_t i = 0; i < size; i++)
        {
            float x = rand() % 101;
            float y = rand() % 101;
            float z = rand() % 101;

            Eigen::Vector3f vector = Eigen::Vector3f(x, y, z);

            points.push_back(vector);
        }

        return points;
    }
}