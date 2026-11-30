#pragma once
#include <cstddef>
#include <eigen3/Eigen/Eigen>

namespace pointcloud_perception
{
    class Types
    {
        public:
            Types();
            std::vector<Eigen::Vector3f> generate_random_pointcloud(std::size_t size);
        private:
    };
}