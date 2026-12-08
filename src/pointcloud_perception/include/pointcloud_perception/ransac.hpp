#pragma once
#include <cstddef>
#include <eigen3/Eigen/Eigen>
#include "pointcloud_perception/types.hpp"

namespace pointcloud_perception {
    struct PlaneModel {
        public:
        // Defines two points catty-corner to one another that demarcate
        // the extremities of a box
        Point3f normal;
        float d;
    };

    struct RansacConfig {
        public:
        int max_iterations = 100;
        float distance_threshold = 0.05f;
        float max_tilt_deg = 20.0f;
        uint32_t seed;
    };

    struct GroundSegmentation {
        public:
        PointCloud ground;
        PointCloud obstacles;
        PlaneModel plane;
        bool found_plane = false;
    };

    GroundSegmentation calculate_ransac(const PointCloud& point_cloud, const RansacConfig& config);
}