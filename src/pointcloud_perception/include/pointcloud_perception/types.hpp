#pragma once
#include <Eigen/Geometry>
#include <cstddef>
#include <eigen3/Eigen/Eigen>

namespace pointcloud_perception {
using Point3f = Eigen::Vector3f;
using PointCloud = std::vector<Point3f>;

struct ObstacleBox {
 public:
  // Defines two points catty-corner to one another that demarcate
  // the extremities of a box
  Point3f min_bound;
  Point3f max_bound;
};

struct Ground {
 public:
  Point3f min_bound;
  Point3f max_bound;
  float noise = 0.015;
};

struct Voxel {
  float accumulated_x = 0.0f;
  float accumulated_y = 0.0f;
  float accumulated_z = 0.0f;
  int num_points = 0;
};

PointCloud generate_box_point_cloud(ObstacleBox box);
PointCloud generate_ground_point_cloud(std::size_t num_ground_points);
PointCloud generate_scene(std::size_t num_ground_points,
                          std::vector<ObstacleBox> boxes);
PointCloud crop_to_region_of_interest_box(PointCloud point_cloud,
                                          Point3f center, float x_length,
                                          float y_length, float z_length);
PointCloud voxel_downsample_point_cloud(PointCloud point_cloud,
                                        float leaf_size);
PointCloud transform_point_cloud(const PointCloud& cloud,
                                 const Eigen::Isometry3f& transform);

}  // namespace pointcloud_perception