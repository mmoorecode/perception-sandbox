#include <Eigen/Geometry>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <unordered_map>
#include <vector>

#include "pointcloud_perception/ransac.hpp"
#include "pointcloud_perception/types.hpp"

namespace pointcloud_perception {
PointCloud generate_scene(std::size_t num_ground_points,
                          std::vector<ObstacleBox> boxes) {
  PointCloud points;

  // Iterating over the boxes, generating point clouds for them
  for (ObstacleBox box : boxes) {
    PointCloud box_points = generate_box_point_cloud(box);
    points.insert(points.end(), box_points.begin(), box_points.end());
  }

  // Creating the ground
  PointCloud ground_point_cloud =
      generate_ground_point_cloud(num_ground_points);
  points.insert(points.end(), ground_point_cloud.begin(),
                ground_point_cloud.end());

  return points;
}

PointCloud generate_ground_point_cloud(std::size_t num_ground_points) {
  PointCloud points;

  // Defining the ground plane with some noise
  Ground ground;
  ground.min_bound = Point3f(-5, -5, 0);
  ground.max_bound = Point3f(5, 5, 0);
  // Generating points for the ground
  std::mt19937 rng(80);
  std::uniform_real_distribution<float> dis_x(ground.min_bound.x(),
                                              ground.max_bound.x());
  std::uniform_real_distribution<float> dis_y(ground.min_bound.y(),
                                              ground.max_bound.y());
  float z_mean = (ground.max_bound.z() + ground.min_bound.z()) / 2.0f;
  std::normal_distribution<float> dis_z(z_mean, ground.noise);
  for (std::size_t i = 0; i < num_ground_points; i++) {
    float x = dis_x(rng);
    float y = dis_y(rng);
    float z = dis_z(rng);

    Point3f vector = Point3f(x, y, z);

    points.push_back(vector);
  }

  return points;
}

PointCloud generate_box_point_cloud(ObstacleBox box) {
  PointCloud points;

  // Six sides for a box, 100 points per side.  One of the bounds stays static
  // for a side
  std::mt19937 rng(80);
  std::uniform_real_distribution<float> box_dis_x(box.min_bound.x(),
                                                  box.max_bound.x());
  std::uniform_real_distribution<float> box_dis_y(box.min_bound.y(),
                                                  box.max_bound.y());
  std::uniform_real_distribution<float> box_dis_z(box.min_bound.z(),
                                                  box.max_bound.z());
  for (std::size_t i = 0; i < 100; i++) {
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

// Crops a point cloud to a box centered on a given point
PointCloud crop_to_region_of_interest_box(PointCloud point_cloud,
                                          Point3f center, float x_length,
                                          float y_length, float z_length) {
  if (point_cloud.empty()) {
    return point_cloud;
  }

  PointCloud cropped_point_cloud;
  float x_length_half = x_length / 2.0f;
  float y_length_half = y_length / 2.0f;
  float z_length_half = z_length / 2.0f;
  float max_x = center.x() + x_length_half;
  float min_x = center.x() - x_length_half;
  float max_y = center.y() + y_length_half;
  float min_y = center.y() - y_length_half;
  float max_z = center.z() + z_length_half;
  float min_z = center.z() - z_length_half;

  // Reserve memory
  cropped_point_cloud.reserve(point_cloud.size());
  for (Point3f point : point_cloud) {
    // Check if point is within the given box.
    // If it is, include it in the set
    if (point.x() >= min_x && point.x() <= max_x && point.y() >= min_y &&
        point.y() <= max_y && point.z() >= min_z && point.z() <= max_z) {
      Point3f allowed_point(point.x(), point.y(), point.z());
      cropped_point_cloud.push_back(allowed_point);
    }
  }
  return cropped_point_cloud;
}

// Downsamples a given point cloud by collapsing points within a given voxel of
// the given leaf size down to a single point at the center of the voxel.
// For a given volumne, the voxel grid is generated and the voxel centroids are
// stored within a hashset.
// I'm thinking through how this voxel table can be set up.
// So far, we have to define the voxel grid as a set of centroid coords.
// If a point is within the bounding box of one of those centroids,
// that centroid is marked to ON, and we continue doing that until we've
// gone through the entire point cloud.
// The problem with this approach is that every time we check a point,
// we have to iterate the centroid set to see if the point is in range of one,
// which is expensive.  Rather, it seems as though we could implement
// something where, for x, y, and z of a given coord, we clamp to the nearest
// multiple of (0.5)leaf size, and that gives us the address of the centroid. We
// save that as an on voxel in the hash set (which will exclude dupes) and move
// on.
// TODO: add hardware acceleration at some point
PointCloud voxel_downsample_point_cloud(PointCloud point_cloud,
                                        float leaf_size) {
  if (point_cloud.empty() || leaf_size <= 0.0f) {
    return point_cloud;
  }

  std::unordered_map<std::string, Voxel> voxels;
  voxels.reserve(point_cloud.size() / 4);  // Guessing
  for (Point3f point : point_cloud) {
    // Ignore any non finite points
    if (!point.allFinite()) {
      continue;
    }

    // Get location of nearest voxel
    // Clamps to int for the voxel address
    int x = floor(point.x() / leaf_size);
    int y = floor(point.y() / leaf_size);
    int z = floor(point.z() / leaf_size);

    std::string voxel_address = "";
    voxel_address.append(std::to_string(x));
    voxel_address.append(",");
    voxel_address.append(std::to_string(y));
    voxel_address.append(",");
    voxel_address.append(std::to_string(z));

    if (voxels.count(voxel_address)) {
      auto& voxel = voxels[voxel_address];
      voxel.accumulated_x += point.x();
      voxel.accumulated_y += point.y();
      voxel.accumulated_z += point.z();
      voxel.num_points++;
    } else {
      Voxel newVoxel;
      newVoxel.accumulated_x += point.x();
      newVoxel.accumulated_y += point.y();
      newVoxel.accumulated_z += point.z();
      newVoxel.num_points = 1;
      voxels[voxel_address] = newVoxel;
    }
  }

  // Iterate the map and construct the new point cloud
  // from the averaged points
  PointCloud downsampled_point_cloud;
  downsampled_point_cloud.reserve(voxels.size());
  for (const auto& [key, value] : voxels) {
    auto& voxel = voxels[key];
    float x = voxel.accumulated_x / voxel.num_points;
    float y = voxel.accumulated_y / voxel.num_points;
    float z = voxel.accumulated_z / voxel.num_points;

    downsampled_point_cloud.push_back(Point3f(x, y, z));
  }

  return downsampled_point_cloud;
}

GroundSegmentation calculate_ransac(const PointCloud& point_cloud,
                                    const RansacConfig& config) {
  GroundSegmentation ground_segmentation;
  // Check if the point cloud is valid
  if (point_cloud.size() < 3 || config.max_iterations <= 0 ||
      config.distance_threshold < 0.0f) {
    return ground_segmentation;
  }

  float pi = 3.14159265f;
  float min_normal_z = std::cos(config.max_tilt_deg * pi / 180.0f);
  std::mt19937 rng(config.seed);
  std::uniform_int_distribution<std::size_t> dist(0, point_cloud.size() - 1);
  int best_inlier_count = 0;
  Point3f best_normal = Point3f::Zero();
  float best_d = 0.0f;

  // Start looping through the point cloud
  for (int i = 0; i < config.max_iterations; i++) {
    // Create a random guess
    // Draw random indices for the three points
    // Ensure that the same indices are not drawn
    std::size_t i1 = dist(rng);
    std::size_t i2 = dist(rng);
    while (i2 == i1) {
      i2 = dist(rng);
    }
    std::size_t i3 = dist(rng);
    while (i3 == i2 || i3 == i1) {
      i3 = dist(rng);
    }

    Point3f random_point1 = point_cloud[i1];
    Point3f random_point2 = point_cloud[i2];
    Point3f random_point3 = point_cloud[i3];

    // Get normal of sample plane
    Eigen::Vector3f vec1 = random_point2 - random_point1;
    Eigen::Vector3f vec2 = random_point3 - random_point1;
    Eigen::Vector3f normal = vec1.cross(vec2);

    // Check for collinearity
    if (normal.norm() < 1e-6f) {
      // Skip this
      continue;
    }

    // Normalize the cross product
    normal.normalize();

    // Check that the cross product is mostly upright
    // Assuming flat ground plane is represented by x and y
    // Skip if we are dealing with a wall
    if (std::abs(normal.z()) < min_normal_z) {
      continue;
    }

    // Get the plane offset
    float d = -normal.dot(random_point1);

    // Count the inliers
    int inlier_count = 0;
    for (const Point3f& point : point_cloud) {
      float distance_to_sheet = std::abs(normal.dot(point) + d);
      if (distance_to_sheet <= config.distance_threshold) {
        inlier_count++;
      }
    }
    // Check if this round beat the previous rounds
    if (inlier_count > best_inlier_count) {
      best_inlier_count = inlier_count;
      best_normal = normal;
      best_d = d;
      ground_segmentation.found_plane = true;
    }
  }

  // Looped through the point cloud,
  // see if we got a good fit
  if (ground_segmentation.found_plane == false) {
    return ground_segmentation;
  }

  PlaneModel representative_plane;
  if (best_normal.z() < 0) {
    best_normal *= -1;
    best_d *= -1;
  }
  representative_plane.normal = best_normal;
  representative_plane.d = best_d;

  ground_segmentation.plane = representative_plane;

  // Loop the point cloud to separate the ground from
  // the obstacles
  ground_segmentation.ground.reserve(best_inlier_count);
  ground_segmentation.obstacles.reserve(point_cloud.size() - best_inlier_count);
  for (const Point3f& point : point_cloud) {
    if (std::abs(best_normal.dot(point) + best_d) <=
        config.distance_threshold) {
      ground_segmentation.ground.push_back(point);
    } else {
      ground_segmentation.obstacles.push_back(point);
    }
  }

  return ground_segmentation;
}

PointCloud transform_point_cloud(const PointCloud& cloud,
                                 const Eigen::Isometry3f& transform) {
  if (cloud.empty()) return cloud;

  PointCloud transformed_cloud;
  transformed_cloud.reserve(cloud.size());
  for (const Point3f& point : cloud) {
    Point3f transformed_point = transform * point;
    transformed_cloud.push_back(transformed_point);
  }

  return transformed_cloud;
}

}  // namespace pointcloud_perception
