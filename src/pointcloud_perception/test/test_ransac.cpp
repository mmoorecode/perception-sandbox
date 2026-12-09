#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <limits>
#include <pointcloud_perception/ransac.hpp>

#include "pointcloud_perception/types.hpp"

using namespace pointcloud_perception;

// Check too few points
TEST(RANSACTests, ReturnFalseFoundPlane) {
  PointCloud point_cloud;
  Point3f point1 = Point3f(0, 0, 0);
  Point3f point2 = Point3f(0, 2, 1);
  point_cloud.push_back(point1);
  point_cloud.push_back(point2);

  RansacConfig config;

  GroundSegmentation result = calculate_ransac(point_cloud, config);

  ASSERT_FALSE(result.found_plane);
}

// Check that an expected ground and obstacle set are generated
TEST(RANSACTests, ReturnExpectedGroundAndObstacles) {
  std::vector<ObstacleBox> boxes;
  ObstacleBox box1;
  box1.max_bound = Point3f(1, 2, 3);
  box1.min_bound = Point3f(0, 1, 2);
  boxes.push_back(box1);

  PointCloud ground_point_cloud;
  for (ObstacleBox box : boxes) {
    PointCloud box_cloud = generate_box_point_cloud(box);
    ground_point_cloud.insert(ground_point_cloud.end(), box_cloud.begin(),
                              box_cloud.end());
  }

  for (int i = 0; i < 20; i++) {
    for (int j = 0; j < 20; j++) {
      Point3f point = Point3f(i, j, 0);
      ground_point_cloud.push_back(point);
    }
  }

  RansacConfig config;
  GroundSegmentation result = calculate_ransac(ground_point_cloud, config);

  ASSERT_TRUE(result.found_plane);
  ASSERT_EQ(result.ground.size(), 400u);
  ASSERT_EQ(result.obstacles.size(), 600u);
  ASSERT_NEAR(result.plane.normal.x(), 0, 1e-5);
  ASSERT_NEAR(result.plane.normal.y(), 0, 1e-5);
  ASSERT_NEAR(result.plane.normal.z(), 1, 1e-5);
  ASSERT_NEAR(result.plane.d, 0, 1e-5);
}

// Check that a tilted map means that we don't get a ground plane
TEST(RANSACTests, ReturnEmptyIfGroundIsTilted) {
  PointCloud point_cloud;
  for (int i = 0; i < 10; i++) {
    for (int j = 0; j < 10; j++) {
      Point3f point = Point3f(i, j, 0);
      point_cloud.push_back(point);
    }
  }

  // Rotate the entire scene
  float pi = 3.1415926f;
  float angle_rad = 8 * pi / 180;
  Eigen::AngleAxisf angle(angle_rad, Eigen::Vector3f::UnitX());
  Eigen::Matrix3f rot = angle.toRotationMatrix();
  for (Point3f& point : point_cloud) {
    point = rot * point;
  }

  RansacConfig config;
  config.max_tilt_deg = 5;
  GroundSegmentation result = calculate_ransac(point_cloud, config);

  ASSERT_FALSE(result.found_plane);
}

// Check that vertical walls are rejected
TEST(RANSACTests, RejectVerticalWalls) {
  PointCloud point_cloud;
  for (int i = 0; i < 10; i++) {
    for (int j = 0; j < 10; j++) {
      Point3f point = Point3f(i, j, 0);
      point_cloud.push_back(point);
    }
  }

  for (int i = 0; i < 20; i++) {
    for (int j = 0; j < 25; j++) {
      Point3f point = Point3f(2, j, 1.0f + j);
      point_cloud.push_back(point);
    }
  }

  RansacConfig config;
  config.max_iterations = 1000;
  GroundSegmentation result = calculate_ransac(point_cloud, config);

  ASSERT_TRUE(result.found_plane);
  ASSERT_EQ(result.ground.size(), 100);
  ASSERT_EQ(result.obstacles.size(), 500);
  ASSERT_NEAR(result.plane.normal.x(), 0, 1e-5);
  ASSERT_NEAR(result.plane.normal.y(), 0, 1e-5);
  ASSERT_NEAR(result.plane.normal.z(), 1, 1e-5);
}
