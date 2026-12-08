#include <gtest/gtest.h>

#include <algorithm>
#include <limits>
#include <pointcloud_perception/ransac.hpp>

using namespace pointcloud_perception;

// Check too few points
TEST(RANSACTests, ReturnFalseFoundPlane) {
  PointCloud point_cloud;
  Point3f point1 = Point3f(0, 0, 0);
  Point3f point2 = Point3f(0, 2, 1);
  point_cloud.push_back(point1);
  point_cloud.push_back(point2);

  RansacConfig config;

  GroundSegmentation result =
      calculate_ransac(point_cloud, config);

  ASSERT_FALSE(result.found_plane);
}

// Check that an expected ground and obstacle set are generated
TEST(RANSACTests, ReturnExpectedGroundAndObstacles) {

}

// Check that a tilted map means that we don't get a ground plane

// Check that vertical walls are rejected
