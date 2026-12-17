#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <limits>

#include "pointcloud_perception/types.hpp"

using namespace pointcloud_perception;

// Check empty
TEST(TransformTests, ReturnEmptyCloud) {
  PointCloud point_cloud;

  PointCloud result =
      transform_point_cloud(point_cloud, Eigen::Isometry3f::Identity());

  ASSERT_EQ(result.size(), 0);
}

// Check identity
TEST(TransformTests, ReturnIdentity) {
  PointCloud point_cloud;
  Point3f pt1(1.0f, 2.0f, 3.0f);
  Point3f pt2(3.0f, 3.2f, 4.3f);

  point_cloud.push_back(pt1);
  point_cloud.push_back(pt2);

  PointCloud result =
      transform_point_cloud(point_cloud, Eigen::Isometry3f::Identity());

  ASSERT_EQ(result[0].x(), pt1.x());
  ASSERT_EQ(result[0].y(), pt1.y());
  ASSERT_EQ(result[0].z(), pt1.z());

  ASSERT_EQ(result[1].x(), pt2.x());
  ASSERT_EQ(result[1].y(), pt2.y());
  ASSERT_EQ(result[1].z(), pt2.z());
}

// Check translation
TEST(TransformTests, ReturnTranslation) {
  PointCloud point_cloud;
  Point3f pt1(1.0f, 2.0f, 3.0f);
  Point3f pt2(3.0f, 3.2f, 4.3f);

  point_cloud.push_back(pt1);
  point_cloud.push_back(pt2);

  Eigen::Isometry3f identity = Eigen::Isometry3f::Identity();

  PointCloud result = transform_point_cloud(
      point_cloud, identity.translate(Eigen::Vector3f(2.0f, 3.0f, 4.0f)));

  ASSERT_EQ(result[0].x(), pt1.x() + 2.0f);
  ASSERT_EQ(result[0].y(), pt1.y() + 3.0f);
  ASSERT_EQ(result[0].z(), pt1.z() + 4.0f);

  ASSERT_EQ(result[1].x(), pt2.x() + 2.0f);
  ASSERT_EQ(result[1].y(), pt2.y() + 3.0f);
  ASSERT_EQ(result[1].z(), pt2.z() + 4.0f);
}

// Check rotation and translation
TEST(TransformTests, ReturnRotationAndTranslation) {
  PointCloud point_cloud;
  Point3f pt1(1.0f, 0.0f, 0.0f);

  point_cloud.push_back(pt1);

  Eigen::Isometry3f identity = Eigen::Isometry3f::Identity();

  identity.translate(Eigen::Vector3f(0.0f, 2.0f, 0.0f));
  identity.rotate(
      Eigen::AngleAxis<float>(M_PI / 2.0, Eigen::Vector3f::UnitZ()));

  PointCloud result = transform_point_cloud(point_cloud, identity);

  ASSERT_NEAR(result[0].x(), 0.0, 1e-5f);
  ASSERT_NEAR(result[0].y(), 3.0, 1e-5f);
  ASSERT_NEAR(result[0].z(), 0.0, 1e-5f);
}
