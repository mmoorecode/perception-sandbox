#include <algorithm>
#include <gtest/gtest.h>
#include <limits>
#include <pointcloud_perception/types.hpp>

using namespace pointcloud_perception;

TEST(ROICropperTests, ReturnEmptyPointCloudWhenGivenEmptyPointCloud)
{
    PointCloud point_cloud;

    PointCloud result = crop_to_region_of_interest_box(point_cloud, 
        Point3f(0,0,0), 10, 10, 10);

    ASSERT_EQ(result.size(), 0u);
}

TEST(ROICropperTests, FilterPointsOutsideOfTheBounds)
{
    PointCloud point_cloud;

    Point3f valid1(0, 0, 0);
    Point3f valid2(5, 0, 3);

    Point3f invalid1(10, 0, 0);
    Point3f invalid2(0, 20, 0);
    Point3f invalid3(0, 0, 20);
    Point3f invalid4(-10, 0, 0);

    point_cloud.push_back(valid1);
    point_cloud.push_back(valid2);
    point_cloud.push_back(invalid1);
    point_cloud.push_back(invalid2);
    point_cloud.push_back(invalid3);
    point_cloud.push_back(invalid4);

    PointCloud result = crop_to_region_of_interest_box(point_cloud, 
        Point3f(0,0,0), 10, 10, 10);

    auto match1 = std::find(result.begin(), result.end(), valid1);
    auto match2 = std::find(result.begin(), result.end(), valid2);
    auto match3 = std::find(result.begin(), result.end(), invalid1);
    auto match4 = std::find(result.begin(), result.end(), invalid2);
    auto match5 = std::find(result.begin(), result.end(), invalid3);
    auto match6 = std::find(result.begin(), result.end(), invalid4);

    ASSERT_TRUE(match1 != result.end());
    ASSERT_TRUE(match2 != result.end());
    ASSERT_TRUE(match3 == result.end());
    ASSERT_TRUE(match4 == result.end());
    ASSERT_TRUE(match5 == result.end());
    ASSERT_TRUE(match6 == result.end());
}

TEST(ROICropperTests, FilterPointsOutsideOfTheBoundsWithShiftedCenter)
{
    PointCloud point_cloud;

    Point3f valid1(0, 0, 0);
    Point3f valid2(6, 0, 3);

    Point3f invalid1(7, 0, 0);
    Point3f invalid2(0, 20, 0);
    Point3f invalid3(0, 0, 20);

    point_cloud.push_back(valid1);
    point_cloud.push_back(valid2);
    point_cloud.push_back(invalid1);
    point_cloud.push_back(invalid2);
    point_cloud.push_back(invalid3);

    PointCloud result = crop_to_region_of_interest_box(point_cloud, 
        Point3f(1,1,1), 10, 10, 10);

    auto match1 = std::find(result.begin(), result.end(), valid1);
    auto match2 = std::find(result.begin(), result.end(), valid2);
    auto match3 = std::find(result.begin(), result.end(), invalid1);
    auto match4 = std::find(result.begin(), result.end(), invalid2);
    auto match5 = std::find(result.begin(), result.end(), invalid3);

    ASSERT_TRUE(match1 != result.end());
    ASSERT_TRUE(match2 != result.end());
    ASSERT_TRUE(match3 == result.end());
    ASSERT_TRUE(match4 == result.end());
    ASSERT_TRUE(match5 == result.end());
}

TEST(VoxelFilterTests, CheckCentroidAccuracy)
{
    PointCloud point_cloud;

    Point3f point1(0.01, 0.01, 0.01);
    Point3f point2(0.09, 0.09, 0.09);
    point_cloud.push_back(point1);
    point_cloud.push_back(point2);

    PointCloud result = voxel_downsample_point_cloud(point_cloud, 0.1f);

    ASSERT_EQ(result.size(), 1u);
    EXPECT_NEAR(result[0].x(), 0.05f, 1e-5);
    EXPECT_NEAR(result[0].y(), 0.05f, 1e-5);
    EXPECT_NEAR(result[0].z(), 0.05f, 1e-5);
}

TEST(VoxelFilterTests, CheckNegativeCoordsFilterSeparatelyFromPositiveCoords)
{
    PointCloud point_cloud;

    Point3f point1(-0.01, 0.0, 0.0);
    Point3f point2(0.01, 0.0, 0.0);
    point_cloud.push_back(point1);
    point_cloud.push_back(point2);

    PointCloud result = voxel_downsample_point_cloud(point_cloud, 0.1f);

    ASSERT_EQ(result.size(), 2u);
}

TEST(VoxelFilterTests, FilterNonFinitePoints)
{
    PointCloud point_cloud;

    Point3f nanPoint(std::numeric_limits<float>::quiet_NaN(), 0.0, 0.1);
    Point3f infPoint(0.0, 0.0, std::numeric_limits<float>::infinity());
    point_cloud.push_back(nanPoint);
    point_cloud.push_back(infPoint);

    Point3f point1(-0.01, 0.0, 0.0);
    Point3f point2(0.01, 0.0, 0.0);
    point_cloud.push_back(point1);
    point_cloud.push_back(point2);

    PointCloud result = voxel_downsample_point_cloud(point_cloud, 0.1f);

    ASSERT_EQ(result.size(), 2u);
    for (Point3f point : result)
    {
        ASSERT_TRUE(point.allFinite());
    }
}

TEST(VoxelFilterTests, ReturnEmptyPointCloudWhenGivenEmptyPointCloud)
{
    PointCloud point_cloud;

    PointCloud result = voxel_downsample_point_cloud(point_cloud, 0.1f);

    ASSERT_EQ(result.size(), 0u);
}

TEST(VoxelFilterTests, ReturnPointCloudWhenLeafSizeZero)
{
    PointCloud point_cloud;

    Point3f point1(0.02, 0.0, 0.0);
    Point3f point2(0.01, 0.0, 0.0);
    point_cloud.push_back(point1);
    point_cloud.push_back(point2);

    PointCloud result = voxel_downsample_point_cloud(point_cloud, 0.0f);

    ASSERT_EQ(result.size(), 2u);
}

TEST(VoxelFilterTests, CheckMultiVoxelSeparation)
{
    PointCloud point_cloud;

    Point3f point1(0.15, 0.05, 0.05);
    Point3f point2(0.05, 0.15, 0.05);
    point_cloud.push_back(point1);
    point_cloud.push_back(point2);

    Point3f point3(0.01, 0.01, 0.01);
    Point3f point4(0.09, 0.09, 0.09);
    point_cloud.push_back(point3);
    point_cloud.push_back(point4);

    PointCloud result = voxel_downsample_point_cloud(point_cloud, 0.1f);

    ASSERT_EQ(result.size(), 3u);
}
