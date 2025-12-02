/**
 * @file test_map_converter.cpp
 * @brief 地图转换模块单元测试
 * @details 测试点云和OctoMap到占据栅格地图的转换功能
 * 
 * @author Developer
 * @date 2024
 * @version 1.0
 */

#include <gtest/gtest.h>
#include <ros/ros.h>
#include "autonomous_navigation/map_converter/map_converter.h"
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace autonomous_navigation
{
namespace test
{

class MapConverterTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        // 创建测试用的点云数据
        test_cloud_.reset(new pcl::PointCloud<pcl::PointXYZ>);
        
        // 创建一个简单的矩形区域点云
        for (float x = -5.0; x <= 5.0; x += 0.1)
        {
            for (float y = -5.0; y <= 5.0; y += 0.1)
            {
                pcl::PointXYZ point;
                point.x = x;
                point.y = y;
                point.z = 0.5;  // 在有效高度范围内
                
                // 创建一些障碍物
                if ((x > 1.0 && x < 2.0 && y > 1.0 && y < 2.0) ||
                    (x > -3.0 && x < -2.0 && y > -3.0 && y < -2.0))
                {
                    point.z = 1.0;  // 障碍物高度
                }
                
                test_cloud_->push_back(point);
            }
        }
    }
    
    void TearDown() override
    {
        test_cloud_.reset();
    }
    
    pcl::PointCloud<pcl::PointXYZ>::Ptr test_cloud_;
};

/**
 * @brief 测试参数默认值
 */
TEST_F(MapConverterTest, TestDefaultParams)
{
    MapConverterParams params;
    
    EXPECT_DOUBLE_EQ(params.resolution, 0.05);
    EXPECT_DOUBLE_EQ(params.height_min, 0.1);
    EXPECT_DOUBLE_EQ(params.height_max, 2.0);
    EXPECT_DOUBLE_EQ(params.occupied_threshold, 0.65);
    EXPECT_DOUBLE_EQ(params.free_threshold, 0.25);
}

/**
 * @brief 测试参数设置和获取
 */
TEST_F(MapConverterTest, TestParamsSetGet)
{
    MapConverter converter;
    
    MapConverterParams params;
    params.resolution = 0.1;
    params.height_min = 0.2;
    params.height_max = 3.0;
    
    converter.setParams(params);
    
    MapConverterParams retrieved = converter.getParams();
    
    EXPECT_DOUBLE_EQ(retrieved.resolution, 0.1);
    EXPECT_DOUBLE_EQ(retrieved.height_min, 0.2);
    EXPECT_DOUBLE_EQ(retrieved.height_max, 3.0);
}

/**
 * @brief 测试点云转换基本功能
 */
TEST_F(MapConverterTest, TestPointCloudConversion)
{
    MapConverter converter;
    
    // 设置参数
    MapConverterParams params;
    params.resolution = 0.1;
    params.height_min = 0.1;
    params.height_max = 2.0;
    params.voxel_leaf_size = 0.05;
    params.statistical_mean_k = 10;
    params.map_padding = 0.5;
    converter.setParams(params);
    
    nav_msgs::OccupancyGrid grid;
    bool result = converter.convertPointCloudToOccupancyGrid(test_cloud_, grid);
    
    EXPECT_TRUE(result);
    EXPECT_GT(grid.info.width, 0u);
    EXPECT_GT(grid.info.height, 0u);
    EXPECT_DOUBLE_EQ(grid.info.resolution, params.resolution);
    EXPECT_FALSE(grid.data.empty());
}

/**
 * @brief 测试空点云处理
 */
TEST_F(MapConverterTest, TestEmptyPointCloud)
{
    MapConverter converter;
    
    pcl::PointCloud<pcl::PointXYZ>::Ptr empty_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    nav_msgs::OccupancyGrid grid;
    
    bool result = converter.convertPointCloudToOccupancyGrid(empty_cloud, grid);
    
    EXPECT_FALSE(result);
}

/**
 * @brief 测试地图有效性检查
 */
TEST_F(MapConverterTest, TestHasValidMap)
{
    MapConverter converter;
    
    // 初始状态没有有效地图
    EXPECT_FALSE(converter.hasValidMap());
    
    // 转换后应该有有效地图
    MapConverterParams params;
    params.resolution = 0.1;
    converter.setParams(params);
    
    nav_msgs::OccupancyGrid grid;
    converter.convertPointCloudToOccupancyGrid(test_cloud_, grid);
    
    EXPECT_TRUE(converter.hasValidMap());
}

/**
 * @brief 测试地图边界计算
 */
TEST_F(MapConverterTest, TestMapBounds)
{
    MapConverter converter;
    
    MapConverterParams params;
    params.resolution = 0.1;
    params.map_padding = 1.0;
    converter.setParams(params);
    
    nav_msgs::OccupancyGrid grid;
    converter.convertPointCloudToOccupancyGrid(test_cloud_, grid);
    
    // 检查地图原点是否合理（应该考虑padding）
    EXPECT_LT(grid.info.origin.position.x, -5.0);
    EXPECT_LT(grid.info.origin.position.y, -5.0);
}

/**
 * @brief 测试占据栅格值范围
 */
TEST_F(MapConverterTest, TestOccupancyValues)
{
    MapConverter converter;
    
    MapConverterParams params;
    params.resolution = 0.1;
    converter.setParams(params);
    
    nav_msgs::OccupancyGrid grid;
    converter.convertPointCloudToOccupancyGrid(test_cloud_, grid);
    
    // 检查所有值是否在有效范围内
    for (const auto& value : grid.data)
    {
        EXPECT_TRUE(value >= -1 && value <= 100);
    }
}

/**
 * @brief 测试状态获取
 */
TEST_F(MapConverterTest, TestStatusRetrieval)
{
    MapConverter converter;
    
    MapConverterStatus status = converter.getStatus();
    
    // 初始状态应该是IDLE
    EXPECT_EQ(status.status, MapConverterStatus::STATUS_IDLE);
}

/**
 * @brief 测试不同分辨率的转换
 */
TEST_F(MapConverterTest, TestDifferentResolutions)
{
    MapConverter converter;
    
    std::vector<double> resolutions = {0.05, 0.1, 0.2, 0.5};
    
    for (double res : resolutions)
    {
        MapConverterParams params;
        params.resolution = res;
        converter.setParams(params);
        
        nav_msgs::OccupancyGrid grid;
        bool result = converter.convertPointCloudToOccupancyGrid(test_cloud_, grid);
        
        EXPECT_TRUE(result) << "Failed for resolution: " << res;
        EXPECT_DOUBLE_EQ(grid.info.resolution, res);
        
        // 分辨率越低，地图尺寸应该越小
        if (res > 0.05)
        {
            // 验证地图不为空
            EXPECT_GT(grid.info.width, 0u);
            EXPECT_GT(grid.info.height, 0u);
        }
    }
}

/**
 * @brief 测试障碍物膨胀
 */
TEST_F(MapConverterTest, TestObstacleInflation)
{
    MapConverter converter;
    
    MapConverterParams params;
    params.resolution = 0.1;
    params.inflation_radius = 0.3;
    converter.setParams(params);
    
    nav_msgs::OccupancyGrid grid_with_inflation;
    converter.convertPointCloudToOccupancyGrid(test_cloud_, grid_with_inflation);
    
    params.inflation_radius = 0.0;
    converter.setParams(params);
    
    nav_msgs::OccupancyGrid grid_without_inflation;
    converter.convertPointCloudToOccupancyGrid(test_cloud_, grid_without_inflation);
    
    // 膨胀后的地图应该有更多的高代价区域
    int high_cost_with = 0;
    int high_cost_without = 0;
    
    for (const auto& value : grid_with_inflation.data)
    {
        if (value > 50) high_cost_with++;
    }
    
    for (const auto& value : grid_without_inflation.data)
    {
        if (value > 50) high_cost_without++;
    }
    
    EXPECT_GE(high_cost_with, high_cost_without);
}

}  // namespace test
}  // namespace autonomous_navigation

int main(int argc, char** argv)
{
    testing::InitGoogleTest(&argc, argv);
    ros::init(argc, argv, "test_map_converter");
    ros::NodeHandle nh;
    return RUN_ALL_TESTS();
}
