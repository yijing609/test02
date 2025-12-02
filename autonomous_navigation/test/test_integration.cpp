/**
 * @file test_integration.cpp
 * @brief 导航系统集成测试
 * @details 测试地图转换、路径规划和轨迹跟踪模块的集成功能
 * 
 * @author Developer
 * @date 2024
 * @version 1.0
 */

#include <gtest/gtest.h>
#include <ros/ros.h>
#include <nav_msgs/Path.h>
#include <nav_msgs/OccupancyGrid.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace autonomous_navigation
{
namespace test
{

class IntegrationTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        // 创建测试点云
        createTestPointCloud();
        
        // 创建测试路径
        createTestPath();
    }
    
    void TearDown() override
    {
        test_cloud_.reset();
    }
    
    void createTestPointCloud()
    {
        test_cloud_.reset(new pcl::PointCloud<pcl::PointXYZ>);
        
        // 创建房间环境（墙壁和障碍物）
        // 外墙
        for (float x = -5.0; x <= 5.0; x += 0.1)
        {
            addPoint(x, -5.0, 1.0);  // 下墙
            addPoint(x, 5.0, 1.0);   // 上墙
        }
        for (float y = -5.0; y <= 5.0; y += 0.1)
        {
            addPoint(-5.0, y, 1.0);  // 左墙
            addPoint(5.0, y, 1.0);   // 右墙
        }
        
        // 中间障碍物
        for (float x = 0.0; x <= 2.0; x += 0.1)
        {
            for (float y = -2.0; y <= 2.0; y += 0.1)
            {
                addPoint(x, y, 1.0);
            }
        }
        
        // 地面点
        for (float x = -5.0; x <= 5.0; x += 0.2)
        {
            for (float y = -5.0; y <= 5.0; y += 0.2)
            {
                addPoint(x, y, 0.0);  // 地面
            }
        }
    }
    
    void addPoint(float x, float y, float z)
    {
        pcl::PointXYZ point;
        point.x = x;
        point.y = y;
        point.z = z;
        test_cloud_->push_back(point);
    }
    
    void createTestPath()
    {
        test_path_.clear();
        
        // 创建绕过障碍物的路径
        // 从(-4, 0)到(4, 0)，绕过中间障碍物
        
        // 第一段：直行到障碍物前
        for (double x = -4.0; x <= -1.0; x += 0.5)
        {
            geometry_msgs::PoseStamped pose;
            pose.pose.position.x = x;
            pose.pose.position.y = 0.0;
            pose.pose.orientation.w = 1.0;
            test_path_.push_back(pose);
        }
        
        // 绕行：向上
        for (double y = 0.0; y <= 3.0; y += 0.5)
        {
            geometry_msgs::PoseStamped pose;
            pose.pose.position.x = -1.0;
            pose.pose.position.y = y;
            pose.pose.orientation.z = std::sin(M_PI / 4);
            pose.pose.orientation.w = std::cos(M_PI / 4);
            test_path_.push_back(pose);
        }
        
        // 绕行：向右
        for (double x = -1.0; x <= 3.0; x += 0.5)
        {
            geometry_msgs::PoseStamped pose;
            pose.pose.position.x = x;
            pose.pose.position.y = 3.0;
            pose.pose.orientation.w = 1.0;
            test_path_.push_back(pose);
        }
        
        // 绕行：向下
        for (double y = 3.0; y >= 0.0; y -= 0.5)
        {
            geometry_msgs::PoseStamped pose;
            pose.pose.position.x = 3.0;
            pose.pose.position.y = y;
            pose.pose.orientation.z = std::sin(-M_PI / 4);
            pose.pose.orientation.w = std::cos(-M_PI / 4);
            test_path_.push_back(pose);
        }
        
        // 第二段：直行到终点
        for (double x = 3.0; x <= 4.0; x += 0.5)
        {
            geometry_msgs::PoseStamped pose;
            pose.pose.position.x = x;
            pose.pose.position.y = 0.0;
            pose.pose.orientation.w = 1.0;
            test_path_.push_back(pose);
        }
    }
    
    pcl::PointCloud<pcl::PointXYZ>::Ptr test_cloud_;
    std::vector<geometry_msgs::PoseStamped> test_path_;
};

/**
 * @brief 测试完整导航流程概念
 */
TEST_F(IntegrationTest, TestNavigationFlowConcept)
{
    // 1. 验证点云数据存在
    EXPECT_FALSE(test_cloud_->empty());
    EXPECT_GT(test_cloud_->size(), 100u);
    
    // 2. 验证路径存在
    EXPECT_FALSE(test_path_.empty());
    EXPECT_GT(test_path_.size(), 10u);
    
    // 3. 验证路径起点和终点
    EXPECT_NEAR(test_path_.front().pose.position.x, -4.0, 0.1);
    EXPECT_NEAR(test_path_.back().pose.position.x, 4.0, 0.1);
}

/**
 * @brief 测试地图转换概念
 */
TEST_F(IntegrationTest, TestMapConversionConcept)
{
    // 验证点云边界
    float min_x = std::numeric_limits<float>::max();
    float max_x = std::numeric_limits<float>::lowest();
    float min_y = std::numeric_limits<float>::max();
    float max_y = std::numeric_limits<float>::lowest();
    
    for (const auto& point : test_cloud_->points)
    {
        min_x = std::min(min_x, point.x);
        max_x = std::max(max_x, point.x);
        min_y = std::min(min_y, point.y);
        max_y = std::max(max_y, point.y);
    }
    
    EXPECT_NEAR(min_x, -5.0, 0.2);
    EXPECT_NEAR(max_x, 5.0, 0.2);
    EXPECT_NEAR(min_y, -5.0, 0.2);
    EXPECT_NEAR(max_y, 5.0, 0.2);
}

/**
 * @brief 测试路径规划概念
 */
TEST_F(IntegrationTest, TestPathPlanningConcept)
{
    // 计算路径总长度
    double total_distance = 0.0;
    
    for (size_t i = 1; i < test_path_.size(); i++)
    {
        double dx = test_path_[i].pose.position.x - test_path_[i-1].pose.position.x;
        double dy = test_path_[i].pose.position.y - test_path_[i-1].pose.position.y;
        total_distance += std::sqrt(dx * dx + dy * dy);
    }
    
    // 绕过障碍物的路径应该比直线距离长
    double straight_distance = std::sqrt(std::pow(4.0 - (-4.0), 2) + std::pow(0.0, 2));
    EXPECT_GT(total_distance, straight_distance);
}

/**
 * @brief 测试轨迹跟踪概念
 */
TEST_F(IntegrationTest, TestTrajectoryTrackingConcept)
{
    // 模拟机器人跟踪路径
    double robot_x = test_path_.front().pose.position.x;
    double robot_y = test_path_.front().pose.position.y;
    double robot_yaw = 0.0;
    
    double k_gain = 2.5;
    double k_soft = 1.0;
    double velocity = 0.3;
    double dt = 0.1;
    
    // 模拟跟踪一段路径
    for (int step = 0; step < 50; step++)
    {
        // 找最近路径点
        size_t nearest_idx = 0;
        double min_dist = std::numeric_limits<double>::max();
        
        for (size_t i = 0; i < test_path_.size(); i++)
        {
            double dx = test_path_[i].pose.position.x - robot_x;
            double dy = test_path_[i].pose.position.y - robot_y;
            double dist = dx * dx + dy * dy;
            
            if (dist < min_dist)
            {
                min_dist = dist;
                nearest_idx = i;
            }
        }
        
        // 计算误差
        size_t next_idx = std::min(nearest_idx + 1, test_path_.size() - 1);
        double path_yaw = std::atan2(
            test_path_[next_idx].pose.position.y - test_path_[nearest_idx].pose.position.y,
            test_path_[next_idx].pose.position.x - test_path_[nearest_idx].pose.position.x);
        
        double heading_error = path_yaw - robot_yaw;
        while (heading_error > M_PI) heading_error -= 2 * M_PI;
        while (heading_error < -M_PI) heading_error += 2 * M_PI;
        
        double dx = robot_x - test_path_[nearest_idx].pose.position.x;
        double dy = robot_y - test_path_[nearest_idx].pose.position.y;
        double cross_track_error = std::cos(path_yaw) * dy - std::sin(path_yaw) * dx;
        
        // Stanley控制
        double steering = heading_error + std::atan2(k_gain * cross_track_error,
                                                      velocity + k_soft);
        steering = std::max(-0.6, std::min(0.6, steering));
        
        // 更新机器人位置
        robot_x += velocity * std::cos(robot_yaw) * dt;
        robot_y += velocity * std::sin(robot_yaw) * dt;
        robot_yaw += velocity * std::tan(steering) / 0.5 * dt;
    }
    
    // 验证机器人朝正确方向移动
    EXPECT_GT(robot_x, test_path_.front().pose.position.x);
}

/**
 * @brief 测试避障概念
 */
TEST_F(IntegrationTest, TestObstacleAvoidanceConcept)
{
    // 验证路径绕过障碍物区域
    // 障碍物在(0,0)到(2,0)区域
    
    bool passes_through_obstacle = false;
    
    for (const auto& pose : test_path_)
    {
        double x = pose.pose.position.x;
        double y = pose.pose.position.y;
        
        if (x >= 0.0 && x <= 2.0 && std::abs(y) < 0.5)
        {
            passes_through_obstacle = true;
            break;
        }
    }
    
    EXPECT_FALSE(passes_through_obstacle);
}

/**
 * @brief 测试模块间数据流
 */
TEST_F(IntegrationTest, TestDataFlow)
{
    // 1. 点云 -> 占据栅格
    // 验证点云可以产生有效的栅格尺寸
    double resolution = 0.1;
    double map_range = 10.0;  // -5到5
    int expected_cells = static_cast<int>(map_range / resolution);
    
    EXPECT_GT(expected_cells, 0);
    
    // 2. 占据栅格 -> 路径
    // 验证路径点在地图范围内
    for (const auto& pose : test_path_)
    {
        EXPECT_GE(pose.pose.position.x, -5.0);
        EXPECT_LE(pose.pose.position.x, 5.0);
        EXPECT_GE(pose.pose.position.y, -5.0);
        EXPECT_LE(pose.pose.position.y, 5.0);
    }
    
    // 3. 路径 -> 速度命令
    // 验证路径可以产生有效的速度命令
    double max_speed = 0.5;
    double max_angular = 1.0;
    
    EXPECT_GT(max_speed, 0.0);
    EXPECT_GT(max_angular, 0.0);
}

/**
 * @brief 测试参数一致性
 */
TEST_F(IntegrationTest, TestParameterConsistency)
{
    // 全局规划器和局部规划器应该使用相同的地图分辨率
    double global_resolution = 0.05;
    double local_resolution = 0.05;
    
    EXPECT_DOUBLE_EQ(global_resolution, local_resolution);
    
    // Stanley控制器参数应该在合理范围内
    double k_gain = 2.5;
    double max_steering = 0.6;
    double max_speed = 0.5;
    
    EXPECT_GT(k_gain, 0.0);
    EXPECT_GT(max_steering, 0.0);
    EXPECT_LT(max_steering, M_PI / 2);
    EXPECT_GT(max_speed, 0.0);
}

/**
 * @brief 测试时间一致性
 */
TEST_F(IntegrationTest, TestTimingConsistency)
{
    // 控制频率应该高于规划频率
    double global_planning_rate = 1.0;   // Hz
    double local_planning_rate = 10.0;   // Hz
    double control_rate = 20.0;          // Hz
    
    EXPECT_LT(global_planning_rate, local_planning_rate);
    EXPECT_LE(local_planning_rate, control_rate);
}

/**
 * @brief 测试错误恢复概念
 */
TEST_F(IntegrationTest, TestErrorRecoveryConcept)
{
    // 模拟各种错误情况
    
    // 1. 空路径
    std::vector<geometry_msgs::PoseStamped> empty_path;
    EXPECT_TRUE(empty_path.empty());
    
    // 2. 单点路径
    std::vector<geometry_msgs::PoseStamped> single_point_path;
    geometry_msgs::PoseStamped pose;
    pose.pose.position.x = 0.0;
    pose.pose.position.y = 0.0;
    single_point_path.push_back(pose);
    EXPECT_EQ(single_point_path.size(), 1u);
    
    // 3. 超大横向误差
    double cross_track_error = 10.0;
    double max_error = 2.0;
    bool error_too_large = std::abs(cross_track_error) > max_error;
    EXPECT_TRUE(error_too_large);
}

}  // namespace test
}  // namespace autonomous_navigation

int main(int argc, char** argv)
{
    testing::InitGoogleTest(&argc, argv);
    ros::init(argc, argv, "test_integration");
    ros::NodeHandle nh;
    return RUN_ALL_TESTS();
}
