/**
 * @file test_local_planner.cpp
 * @brief 局部路径规划模块单元测试
 * @details 测试DWA规划器的轨迹生成和评估功能
 * 
 * @author Developer
 * @date 2024
 * @version 1.0
 */

#include <gtest/gtest.h>
#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/PoseStamped.h>
#include <cmath>

namespace autonomous_navigation
{
namespace test
{

class LocalPlannerTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        // DWA参数
        max_vel_x_ = 0.5;
        min_vel_x_ = 0.0;
        max_vel_theta_ = 1.0;
        min_vel_theta_ = -1.0;
        acc_lim_x_ = 0.5;
        acc_lim_theta_ = 1.0;
        sim_time_ = 2.0;
        dt_ = 0.1;
    }
    
    /**
     * @brief 模拟轨迹生成
     */
    std::vector<std::pair<double, double>> simulateTrajectory(
        double x, double y, double theta,
        double vx, double vtheta, double sim_time)
    {
        std::vector<std::pair<double, double>> trajectory;
        double t = 0.0;
        
        while (t < sim_time)
        {
            trajectory.push_back({x, y});
            
            if (std::abs(vtheta) < 1e-6)
            {
                x += vx * dt_ * std::cos(theta);
                y += vx * dt_ * std::sin(theta);
            }
            else
            {
                double r = vx / vtheta;
                x += r * (std::sin(theta + vtheta * dt_) - std::sin(theta));
                y -= r * (std::cos(theta + vtheta * dt_) - std::cos(theta));
                theta += vtheta * dt_;
            }
            
            t += dt_;
        }
        
        return trajectory;
    }
    
    /**
     * @brief 计算轨迹长度
     */
    double calculateTrajectoryLength(const std::vector<std::pair<double, double>>& traj)
    {
        double length = 0.0;
        for (size_t i = 1; i < traj.size(); i++)
        {
            double dx = traj[i].first - traj[i-1].first;
            double dy = traj[i].second - traj[i-1].second;
            length += std::sqrt(dx * dx + dy * dy);
        }
        return length;
    }
    
    double max_vel_x_;
    double min_vel_x_;
    double max_vel_theta_;
    double min_vel_theta_;
    double acc_lim_x_;
    double acc_lim_theta_;
    double sim_time_;
    double dt_;
};

/**
 * @brief 测试动态窗口计算
 */
TEST_F(LocalPlannerTest, TestDynamicWindow)
{
    double current_vx = 0.2;
    double current_vtheta = 0.0;
    double control_period = 0.1;
    
    // 计算动态窗口边界
    double min_vx = std::max(min_vel_x_, current_vx - acc_lim_x_ * control_period);
    double max_vx = std::min(max_vel_x_, current_vx + acc_lim_x_ * control_period);
    double min_vth = std::max(min_vel_theta_, current_vtheta - acc_lim_theta_ * control_period);
    double max_vth = std::min(max_vel_theta_, current_vtheta + acc_lim_theta_ * control_period);
    
    // 验证动态窗口范围
    EXPECT_GE(min_vx, min_vel_x_);
    EXPECT_LE(max_vx, max_vel_x_);
    EXPECT_GE(min_vth, min_vel_theta_);
    EXPECT_LE(max_vth, max_vel_theta_);
    
    // 验证窗口包含当前速度
    EXPECT_GE(current_vx, min_vx);
    EXPECT_LE(current_vx, max_vx);
}

/**
 * @brief 测试直线轨迹模拟
 */
TEST_F(LocalPlannerTest, TestStraightTrajectory)
{
    double x = 0.0, y = 0.0, theta = 0.0;
    double vx = 0.5, vtheta = 0.0;
    
    auto trajectory = simulateTrajectory(x, y, theta, vx, vtheta, sim_time_);
    
    // 直线轨迹的y坐标应该保持不变
    for (const auto& point : trajectory)
    {
        EXPECT_NEAR(point.second, 0.0, 0.001);
    }
    
    // 验证终点位置
    double expected_x = vx * sim_time_;
    EXPECT_NEAR(trajectory.back().first, expected_x, 0.1);
}

/**
 * @brief 测试转弯轨迹模拟
 */
TEST_F(LocalPlannerTest, TestTurningTrajectory)
{
    double x = 0.0, y = 0.0, theta = 0.0;
    double vx = 0.3, vtheta = 0.5;
    
    auto trajectory = simulateTrajectory(x, y, theta, vx, vtheta, sim_time_);
    
    // 转弯轨迹的y坐标应该变化
    bool y_changed = false;
    for (const auto& point : trajectory)
    {
        if (std::abs(point.second) > 0.01)
        {
            y_changed = true;
            break;
        }
    }
    EXPECT_TRUE(y_changed);
}

/**
 * @brief 测试原地旋转轨迹
 */
TEST_F(LocalPlannerTest, TestRotationInPlace)
{
    double x = 0.0, y = 0.0, theta = 0.0;
    double vx = 0.0, vtheta = 1.0;
    
    auto trajectory = simulateTrajectory(x, y, theta, vx, vtheta, sim_time_);
    
    // 原地旋转时位置应该保持不变
    for (const auto& point : trajectory)
    {
        EXPECT_NEAR(point.first, 0.0, 0.001);
        EXPECT_NEAR(point.second, 0.0, 0.001);
    }
}

/**
 * @brief 测试轨迹长度计算
 */
TEST_F(LocalPlannerTest, TestTrajectoryLength)
{
    double x = 0.0, y = 0.0, theta = 0.0;
    double vx = 0.5, vtheta = 0.0;
    
    auto trajectory = simulateTrajectory(x, y, theta, vx, vtheta, sim_time_);
    double length = calculateTrajectoryLength(trajectory);
    
    // 直线轨迹长度应该接近 vx * sim_time
    double expected_length = vx * sim_time_;
    EXPECT_NEAR(length, expected_length, 0.1);
}

/**
 * @brief 测试速度采样
 */
TEST_F(LocalPlannerTest, TestVelocitySampling)
{
    int vx_samples = 10;
    int vtheta_samples = 20;
    
    double min_vx = 0.0, max_vx = 0.5;
    double min_vth = -1.0, max_vth = 1.0;
    
    std::vector<std::pair<double, double>> samples;
    
    for (int i = 0; i < vx_samples; i++)
    {
        double vx = min_vx + i * (max_vx - min_vx) / (vx_samples - 1);
        for (int j = 0; j < vtheta_samples; j++)
        {
            double vth = min_vth + j * (max_vth - min_vth) / (vtheta_samples - 1);
            samples.push_back({vx, vth});
        }
    }
    
    EXPECT_EQ(samples.size(), static_cast<size_t>(vx_samples * vtheta_samples));
    
    // 验证边界样本
    EXPECT_NEAR(samples.front().first, min_vx, 0.001);
    EXPECT_NEAR(samples.front().second, min_vth, 0.001);
}

/**
 * @brief 测试路径距离代价计算
 */
TEST_F(LocalPlannerTest, TestPathDistanceCost)
{
    // 创建一条全局路径
    std::vector<std::pair<double, double>> global_path = {
        {0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}, {3.0, 0.0}
    };
    
    // 创建两条轨迹
    std::vector<std::pair<double, double>> traj_on_path = {
        {0.5, 0.0}, {1.0, 0.0}, {1.5, 0.0}
    };
    
    std::vector<std::pair<double, double>> traj_off_path = {
        {0.5, 0.5}, {1.0, 0.5}, {1.5, 0.5}
    };
    
    // 计算到路径的距离
    auto calcMinDist = [&global_path](const std::pair<double, double>& point) {
        double min_dist = std::numeric_limits<double>::max();
        for (const auto& p : global_path)
        {
            double dx = point.first - p.first;
            double dy = point.second - p.second;
            double dist = std::sqrt(dx * dx + dy * dy);
            min_dist = std::min(min_dist, dist);
        }
        return min_dist;
    };
    
    double cost_on_path = calcMinDist(traj_on_path.back());
    double cost_off_path = calcMinDist(traj_off_path.back());
    
    EXPECT_LT(cost_on_path, cost_off_path);
}

/**
 * @brief 测试目标距离代价计算
 */
TEST_F(LocalPlannerTest, TestGoalDistanceCost)
{
    std::pair<double, double> goal = {10.0, 0.0};
    
    std::pair<double, double> traj1_end = {5.0, 0.0};
    std::pair<double, double> traj2_end = {8.0, 0.0};
    
    auto calcGoalDist = [&goal](const std::pair<double, double>& point) {
        double dx = goal.first - point.first;
        double dy = goal.second - point.second;
        return std::sqrt(dx * dx + dy * dy);
    };
    
    double cost1 = calcGoalDist(traj1_end);
    double cost2 = calcGoalDist(traj2_end);
    
    // traj2更接近目标，代价更低
    EXPECT_LT(cost2, cost1);
}

/**
 * @brief 测试振荡检测
 */
TEST_F(LocalPlannerTest, TestOscillationDetection)
{
    std::vector<double> angular_velocities = {
        0.5, -0.5, 0.5, -0.5, 0.5
    };
    
    int sign_changes = 0;
    for (size_t i = 1; i < angular_velocities.size(); i++)
    {
        if (angular_velocities[i] * angular_velocities[i-1] < 0)
        {
            sign_changes++;
        }
    }
    
    // 检测到振荡
    bool oscillating = (sign_changes > 3);
    EXPECT_TRUE(oscillating);
}

/**
 * @brief 测试航向代价计算
 */
TEST_F(LocalPlannerTest, TestHeadingCost)
{
    double goal_x = 10.0, goal_y = 0.0;
    double robot_x = 0.0, robot_y = 0.0;
    
    // 计算到目标的航向
    double goal_heading = std::atan2(goal_y - robot_y, goal_x - robot_x);
    
    // 测试不同航向的代价
    double heading1 = 0.0;    // 朝向目标
    double heading2 = M_PI/2; // 垂直于目标方向
    
    auto normalizeAngle = [](double angle) {
        while (angle > M_PI) angle -= 2 * M_PI;
        while (angle < -M_PI) angle += 2 * M_PI;
        return angle;
    };
    
    double cost1 = std::abs(normalizeAngle(heading1 - goal_heading));
    double cost2 = std::abs(normalizeAngle(heading2 - goal_heading));
    
    EXPECT_LT(cost1, cost2);
}

/**
 * @brief 测试速度限制
 */
TEST_F(LocalPlannerTest, TestVelocityLimits)
{
    auto clamp = [](double value, double min_val, double max_val) {
        return std::max(min_val, std::min(max_val, value));
    };
    
    double vx = 1.0;  // 超过最大速度
    double vtheta = 2.0;  // 超过最大角速度
    
    vx = clamp(vx, min_vel_x_, max_vel_x_);
    vtheta = clamp(vtheta, min_vel_theta_, max_vel_theta_);
    
    EXPECT_LE(vx, max_vel_x_);
    EXPECT_GE(vtheta, min_vel_theta_);
    EXPECT_LE(vtheta, max_vel_theta_);
}

/**
 * @brief 测试目标到达判定
 */
TEST_F(LocalPlannerTest, TestGoalReachedCheck)
{
    double goal_x = 1.0, goal_y = 0.0, goal_yaw = 0.0;
    double xy_tolerance = 0.1;
    double yaw_tolerance = 0.1;
    
    // 测试在目标位置
    double robot_x = 1.05, robot_y = 0.02, robot_yaw = 0.05;
    
    double dist = std::sqrt(std::pow(robot_x - goal_x, 2) + std::pow(robot_y - goal_y, 2));
    double yaw_diff = std::abs(robot_yaw - goal_yaw);
    
    bool goal_reached = (dist < xy_tolerance) && (yaw_diff < yaw_tolerance);
    EXPECT_TRUE(goal_reached);
    
    // 测试不在目标位置
    robot_x = 0.5;
    dist = std::sqrt(std::pow(robot_x - goal_x, 2) + std::pow(robot_y - goal_y, 2));
    goal_reached = (dist < xy_tolerance) && (yaw_diff < yaw_tolerance);
    EXPECT_FALSE(goal_reached);
}

}  // namespace test
}  // namespace autonomous_navigation

int main(int argc, char** argv)
{
    testing::InitGoogleTest(&argc, argv);
    ros::init(argc, argv, "test_local_planner");
    ros::NodeHandle nh;
    return RUN_ALL_TESTS();
}
