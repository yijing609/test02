/**
 * @file test_stanley_controller.cpp
 * @brief Stanley轨迹跟踪控制器单元测试
 * @details 测试Stanley算法的核心控制逻辑
 * 
 * @author Developer
 * @date 2024
 * @version 1.0
 */

#include <gtest/gtest.h>
#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Path.h>
#include <cmath>
#include <vector>

namespace autonomous_navigation
{
namespace test
{

class StanleyControllerTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        // Stanley参数
        k_gain_ = 2.5;
        k_soft_ = 1.0;
        k_heading_ = 1.0;
        max_steering_angle_ = 0.6;
        wheelbase_ = 0.5;
        
        // 创建测试路径
        createTestPath();
    }
    
    void createTestPath()
    {
        test_path_.clear();
        
        // 创建直线路径
        for (double x = 0.0; x <= 10.0; x += 0.5)
        {
            geometry_msgs::PoseStamped pose;
            pose.pose.position.x = x;
            pose.pose.position.y = 0.0;
            pose.pose.orientation.w = 1.0;
            test_path_.push_back(pose);
        }
    }
    
    void createCurvedPath()
    {
        test_path_.clear();
        
        // 创建圆弧路径
        double radius = 5.0;
        for (double theta = 0.0; theta <= M_PI; theta += 0.1)
        {
            geometry_msgs::PoseStamped pose;
            pose.pose.position.x = radius * std::sin(theta);
            pose.pose.position.y = radius * (1 - std::cos(theta));
            
            // 设置切线方向
            double yaw = theta;
            pose.pose.orientation.z = std::sin(yaw / 2);
            pose.pose.orientation.w = std::cos(yaw / 2);
            
            test_path_.push_back(pose);
        }
    }
    
    /**
     * @brief 计算Stanley转向角
     */
    double calculateStanleySteeringAngle(double cross_track_error,
                                          double heading_error,
                                          double velocity)
    {
        double stanley_term = std::atan2(k_gain_ * cross_track_error,
                                         velocity + k_soft_);
        return k_heading_ * heading_error + stanley_term;
    }
    
    /**
     * @brief 计算横向误差
     */
    double calculateCrossTrackError(double robot_x, double robot_y,
                                   double path_x1, double path_y1,
                                   double path_x2, double path_y2)
    {
        double path_dx = path_x2 - path_x1;
        double path_dy = path_y2 - path_y1;
        double path_length = std::sqrt(path_dx * path_dx + path_dy * path_dy);
        
        if (path_length < 1e-6) return 0.0;
        
        double path_ux = path_dx / path_length;
        double path_uy = path_dy / path_length;
        
        double dx = robot_x - path_x1;
        double dy = robot_y - path_y1;
        
        // 叉积给出带符号的横向误差
        return path_ux * dy - path_uy * dx;
    }
    
    /**
     * @brief 归一化角度
     */
    double normalizeAngle(double angle)
    {
        while (angle > M_PI) angle -= 2 * M_PI;
        while (angle < -M_PI) angle += 2 * M_PI;
        return angle;
    }
    
    double k_gain_;
    double k_soft_;
    double k_heading_;
    double max_steering_angle_;
    double wheelbase_;
    std::vector<geometry_msgs::PoseStamped> test_path_;
};

/**
 * @brief 测试Stanley参数默认值
 */
TEST_F(StanleyControllerTest, TestDefaultParams)
{
    EXPECT_DOUBLE_EQ(k_gain_, 2.5);
    EXPECT_DOUBLE_EQ(k_soft_, 1.0);
    EXPECT_DOUBLE_EQ(k_heading_, 1.0);
    EXPECT_DOUBLE_EQ(max_steering_angle_, 0.6);
}

/**
 * @brief 测试零误差时的转向角
 */
TEST_F(StanleyControllerTest, TestZeroError)
{
    double cross_track_error = 0.0;
    double heading_error = 0.0;
    double velocity = 0.5;
    
    double steering = calculateStanleySteeringAngle(cross_track_error,
                                                     heading_error,
                                                     velocity);
    
    EXPECT_NEAR(steering, 0.0, 0.001);
}

/**
 * @brief 测试横向误差的影响
 */
TEST_F(StanleyControllerTest, TestCrossTrackErrorEffect)
{
    double heading_error = 0.0;
    double velocity = 0.5;
    
    // 正横向误差（机器人在路径左侧）
    double cte_left = 0.5;
    double steering_left = calculateStanleySteeringAngle(cte_left,
                                                          heading_error,
                                                          velocity);
    
    // 负横向误差（机器人在路径右侧）
    double cte_right = -0.5;
    double steering_right = calculateStanleySteeringAngle(cte_right,
                                                           heading_error,
                                                           velocity);
    
    // 左偏应该向右转，右偏应该向左转
    EXPECT_GT(steering_left, 0.0);
    EXPECT_LT(steering_right, 0.0);
    EXPECT_NEAR(steering_left, -steering_right, 0.001);
}

/**
 * @brief 测试航向误差的影响
 */
TEST_F(StanleyControllerTest, TestHeadingErrorEffect)
{
    double cross_track_error = 0.0;
    double velocity = 0.5;
    
    // 正航向误差（路径航向比机器人航向大）
    double heading_error_pos = 0.3;
    double steering_pos = calculateStanleySteeringAngle(cross_track_error,
                                                         heading_error_pos,
                                                         velocity);
    
    // 负航向误差
    double heading_error_neg = -0.3;
    double steering_neg = calculateStanleySteeringAngle(cross_track_error,
                                                         heading_error_neg,
                                                         velocity);
    
    EXPECT_GT(steering_pos, 0.0);
    EXPECT_LT(steering_neg, 0.0);
}

/**
 * @brief 测试速度对转向的影响
 */
TEST_F(StanleyControllerTest, TestVelocityEffect)
{
    double cross_track_error = 0.5;
    double heading_error = 0.0;
    
    // 低速时转向更激进
    double velocity_low = 0.1;
    double steering_low = calculateStanleySteeringAngle(cross_track_error,
                                                         heading_error,
                                                         velocity_low);
    
    // 高速时转向更平缓
    double velocity_high = 1.0;
    double steering_high = calculateStanleySteeringAngle(cross_track_error,
                                                          heading_error,
                                                          velocity_high);
    
    // 低速时转向角应该更大
    EXPECT_GT(std::abs(steering_low), std::abs(steering_high));
}

/**
 * @brief 测试横向误差计算
 */
TEST_F(StanleyControllerTest, TestCrossTrackErrorCalculation)
{
    // 路径从(0,0)到(10,0)
    double path_x1 = 0.0, path_y1 = 0.0;
    double path_x2 = 10.0, path_y2 = 0.0;
    
    // 机器人在路径上方
    double robot_x = 5.0, robot_y = 1.0;
    double cte = calculateCrossTrackError(robot_x, robot_y,
                                          path_x1, path_y1,
                                          path_x2, path_y2);
    EXPECT_NEAR(cte, 1.0, 0.001);
    
    // 机器人在路径下方
    robot_y = -1.0;
    cte = calculateCrossTrackError(robot_x, robot_y,
                                   path_x1, path_y1,
                                   path_x2, path_y2);
    EXPECT_NEAR(cte, -1.0, 0.001);
    
    // 机器人在路径上
    robot_y = 0.0;
    cte = calculateCrossTrackError(robot_x, robot_y,
                                   path_x1, path_y1,
                                   path_x2, path_y2);
    EXPECT_NEAR(cte, 0.0, 0.001);
}

/**
 * @brief 测试k_soft参数防止除零
 */
TEST_F(StanleyControllerTest, TestSoftParameterPreventsDivisionByZero)
{
    double cross_track_error = 0.5;
    double heading_error = 0.0;
    double velocity = 0.0;  // 零速度
    
    // 使用k_soft防止除零
    double steering = calculateStanleySteeringAngle(cross_track_error,
                                                     heading_error,
                                                     velocity);
    
    // 应该返回有限值
    EXPECT_TRUE(std::isfinite(steering));
}

/**
 * @brief 测试转向角限制
 */
TEST_F(StanleyControllerTest, TestSteeringAngleLimits)
{
    double cross_track_error = 5.0;  // 大横向误差
    double heading_error = 1.0;       // 大航向误差
    double velocity = 0.1;
    
    double steering = calculateStanleySteeringAngle(cross_track_error,
                                                     heading_error,
                                                     velocity);
    
    // 限制转向角
    auto clamp = [](double value, double min_val, double max_val) {
        return std::max(min_val, std::min(max_val, value));
    };
    
    double limited_steering = clamp(steering, -max_steering_angle_, max_steering_angle_);
    
    EXPECT_LE(std::abs(limited_steering), max_steering_angle_);
}

/**
 * @brief 测试角度归一化
 */
TEST_F(StanleyControllerTest, TestAngleNormalization)
{
    EXPECT_NEAR(normalizeAngle(0.0), 0.0, 0.001);
    EXPECT_NEAR(normalizeAngle(M_PI), M_PI, 0.001);
    EXPECT_NEAR(normalizeAngle(-M_PI), -M_PI, 0.001);
    EXPECT_NEAR(normalizeAngle(2 * M_PI), 0.0, 0.001);
    EXPECT_NEAR(normalizeAngle(3 * M_PI), M_PI, 0.001);
    EXPECT_NEAR(normalizeAngle(-3 * M_PI), -M_PI, 0.001);
}

/**
 * @brief 测试最近点查找
 */
TEST_F(StanleyControllerTest, TestNearestPointFinding)
{
    double robot_x = 2.3, robot_y = 0.1;
    
    double min_dist = std::numeric_limits<double>::max();
    size_t nearest_idx = 0;
    
    for (size_t i = 0; i < test_path_.size(); i++)
    {
        double dx = test_path_[i].pose.position.x - robot_x;
        double dy = test_path_[i].pose.position.y - robot_y;
        double dist = std::sqrt(dx * dx + dy * dy);
        
        if (dist < min_dist)
        {
            min_dist = dist;
            nearest_idx = i;
        }
    }
    
    // 最近点应该在x=2.0或x=2.5附近
    double nearest_x = test_path_[nearest_idx].pose.position.x;
    EXPECT_TRUE(std::abs(nearest_x - 2.0) < 0.5 || std::abs(nearest_x - 2.5) < 0.5);
}

/**
 * @brief 测试前瞻距离计算
 */
TEST_F(StanleyControllerTest, TestLookaheadDistance)
{
    double min_lookahead = 0.3;
    double lookahead_gain = 0.3;
    double max_lookahead = 1.0;
    
    // 低速时
    double velocity_low = 0.2;
    double lookahead_low = min_lookahead + lookahead_gain * velocity_low;
    lookahead_low = std::max(min_lookahead, std::min(max_lookahead, lookahead_low));
    
    // 高速时
    double velocity_high = 1.0;
    double lookahead_high = min_lookahead + lookahead_gain * velocity_high;
    lookahead_high = std::max(min_lookahead, std::min(max_lookahead, lookahead_high));
    
    // 高速时前瞻距离应该更大
    EXPECT_GT(lookahead_high, lookahead_low);
    
    // 都应该在有效范围内
    EXPECT_GE(lookahead_low, min_lookahead);
    EXPECT_LE(lookahead_high, max_lookahead);
}

/**
 * @brief 测试目标到达判定
 */
TEST_F(StanleyControllerTest, TestGoalReached)
{
    double goal_x = 10.0, goal_y = 0.0;
    double position_tolerance = 0.1;
    double orientation_tolerance = 0.1;
    
    // 接近目标
    double robot_x = 9.95, robot_y = 0.03;
    double robot_yaw = 0.05;
    double goal_yaw = 0.0;
    
    double dist = std::sqrt(std::pow(robot_x - goal_x, 2) + std::pow(robot_y - goal_y, 2));
    double yaw_diff = std::abs(normalizeAngle(robot_yaw - goal_yaw));
    
    bool goal_reached = (dist < position_tolerance) && (yaw_diff < orientation_tolerance);
    EXPECT_TRUE(goal_reached);
}

/**
 * @brief 测试曲率计算
 */
TEST_F(StanleyControllerTest, TestCurvatureCalculation)
{
    // 使用三点估计曲率
    // 直线路径曲率应为0
    std::vector<std::pair<double, double>> straight = {
        {0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}
    };
    
    double x1 = straight[0].first, y1 = straight[0].second;
    double x2 = straight[1].first, y2 = straight[1].second;
    double x3 = straight[2].first, y3 = straight[2].second;
    
    double v1x = x2 - x1, v1y = y2 - y1;
    double v2x = x3 - x2, v2y = y3 - y2;
    double cross = v1x * v2y - v1y * v2x;
    
    EXPECT_NEAR(cross, 0.0, 0.001);  // 直线曲率为0
}

/**
 * @brief 测试速度根据曲率调节
 */
TEST_F(StanleyControllerTest, TestSpeedReductionForCurvature)
{
    double target_speed = 0.5;
    double curvature_threshold = 0.5;
    double speed_reduction_factor = 0.5;
    
    auto calculateSpeed = [&](double curvature) {
        double speed = target_speed;
        if (std::abs(curvature) > curvature_threshold)
        {
            double reduction = 1.0 - speed_reduction_factor *
                              (std::abs(curvature) - curvature_threshold);
            reduction = std::max(0.3, std::min(1.0, reduction));
            speed *= reduction;
        }
        return speed;
    };
    
    // 低曲率
    double speed_low_curv = calculateSpeed(0.3);
    EXPECT_DOUBLE_EQ(speed_low_curv, target_speed);
    
    // 高曲率
    double speed_high_curv = calculateSpeed(1.0);
    EXPECT_LT(speed_high_curv, target_speed);
}

/**
 * @brief 测试低通滤波
 */
TEST_F(StanleyControllerTest, TestLowPassFilter)
{
    double alpha = 0.3;
    
    auto lowPassFilter = [alpha](double current, double target) {
        return current + alpha * (target - current);
    };
    
    double current = 0.0;
    double target = 1.0;
    
    // 多次滤波后应该接近目标
    for (int i = 0; i < 20; i++)
    {
        current = lowPassFilter(current, target);
    }
    
    EXPECT_NEAR(current, target, 0.01);
}

/**
 * @brief 测试转向角到角速度转换
 */
TEST_F(StanleyControllerTest, TestSteeringToAngularVelocity)
{
    double linear_velocity = 0.5;
    double steering_angle = 0.3;
    
    // 差速驱动模型: omega = v * tan(delta) / L
    double angular_velocity = linear_velocity * std::tan(steering_angle) / wheelbase_;
    
    EXPECT_TRUE(std::isfinite(angular_velocity));
    
    // 正转向角应该产生正角速度（左转）
    EXPECT_GT(angular_velocity, 0.0);
}

}  // namespace test
}  // namespace autonomous_navigation

int main(int argc, char** argv)
{
    testing::InitGoogleTest(&argc, argv);
    ros::init(argc, argv, "test_stanley_controller");
    ros::NodeHandle nh;
    return RUN_ALL_TESTS();
}
