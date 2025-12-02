/**
 * @file local_planner_interface.h
 * @brief 局部路径规划器接口定义
 * @details 定义局部路径规划器的抽象基类
 * 
 * @author Developer
 * @date 2024
 * @version 1.0
 */

#ifndef AUTONOMOUS_NAVIGATION_LOCAL_PLANNER_INTERFACE_H
#define AUTONOMOUS_NAVIGATION_LOCAL_PLANNER_INTERFACE_H

#include <ros/ros.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <costmap_2d/costmap_2d.h>
#include <costmap_2d/costmap_2d_ros.h>
#include <nav_core/base_local_planner.h>
#include <tf2_ros/buffer.h>

#include <string>
#include <vector>
#include <memory>

namespace autonomous_navigation
{

/**
 * @brief 局部规划器统计信息
 */
struct LocalPlannerStats
{
    double compute_time;          ///< 计算耗时(秒)
    double linear_velocity;       ///< 当前线速度(m/s)
    double angular_velocity;      ///< 当前角速度(rad/s)
    double distance_to_goal;      ///< 到目标的距离(米)
    double heading_error;         ///< 航向误差(弧度)
    int current_waypoint;         ///< 当前跟踪的路径点索引
    bool goal_reached;            ///< 是否到达目标
    bool oscillating;             ///< 是否发生振荡
    
    LocalPlannerStats()
        : compute_time(0.0)
        , linear_velocity(0.0)
        , angular_velocity(0.0)
        , distance_to_goal(0.0)
        , heading_error(0.0)
        , current_waypoint(0)
        , goal_reached(false)
        , oscillating(false)
    {}
};

/**
 * @brief 局部路径规划器抽象基类
 */
class LocalPlannerInterface : public nav_core::BaseLocalPlanner
{
public:
    /**
     * @brief 默认构造函数
     */
    LocalPlannerInterface() : initialized_(false) {}
    
    /**
     * @brief 虚析构函数
     */
    virtual ~LocalPlannerInterface() {}
    
    /**
     * @brief 初始化规划器
     * @param name 规划器名称
     * @param tf TF缓冲区
     * @param costmap_ros 代价地图ROS封装
     */
    virtual void initialize(std::string name,
                           tf2_ros::Buffer* tf,
                           costmap_2d::Costmap2DROS* costmap_ros) override = 0;
    
    /**
     * @brief 设置全局规划路径
     * @param plan 全局路径
     * @return 是否设置成功
     */
    virtual bool setPlan(const std::vector<geometry_msgs::PoseStamped>& plan) override = 0;
    
    /**
     * @brief 计算速度命令
     * @param cmd_vel 输出速度命令
     * @return 是否计算成功
     */
    virtual bool computeVelocityCommands(geometry_msgs::Twist& cmd_vel) override = 0;
    
    /**
     * @brief 检查是否到达目标
     * @return 是否到达目标
     */
    virtual bool isGoalReached() override = 0;
    
    /**
     * @brief 获取算法名称
     * @return 算法名称
     */
    virtual std::string getAlgorithmName() const = 0;
    
    /**
     * @brief 获取规划统计信息
     * @return 统计信息
     */
    virtual LocalPlannerStats getStats() const { return stats_; }
    
    /**
     * @brief 检查是否已初始化
     * @return 是否已初始化
     */
    bool isInitialized() const { return initialized_; }

protected:
    bool initialized_;              ///< 是否已初始化
    LocalPlannerStats stats_;       ///< 规划统计
    std::string name_;              ///< 规划器名称
    
    tf2_ros::Buffer* tf_;                     ///< TF缓冲区
    costmap_2d::Costmap2DROS* costmap_ros_;   ///< 代价地图ROS封装
    costmap_2d::Costmap2D* costmap_;          ///< 代价地图
};

}  // namespace autonomous_navigation

#endif  // AUTONOMOUS_NAVIGATION_LOCAL_PLANNER_INTERFACE_H
