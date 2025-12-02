/**
 * @file global_planner_interface.h
 * @brief 全局路径规划器接口定义
 * @details 定义全局路径规划器的抽象基类
 * 
 * @author Developer
 * @date 2024
 * @version 1.0
 */

#ifndef AUTONOMOUS_NAVIGATION_GLOBAL_PLANNER_INTERFACE_H
#define AUTONOMOUS_NAVIGATION_GLOBAL_PLANNER_INTERFACE_H

#include <ros/ros.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseStamped.h>
#include <costmap_2d/costmap_2d.h>
#include <costmap_2d/costmap_2d_ros.h>
#include <nav_core/base_global_planner.h>

#include <string>
#include <vector>
#include <memory>

namespace autonomous_navigation
{

/**
 * @brief 规划结果枚举
 */
enum class PlanningResult
{
    SUCCESS = 0,          ///< 规划成功
    START_INVALID = 1,    ///< 起点无效
    GOAL_INVALID = 2,     ///< 目标点无效
    PATH_NOT_FOUND = 3,   ///< 找不到路径
    TIMEOUT = 4,          ///< 规划超时
    CANCELLED = 5,        ///< 规划被取消
    ERROR = 6             ///< 其他错误
};

/**
 * @brief 规划器统计信息
 */
struct PlannerStats
{
    double planning_time;       ///< 规划耗时(秒)
    int nodes_expanded;         ///< 扩展的节点数
    int path_length;            ///< 路径点数
    double path_cost;           ///< 路径代价
    double path_distance;       ///< 路径距离(米)
    
    PlannerStats()
        : planning_time(0.0)
        , nodes_expanded(0)
        , path_length(0)
        , path_cost(0.0)
        , path_distance(0.0)
    {}
};

/**
 * @brief 全局路径规划器抽象基类
 */
class GlobalPlannerInterface : public nav_core::BaseGlobalPlanner
{
public:
    /**
     * @brief 默认构造函数
     */
    GlobalPlannerInterface() : initialized_(false) {}
    
    /**
     * @brief 虚析构函数
     */
    virtual ~GlobalPlannerInterface() {}
    
    /**
     * @brief 初始化规划器
     * @param name 规划器名称
     * @param costmap_ros 代价地图ROS封装
     */
    virtual void initialize(std::string name,
                           costmap_2d::Costmap2DROS* costmap_ros) override = 0;
    
    /**
     * @brief 规划全局路径
     * @param start 起点
     * @param goal 目标点
     * @param plan 输出路径
     * @return 是否规划成功
     */
    virtual bool makePlan(const geometry_msgs::PoseStamped& start,
                         const geometry_msgs::PoseStamped& goal,
                         std::vector<geometry_msgs::PoseStamped>& plan) override = 0;
    
    /**
     * @brief 规划全局路径（带代价）
     * @param start 起点
     * @param goal 目标点
     * @param plan 输出路径
     * @param cost 输出路径代价
     * @return 是否规划成功
     */
    virtual bool makePlan(const geometry_msgs::PoseStamped& start,
                         const geometry_msgs::PoseStamped& goal,
                         std::vector<geometry_msgs::PoseStamped>& plan,
                         double& cost)
    {
        bool success = makePlan(start, goal, plan);
        cost = success ? stats_.path_cost : 0.0;
        return success;
    }
    
    /**
     * @brief 获取算法名称
     * @return 算法名称
     */
    virtual std::string getAlgorithmName() const = 0;
    
    /**
     * @brief 获取规划统计信息
     * @return 统计信息
     */
    virtual PlannerStats getStats() const { return stats_; }
    
    /**
     * @brief 取消当前规划
     */
    virtual void cancel() { cancelled_ = true; }
    
    /**
     * @brief 检查是否已初始化
     * @return 是否已初始化
     */
    bool isInitialized() const { return initialized_; }

protected:
    bool initialized_;          ///< 是否已初始化
    bool cancelled_;            ///< 是否已取消
    PlannerStats stats_;        ///< 规划统计
    std::string name_;          ///< 规划器名称
    
    costmap_2d::Costmap2DROS* costmap_ros_;  ///< 代价地图ROS封装
    costmap_2d::Costmap2D* costmap_;          ///< 代价地图
};

}  // namespace autonomous_navigation

#endif  // AUTONOMOUS_NAVIGATION_GLOBAL_PLANNER_INTERFACE_H
