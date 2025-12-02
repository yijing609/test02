/**
 * @file dwa_planner.h
 * @brief DWA局部路径规划器头文件
 * @details 实现Dynamic Window Approach局部路径规划
 * 
 * @author Developer
 * @date 2024
 * @version 1.0
 */

#ifndef AUTONOMOUS_NAVIGATION_DWA_PLANNER_H
#define AUTONOMOUS_NAVIGATION_DWA_PLANNER_H

#include "autonomous_navigation/path_planner/local_planner/local_planner_interface.h"
#include <dynamic_reconfigure/server.h>
#include <autonomous_navigation/LocalPlannerConfig.h>
#include <visualization_msgs/MarkerArray.h>

#include <mutex>
#include <atomic>

namespace autonomous_navigation
{

/**
 * @brief 轨迹结构体
 */
struct Trajectory
{
    double linear_vel;        ///< 线速度
    double angular_vel;       ///< 角速度
    double cost;              ///< 总代价
    double path_dist_cost;    ///< 路径距离代价
    double goal_dist_cost;    ///< 目标距离代价
    double obstacle_cost;     ///< 障碍物代价
    double heading_cost;      ///< 航向代价
    std::vector<geometry_msgs::Point> points;  ///< 轨迹点
    
    Trajectory()
        : linear_vel(0.0)
        , angular_vel(0.0)
        , cost(std::numeric_limits<double>::max())
        , path_dist_cost(0.0)
        , goal_dist_cost(0.0)
        , obstacle_cost(0.0)
        , heading_cost(0.0)
    {}
};

/**
 * @brief DWA局部路径规划器
 * @details 实现nav_core::BaseLocalPlanner接口，可作为move_base插件使用
 */
class DWALocalPlanner : public LocalPlannerInterface
{
public:
    /**
     * @brief 默认构造函数
     */
    DWALocalPlanner();
    
    /**
     * @brief 析构函数
     */
    ~DWALocalPlanner() override;
    
    /**
     * @brief 初始化规划器
     * @param name 规划器名称
     * @param tf TF缓冲区
     * @param costmap_ros 代价地图ROS封装
     */
    void initialize(std::string name,
                   tf2_ros::Buffer* tf,
                   costmap_2d::Costmap2DROS* costmap_ros) override;
    
    /**
     * @brief 设置全局规划路径
     * @param plan 全局路径
     * @return 是否设置成功
     */
    bool setPlan(const std::vector<geometry_msgs::PoseStamped>& plan) override;
    
    /**
     * @brief 计算速度命令
     * @param cmd_vel 输出速度命令
     * @return 是否计算成功
     */
    bool computeVelocityCommands(geometry_msgs::Twist& cmd_vel) override;
    
    /**
     * @brief 检查是否到达目标
     * @return 是否到达目标
     */
    bool isGoalReached() override;
    
    /**
     * @brief 获取算法名称
     * @return "DWA"
     */
    std::string getAlgorithmName() const override { return "DWA"; }

private:
    /**
     * @brief 获取当前机器人位姿
     * @param pose 输出位姿
     * @return 是否成功
     */
    bool getCurrentPose(geometry_msgs::PoseStamped& pose);
    
    /**
     * @brief 生成轨迹样本
     * @param current_pose 当前位姿
     * @param current_vel 当前速度
     * @param trajectories 输出轨迹集
     */
    void generateTrajectories(const geometry_msgs::PoseStamped& current_pose,
                             const geometry_msgs::Twist& current_vel,
                             std::vector<Trajectory>& trajectories);
    
    /**
     * @brief 模拟轨迹
     * @param x 起始X
     * @param y 起始Y
     * @param theta 起始角度
     * @param vx 线速度
     * @param vtheta 角速度
     * @param trajectory 输出轨迹
     */
    void simulateTrajectory(double x, double y, double theta,
                           double vx, double vtheta,
                           Trajectory& trajectory);
    
    /**
     * @brief 评估轨迹代价
     * @param trajectory 轨迹
     * @param current_pose 当前位姿
     */
    void evaluateTrajectory(Trajectory& trajectory,
                           const geometry_msgs::PoseStamped& current_pose);
    
    /**
     * @brief 计算路径距离代价
     * @param trajectory 轨迹
     * @return 代价值
     */
    double calculatePathDistanceCost(const Trajectory& trajectory);
    
    /**
     * @brief 计算目标距离代价
     * @param trajectory 轨迹
     * @return 代价值
     */
    double calculateGoalDistanceCost(const Trajectory& trajectory);
    
    /**
     * @brief 计算障碍物代价
     * @param trajectory 轨迹
     * @return 代价值
     */
    double calculateObstacleCost(const Trajectory& trajectory);
    
    /**
     * @brief 计算航向代价
     * @param trajectory 轨迹
     * @param goal_pose 目标位姿
     * @return 代价值
     */
    double calculateHeadingCost(const Trajectory& trajectory,
                               const geometry_msgs::PoseStamped& goal_pose);
    
    /**
     * @brief 检查是否发生振荡
     * @param cmd_vel 当前速度命令
     * @return 是否振荡
     */
    bool checkOscillation(const geometry_msgs::Twist& cmd_vel);
    
    /**
     * @brief 更新当前速度
     * @param cmd_vel 速度命令
     */
    void updateCurrentVelocity(const geometry_msgs::Twist& cmd_vel);
    
    /**
     * @brief 发布可视化
     * @param trajectories 轨迹集
     * @param best_trajectory 最佳轨迹
     */
    void publishVisualization(const std::vector<Trajectory>& trajectories,
                             const Trajectory& best_trajectory);
    
    /**
     * @brief 动态参数回调
     * @param config 配置
     * @param level 级别
     */
    void dynamicReconfigureCallback(LocalPlannerConfig& config, uint32_t level);
    
    /**
     * @brief 归一化角度到[-pi, pi]
     * @param angle 输入角度
     * @return 归一化后的角度
     */
    double normalizeAngle(double angle);
    
    /**
     * @brief 从四元数获取yaw角
     * @param q 四元数
     * @return yaw角
     */
    double getYaw(const geometry_msgs::Quaternion& q);

private:
    // 参数
    double max_vel_x_;            ///< 最大线速度
    double min_vel_x_;            ///< 最小线速度
    double max_vel_theta_;        ///< 最大角速度
    double min_vel_theta_;        ///< 最小角速度
    double acc_lim_x_;            ///< 线加速度限制
    double acc_lim_theta_;        ///< 角加速度限制
    int vx_samples_;              ///< 线速度采样数
    int vtheta_samples_;          ///< 角速度采样数
    double sim_time_;             ///< 模拟时间
    double sim_granularity_;      ///< 模拟粒度
    double path_distance_bias_;   ///< 路径距离权重
    double goal_distance_bias_;   ///< 目标距离权重
    double occdist_scale_;        ///< 障碍物距离权重
    bool heading_scoring_;        ///< 是否启用航向评分
    double heading_scoring_timestep_; ///< 航向评分时间步
    double xy_goal_tolerance_;    ///< XY目标容差
    double yaw_goal_tolerance_;   ///< 航向目标容差
    double forward_point_distance_; ///< 前瞻点距离
    double oscillation_reset_dist_; ///< 振荡重置距离
    double oscillation_reset_angle_; ///< 振荡重置角度
    bool use_dynamic_obstacles_;  ///< 是否考虑动态障碍物
    double dynamic_obstacle_inflation_; ///< 动态障碍物膨胀系数
    
    // 全局路径
    std::vector<geometry_msgs::PoseStamped> global_plan_;
    geometry_msgs::PoseStamped goal_pose_;
    
    // 当前状态
    geometry_msgs::Twist current_vel_;
    geometry_msgs::PoseStamped last_pose_;
    std::atomic<bool> goal_reached_;
    
    // 振荡检测
    std::vector<geometry_msgs::Twist> velocity_history_;
    ros::Time oscillation_reset_time_;
    
    // 动态参数服务器
    std::shared_ptr<dynamic_reconfigure::Server<LocalPlannerConfig>> dyn_reconf_server_;
    
    // 可视化发布者
    ros::Publisher trajectory_pub_;
    ros::Publisher local_path_pub_;
    
    // 线程安全
    std::mutex plan_mutex_;
    std::mutex vel_mutex_;
    
    // 帧ID
    std::string global_frame_;
    std::string robot_frame_;
    
    // 控制周期
    double control_period_;
};

}  // namespace autonomous_navigation

#endif  // AUTONOMOUS_NAVIGATION_DWA_PLANNER_H
