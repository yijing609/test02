/**
 * @file dwa_planner.cpp
 * @brief DWA局部路径规划器实现
 * @details 实现Dynamic Window Approach局部路径规划
 * 
 * @author Developer
 * @date 2024
 * @version 1.0
 */

#include "autonomous_navigation/path_planner/local_planner/dwa_planner.h"
#include <pluginlib/class_list_macros.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <chrono>
#include <cmath>
#include <algorithm>

// 注册插件
PLUGINLIB_EXPORT_CLASS(autonomous_navigation::DWALocalPlanner, nav_core::BaseLocalPlanner)

namespace autonomous_navigation
{

DWALocalPlanner::DWALocalPlanner()
    : LocalPlannerInterface()
    , max_vel_x_(0.5)
    , min_vel_x_(0.0)
    , max_vel_theta_(1.0)
    , min_vel_theta_(-1.0)
    , acc_lim_x_(0.5)
    , acc_lim_theta_(1.0)
    , vx_samples_(20)
    , vtheta_samples_(40)
    , sim_time_(2.0)
    , sim_granularity_(0.025)
    , path_distance_bias_(32.0)
    , goal_distance_bias_(24.0)
    , occdist_scale_(0.01)
    , heading_scoring_(true)
    , heading_scoring_timestep_(0.8)
    , xy_goal_tolerance_(0.1)
    , yaw_goal_tolerance_(0.1)
    , forward_point_distance_(0.325)
    , oscillation_reset_dist_(0.05)
    , oscillation_reset_angle_(0.2)
    , use_dynamic_obstacles_(true)
    , dynamic_obstacle_inflation_(1.5)
    , goal_reached_(false)
    , control_period_(0.05)
{
}

DWALocalPlanner::~DWALocalPlanner()
{
}

void DWALocalPlanner::initialize(std::string name,
                                 tf2_ros::Buffer* tf,
                                 costmap_2d::Costmap2DROS* costmap_ros)
{
    if (initialized_)
    {
        ROS_WARN("[DWAPlanner] Already initialized");
        return;
    }
    
    name_ = name;
    tf_ = tf;
    costmap_ros_ = costmap_ros;
    costmap_ = costmap_ros_->getCostmap();
    
    global_frame_ = costmap_ros_->getGlobalFrameID();
    robot_frame_ = costmap_ros_->getBaseFrameID();
    
    ros::NodeHandle private_nh("~/" + name);
    ros::NodeHandle nh;
    
    // 加载参数
    private_nh.param("max_vel_x", max_vel_x_, 0.5);
    private_nh.param("min_vel_x", min_vel_x_, 0.0);
    private_nh.param("max_vel_theta", max_vel_theta_, 1.0);
    private_nh.param("min_vel_theta", min_vel_theta_, -1.0);
    private_nh.param("acc_lim_x", acc_lim_x_, 0.5);
    private_nh.param("acc_lim_theta", acc_lim_theta_, 1.0);
    private_nh.param("vx_samples", vx_samples_, 20);
    private_nh.param("vtheta_samples", vtheta_samples_, 40);
    private_nh.param("sim_time", sim_time_, 2.0);
    private_nh.param("sim_granularity", sim_granularity_, 0.025);
    private_nh.param("path_distance_bias", path_distance_bias_, 32.0);
    private_nh.param("goal_distance_bias", goal_distance_bias_, 24.0);
    private_nh.param("occdist_scale", occdist_scale_, 0.01);
    private_nh.param("heading_scoring", heading_scoring_, true);
    private_nh.param("heading_scoring_timestep", heading_scoring_timestep_, 0.8);
    private_nh.param("xy_goal_tolerance", xy_goal_tolerance_, 0.1);
    private_nh.param("yaw_goal_tolerance", yaw_goal_tolerance_, 0.1);
    private_nh.param("forward_point_distance", forward_point_distance_, 0.325);
    private_nh.param("oscillation_reset_dist", oscillation_reset_dist_, 0.05);
    private_nh.param("oscillation_reset_angle", oscillation_reset_angle_, 0.2);
    private_nh.param("use_dynamic_obstacles", use_dynamic_obstacles_, true);
    private_nh.param("dynamic_obstacle_inflation", dynamic_obstacle_inflation_, 1.5);
    private_nh.param("control_period", control_period_, 0.05);
    
    // 初始化动态参数服务器
    dyn_reconf_server_ = std::make_shared<dynamic_reconfigure::Server<LocalPlannerConfig>>(
        private_nh);
    dyn_reconf_server_->setCallback(
        boost::bind(&DWALocalPlanner::dynamicReconfigureCallback, this, _1, _2));
    
    // 初始化发布者
    trajectory_pub_ = nh.advertise<visualization_msgs::MarkerArray>(
        name + "/trajectories", 1);
    local_path_pub_ = nh.advertise<nav_msgs::Path>(
        name + "/local_path", 1);
    
    initialized_ = true;
    goal_reached_ = false;
    oscillation_reset_time_ = ros::Time::now();
    
    ROS_INFO("[DWAPlanner] Initialized with name: %s", name.c_str());
}

bool DWALocalPlanner::setPlan(const std::vector<geometry_msgs::PoseStamped>& plan)
{
    if (!initialized_)
    {
        ROS_ERROR("[DWAPlanner] Not initialized");
        return false;
    }
    
    if (plan.empty())
    {
        ROS_WARN("[DWAPlanner] Received empty plan");
        return false;
    }
    
    std::lock_guard<std::mutex> lock(plan_mutex_);
    global_plan_ = plan;
    goal_pose_ = plan.back();
    goal_reached_ = false;
    
    ROS_INFO("[DWAPlanner] Received new plan with %lu waypoints", plan.size());
    
    return true;
}

bool DWALocalPlanner::computeVelocityCommands(geometry_msgs::Twist& cmd_vel)
{
    if (!initialized_)
    {
        ROS_ERROR("[DWAPlanner] Not initialized");
        return false;
    }
    
    auto start_time = std::chrono::high_resolution_clock::now();
    
    // 获取当前位姿
    geometry_msgs::PoseStamped current_pose;
    if (!getCurrentPose(current_pose))
    {
        ROS_ERROR("[DWAPlanner] Failed to get current pose");
        return false;
    }
    
    // 检查是否到达目标
    {
        std::lock_guard<std::mutex> lock(plan_mutex_);
        
        if (global_plan_.empty())
        {
            ROS_WARN("[DWAPlanner] No plan set");
            return false;
        }
        
        double dx = goal_pose_.pose.position.x - current_pose.pose.position.x;
        double dy = goal_pose_.pose.position.y - current_pose.pose.position.y;
        double dist = std::sqrt(dx * dx + dy * dy);
        
        double current_yaw = getYaw(current_pose.pose.orientation);
        double goal_yaw = getYaw(goal_pose_.pose.orientation);
        double yaw_diff = std::abs(normalizeAngle(goal_yaw - current_yaw));
        
        if (dist < xy_goal_tolerance_ && yaw_diff < yaw_goal_tolerance_)
        {
            goal_reached_ = true;
            cmd_vel.linear.x = 0.0;
            cmd_vel.angular.z = 0.0;
            return true;
        }
    }
    
    // 获取当前速度
    geometry_msgs::Twist current_vel;
    {
        std::lock_guard<std::mutex> lock(vel_mutex_);
        current_vel = current_vel_;
    }
    
    // 生成轨迹样本
    std::vector<Trajectory> trajectories;
    generateTrajectories(current_pose, current_vel, trajectories);
    
    if (trajectories.empty())
    {
        ROS_WARN("[DWAPlanner] No valid trajectories");
        cmd_vel.linear.x = 0.0;
        cmd_vel.angular.z = 0.0;
        return false;
    }
    
    // 评估轨迹
    for (auto& traj : trajectories)
    {
        evaluateTrajectory(traj, current_pose);
    }
    
    // 找到最优轨迹
    auto best_it = std::min_element(trajectories.begin(), trajectories.end(),
        [](const Trajectory& a, const Trajectory& b) {
            return a.cost < b.cost;
        });
    
    if (best_it->cost >= std::numeric_limits<double>::max() - 1.0)
    {
        ROS_WARN("[DWAPlanner] All trajectories are invalid");
        cmd_vel.linear.x = 0.0;
        cmd_vel.angular.z = 0.0;
        return false;
    }
    
    // 设置速度命令
    cmd_vel.linear.x = best_it->linear_vel;
    cmd_vel.angular.z = best_it->angular_vel;
    
    // 检查振荡
    if (checkOscillation(cmd_vel))
    {
        ROS_WARN_THROTTLE(1.0, "[DWAPlanner] Oscillation detected");
    }
    
    // 更新当前速度
    updateCurrentVelocity(cmd_vel);
    
    // 发布可视化
    publishVisualization(trajectories, *best_it);
    
    // 更新统计
    auto end_time = std::chrono::high_resolution_clock::now();
    stats_.compute_time = std::chrono::duration<double>(end_time - start_time).count();
    stats_.linear_velocity = cmd_vel.linear.x;
    stats_.angular_velocity = cmd_vel.angular.z;
    
    return true;
}

bool DWALocalPlanner::isGoalReached()
{
    return goal_reached_;
}

bool DWALocalPlanner::getCurrentPose(geometry_msgs::PoseStamped& pose)
{
    try
    {
        geometry_msgs::TransformStamped transform = tf_->lookupTransform(
            global_frame_, robot_frame_, ros::Time(0), ros::Duration(0.5));
        
        pose.header.stamp = ros::Time::now();
        pose.header.frame_id = global_frame_;
        pose.pose.position.x = transform.transform.translation.x;
        pose.pose.position.y = transform.transform.translation.y;
        pose.pose.position.z = 0.0;
        pose.pose.orientation = transform.transform.rotation;
        
        return true;
    }
    catch (tf2::TransformException& ex)
    {
        ROS_WARN("[DWAPlanner] Transform error: %s", ex.what());
        return false;
    }
}

void DWALocalPlanner::generateTrajectories(const geometry_msgs::PoseStamped& current_pose,
                                          const geometry_msgs::Twist& current_vel,
                                          std::vector<Trajectory>& trajectories)
{
    trajectories.clear();
    
    double x = current_pose.pose.position.x;
    double y = current_pose.pose.position.y;
    double theta = getYaw(current_pose.pose.orientation);
    
    // 计算动态窗口
    double min_vx = std::max(min_vel_x_, current_vel.linear.x - acc_lim_x_ * control_period_);
    double max_vx = std::min(max_vel_x_, current_vel.linear.x + acc_lim_x_ * control_period_);
    double min_vth = std::max(min_vel_theta_, current_vel.angular.z - acc_lim_theta_ * control_period_);
    double max_vth = std::min(max_vel_theta_, current_vel.angular.z + acc_lim_theta_ * control_period_);
    
    double vx_step = (max_vx - min_vx) / std::max(1, vx_samples_ - 1);
    double vth_step = (max_vth - min_vth) / std::max(1, vtheta_samples_ - 1);
    
    for (int i = 0; i < vx_samples_; i++)
    {
        double vx = min_vx + i * vx_step;
        
        for (int j = 0; j < vtheta_samples_; j++)
        {
            double vth = min_vth + j * vth_step;
            
            Trajectory traj;
            traj.linear_vel = vx;
            traj.angular_vel = vth;
            
            simulateTrajectory(x, y, theta, vx, vth, traj);
            
            trajectories.push_back(traj);
        }
    }
}

void DWALocalPlanner::simulateTrajectory(double x, double y, double theta,
                                         double vx, double vtheta,
                                         Trajectory& trajectory)
{
    trajectory.points.clear();
    
    double dt = sim_granularity_ / std::max(0.01, std::abs(vx));
    int num_steps = static_cast<int>(sim_time_ / dt);
    
    for (int i = 0; i < num_steps; i++)
    {
        // 更新位置
        if (std::abs(vtheta) < 1e-6)
        {
            x += vx * dt * std::cos(theta);
            y += vx * dt * std::sin(theta);
        }
        else
        {
            double r = vx / vtheta;
            x += r * (std::sin(theta + vtheta * dt) - std::sin(theta));
            y -= r * (std::cos(theta + vtheta * dt) - std::cos(theta));
            theta = normalizeAngle(theta + vtheta * dt);
        }
        
        geometry_msgs::Point point;
        point.x = x;
        point.y = y;
        point.z = 0.0;
        trajectory.points.push_back(point);
    }
}

void DWALocalPlanner::evaluateTrajectory(Trajectory& trajectory,
                                         const geometry_msgs::PoseStamped& current_pose)
{
    // 计算各项代价
    trajectory.path_dist_cost = calculatePathDistanceCost(trajectory);
    trajectory.goal_dist_cost = calculateGoalDistanceCost(trajectory);
    trajectory.obstacle_cost = calculateObstacleCost(trajectory);
    
    // 障碍物代价无穷大表示碰撞
    if (trajectory.obstacle_cost >= 1e9)
    {
        trajectory.cost = std::numeric_limits<double>::max();
        return;
    }
    
    // 航向代价
    if (heading_scoring_ && !global_plan_.empty())
    {
        trajectory.heading_cost = calculateHeadingCost(trajectory, goal_pose_);
    }
    else
    {
        trajectory.heading_cost = 0.0;
    }
    
    // 计算总代价
    trajectory.cost = path_distance_bias_ * trajectory.path_dist_cost +
                      goal_distance_bias_ * trajectory.goal_dist_cost +
                      occdist_scale_ * trajectory.obstacle_cost +
                      trajectory.heading_cost;
}

double DWALocalPlanner::calculatePathDistanceCost(const Trajectory& trajectory)
{
    if (trajectory.points.empty() || global_plan_.empty())
    {
        return 0.0;
    }
    
    // 计算轨迹终点到最近路径点的距离
    const auto& end_point = trajectory.points.back();
    double min_dist = std::numeric_limits<double>::max();
    
    for (const auto& pose : global_plan_)
    {
        double dx = end_point.x - pose.pose.position.x;
        double dy = end_point.y - pose.pose.position.y;
        double dist = std::sqrt(dx * dx + dy * dy);
        min_dist = std::min(min_dist, dist);
    }
    
    return min_dist;
}

double DWALocalPlanner::calculateGoalDistanceCost(const Trajectory& trajectory)
{
    if (trajectory.points.empty())
    {
        return 0.0;
    }
    
    const auto& end_point = trajectory.points.back();
    double dx = end_point.x - goal_pose_.pose.position.x;
    double dy = end_point.y - goal_pose_.pose.position.y;
    
    return std::sqrt(dx * dx + dy * dy);
}

double DWALocalPlanner::calculateObstacleCost(const Trajectory& trajectory)
{
    if (trajectory.points.empty())
    {
        return 1e10;
    }
    
    double min_dist = std::numeric_limits<double>::max();
    
    for (const auto& point : trajectory.points)
    {
        unsigned int mx, my;
        if (!costmap_->worldToMap(point.x, point.y, mx, my))
        {
            return 1e10;  // 超出地图范围
        }
        
        unsigned char cost = costmap_->getCost(mx, my);
        
        if (cost >= costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
        {
            return 1e10;  // 碰撞
        }
        
        // 计算到最近障碍物的距离
        double obstacle_dist = (255.0 - cost) / 255.0;
        min_dist = std::min(min_dist, obstacle_dist);
    }
    
    return 1.0 / (min_dist + 0.01);  // 避免除零
}

double DWALocalPlanner::calculateHeadingCost(const Trajectory& trajectory,
                                             const geometry_msgs::PoseStamped& goal_pose)
{
    if (trajectory.points.size() < 2)
    {
        return 0.0;
    }
    
    // 计算轨迹末端的航向
    int idx = std::min(static_cast<int>(trajectory.points.size()) - 1,
                       static_cast<int>(heading_scoring_timestep_ / sim_granularity_));
    
    if (idx <= 0) idx = 1;
    
    double traj_heading = std::atan2(
        trajectory.points[idx].y - trajectory.points[0].y,
        trajectory.points[idx].x - trajectory.points[0].x);
    
    // 计算到目标的航向
    double goal_heading = std::atan2(
        goal_pose.pose.position.y - trajectory.points[0].y,
        goal_pose.pose.position.x - trajectory.points[0].x);
    
    // 航向差异
    double heading_diff = std::abs(normalizeAngle(traj_heading - goal_heading));
    
    return heading_diff;
}

bool DWALocalPlanner::checkOscillation(const geometry_msgs::Twist& cmd_vel)
{
    velocity_history_.push_back(cmd_vel);
    
    if (velocity_history_.size() > 10)
    {
        velocity_history_.erase(velocity_history_.begin());
    }
    
    if (velocity_history_.size() < 5)
    {
        return false;
    }
    
    // 检查速度方向是否频繁变化
    int sign_changes = 0;
    for (size_t i = 1; i < velocity_history_.size(); i++)
    {
        if ((velocity_history_[i].angular.z * velocity_history_[i-1].angular.z) < 0)
        {
            sign_changes++;
        }
    }
    
    stats_.oscillating = (sign_changes > 3);
    return stats_.oscillating;
}

void DWALocalPlanner::updateCurrentVelocity(const geometry_msgs::Twist& cmd_vel)
{
    std::lock_guard<std::mutex> lock(vel_mutex_);
    current_vel_ = cmd_vel;
}

void DWALocalPlanner::publishVisualization(const std::vector<Trajectory>& trajectories,
                                          const Trajectory& best_trajectory)
{
    visualization_msgs::MarkerArray marker_array;
    
    // 所有轨迹
    visualization_msgs::Marker all_traj_marker;
    all_traj_marker.header.frame_id = global_frame_;
    all_traj_marker.header.stamp = ros::Time::now();
    all_traj_marker.ns = "all_trajectories";
    all_traj_marker.id = 0;
    all_traj_marker.type = visualization_msgs::Marker::LINE_LIST;
    all_traj_marker.action = visualization_msgs::Marker::ADD;
    all_traj_marker.scale.x = 0.01;
    all_traj_marker.color.r = 0.5;
    all_traj_marker.color.g = 0.5;
    all_traj_marker.color.b = 0.5;
    all_traj_marker.color.a = 0.3;
    
    for (const auto& traj : trajectories)
    {
        if (traj.cost < std::numeric_limits<double>::max() - 1.0)
        {
            for (size_t i = 1; i < traj.points.size(); i++)
            {
                all_traj_marker.points.push_back(traj.points[i-1]);
                all_traj_marker.points.push_back(traj.points[i]);
            }
        }
    }
    
    marker_array.markers.push_back(all_traj_marker);
    
    // 最佳轨迹
    visualization_msgs::Marker best_traj_marker;
    best_traj_marker.header.frame_id = global_frame_;
    best_traj_marker.header.stamp = ros::Time::now();
    best_traj_marker.ns = "best_trajectory";
    best_traj_marker.id = 1;
    best_traj_marker.type = visualization_msgs::Marker::LINE_STRIP;
    best_traj_marker.action = visualization_msgs::Marker::ADD;
    best_traj_marker.scale.x = 0.05;
    best_traj_marker.color.r = 0.0;
    best_traj_marker.color.g = 1.0;
    best_traj_marker.color.b = 0.0;
    best_traj_marker.color.a = 1.0;
    best_traj_marker.points = best_trajectory.points;
    
    marker_array.markers.push_back(best_traj_marker);
    
    trajectory_pub_.publish(marker_array);
    
    // 发布局部路径
    nav_msgs::Path local_path;
    local_path.header.frame_id = global_frame_;
    local_path.header.stamp = ros::Time::now();
    
    for (const auto& point : best_trajectory.points)
    {
        geometry_msgs::PoseStamped pose;
        pose.header = local_path.header;
        pose.pose.position = point;
        pose.pose.orientation.w = 1.0;
        local_path.poses.push_back(pose);
    }
    
    local_path_pub_.publish(local_path);
}

void DWALocalPlanner::dynamicReconfigureCallback(LocalPlannerConfig& config,
                                                 uint32_t level)
{
    max_vel_x_ = config.max_vel_x;
    min_vel_x_ = config.min_vel_x;
    max_vel_theta_ = config.max_vel_theta;
    min_vel_theta_ = config.min_vel_theta;
    acc_lim_x_ = config.acc_lim_x;
    acc_lim_theta_ = config.acc_lim_theta;
    vx_samples_ = config.vx_samples;
    vtheta_samples_ = config.vtheta_samples;
    sim_time_ = config.sim_time;
    sim_granularity_ = config.sim_granularity;
    path_distance_bias_ = config.path_distance_bias;
    goal_distance_bias_ = config.goal_distance_bias;
    occdist_scale_ = config.occdist_scale;
    heading_scoring_ = config.heading_scoring;
    heading_scoring_timestep_ = config.heading_scoring_timestep;
    xy_goal_tolerance_ = config.xy_goal_tolerance;
    yaw_goal_tolerance_ = config.yaw_goal_tolerance;
    forward_point_distance_ = config.forward_point_distance;
    oscillation_reset_dist_ = config.oscillation_reset_dist;
    oscillation_reset_angle_ = config.oscillation_reset_angle;
    use_dynamic_obstacles_ = config.use_dynamic_obstacles;
    dynamic_obstacle_inflation_ = config.dynamic_obstacle_inflation;
    
    ROS_INFO("[DWAPlanner] Parameters updated");
}

double DWALocalPlanner::normalizeAngle(double angle)
{
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}

double DWALocalPlanner::getYaw(const geometry_msgs::Quaternion& q)
{
    tf2::Quaternion quat(q.x, q.y, q.z, q.w);
    double roll, pitch, yaw;
    tf2::Matrix3x3(quat).getRPY(roll, pitch, yaw);
    return yaw;
}

}  // namespace autonomous_navigation
