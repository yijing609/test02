/**
 * @file stanley_controller.cpp
 * @brief Stanley轨迹跟踪控制器实现
 * @details 实现Stanley算法的轨迹跟踪控制
 * 
 * @author Developer
 * @date 2024
 * @version 1.0
 */

#include "autonomous_navigation/trajectory_tracker/stanley_controller.h"
#include <cmath>
#include <algorithm>
#include <limits>

namespace autonomous_navigation
{

StanleyController::StanleyController()
    : current_index_(0)
    , last_steering_angle_(0.0)
    , last_velocity_(0.0)
    , initialized_(false)
    , has_path_(false)
    , goal_reached_(false)
    , tracking_enabled_(false)
    , global_frame_("map")
    , robot_frame_("base_link")
{
}

StanleyController::StanleyController(ros::NodeHandle& nh, ros::NodeHandle& private_nh)
    : StanleyController()
{
    initialize(nh, private_nh);
}

StanleyController::~StanleyController()
{
    if (control_timer_.isValid())
    {
        control_timer_.stop();
    }
}

bool StanleyController::initialize(ros::NodeHandle& nh, ros::NodeHandle& private_nh)
{
    nh_ = nh;
    private_nh_ = private_nh;
    
    // 初始化TF监听器
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(tf_buffer_);
    
    // 加载参数
    private_nh_.param<double>("k_gain", params_.k_gain, 2.5);
    private_nh_.param<double>("k_soft", params_.k_soft, 1.0);
    private_nh_.param<double>("k_heading", params_.k_heading, 1.0);
    private_nh_.param<double>("max_speed", params_.max_speed, 0.5);
    private_nh_.param<double>("min_speed", params_.min_speed, 0.05);
    private_nh_.param<double>("target_speed", params_.target_speed, 0.3);
    private_nh_.param<double>("max_steering_angle", params_.max_steering_angle, 0.6);
    private_nh_.param<double>("max_steering_rate", params_.max_steering_rate, 0.5);
    private_nh_.param<double>("lookahead_distance", params_.lookahead_distance, 1.0);
    private_nh_.param<double>("min_lookahead_distance", params_.min_lookahead_distance, 0.3);
    private_nh_.param<double>("lookahead_gain", params_.lookahead_gain, 0.3);
    private_nh_.param<double>("goal_position_tolerance", params_.goal_position_tolerance, 0.1);
    private_nh_.param<double>("goal_orientation_tolerance", params_.goal_orientation_tolerance, 0.1);
    private_nh_.param<double>("max_cross_track_error", params_.max_cross_track_error, 2.0);
    private_nh_.param<double>("cross_track_error_deadband", params_.cross_track_error_deadband, 0.02);
    private_nh_.param<double>("speed_reduction_factor", params_.speed_reduction_factor, 0.5);
    private_nh_.param<double>("curvature_threshold", params_.curvature_threshold, 0.5);
    private_nh_.param<double>("control_frequency", params_.control_frequency, 20.0);
    private_nh_.param<double>("steering_filter_alpha", params_.steering_filter_alpha, 0.3);
    private_nh_.param<double>("velocity_filter_alpha", params_.velocity_filter_alpha, 0.3);
    private_nh_.param<bool>("allow_reverse", params_.allow_reverse, false);
    private_nh_.param<int>("path_end_behavior", params_.path_end_behavior, 0);
    private_nh_.param<double>("wheelbase", params_.wheelbase, 0.5);
    private_nh_.param<std::string>("global_frame", global_frame_, "map");
    private_nh_.param<std::string>("robot_frame", robot_frame_, "base_link");
    
    // 初始化订阅者
    path_sub_ = nh_.subscribe("path", 1, &StanleyController::pathCallback, this);
    odom_sub_ = nh_.subscribe("odom", 1, &StanleyController::odomCallback, this);
    
    // 初始化发布者
    cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("cmd_vel", 1);
    status_pub_ = nh_.advertise<StanleyStatus>("stanley_status", 1);
    visualization_pub_ = nh_.advertise<visualization_msgs::MarkerArray>(
        "stanley_visualization", 1);
    target_point_pub_ = nh_.advertise<geometry_msgs::PoseStamped>(
        "stanley_target_point", 1);
    
    // 初始化动态参数服务器
    dyn_reconf_server_ = std::make_shared<dynamic_reconfigure::Server<StanleyControllerConfig>>(
        private_nh_);
    dyn_reconf_server_->setCallback(
        boost::bind(&StanleyController::dynamicReconfigureCallback, this, _1, _2));
    
    // 初始化控制循环定时器
    control_timer_ = nh_.createTimer(
        ros::Duration(1.0 / params_.control_frequency),
        &StanleyController::controlLoop, this);
    
    // 初始化状态
    status_.status = StanleyStatus::STATUS_IDLE;
    
    initialized_ = true;
    tracking_enabled_ = true;
    
    ROS_INFO("[StanleyController] Initialized successfully");
    ROS_INFO("[StanleyController] k_gain: %.2f, k_soft: %.2f, max_speed: %.2f",
             params_.k_gain, params_.k_soft, params_.max_speed);
    
    return true;
}

bool StanleyController::setPath(const nav_msgs::Path& path)
{
    return setPath(path.poses);
}

bool StanleyController::setPath(const std::vector<geometry_msgs::PoseStamped>& path)
{
    if (path.empty())
    {
        ROS_WARN("[StanleyController] Received empty path");
        return false;
    }
    
    std::lock_guard<std::mutex> lock(path_mutex_);
    path_ = path;
    current_index_ = 0;
    goal_reached_ = false;
    has_path_ = true;
    
    // 重置滤波状态
    last_steering_angle_ = 0.0;
    last_velocity_ = 0.0;
    
    status_.status = StanleyStatus::STATUS_TRACKING;
    status_.total_waypoints = path.size();
    status_.current_waypoint_index = 0;
    
    ROS_INFO("[StanleyController] Received new path with %lu waypoints", path.size());
    
    return true;
}

bool StanleyController::computeControl(const geometry_msgs::PoseStamped& current_pose,
                                       const geometry_msgs::Twist& current_vel,
                                       geometry_msgs::Twist& cmd_vel)
{
    if (!has_path_ || path_.empty())
    {
        cmd_vel.linear.x = 0.0;
        cmd_vel.angular.z = 0.0;
        return false;
    }
    
    std::lock_guard<std::mutex> lock(path_mutex_);
    
    // 查找最近路径点
    size_t nearest_idx = findNearestPoint(current_pose);
    
    // 更新当前索引（只允许向前移动）
    if (nearest_idx > current_index_)
    {
        current_index_ = nearest_idx;
    }
    
    // 获取当前速度
    double velocity = std::sqrt(current_vel.linear.x * current_vel.linear.x +
                                current_vel.linear.y * current_vel.linear.y);
    
    // 查找前瞻点
    size_t lookahead_idx = findLookaheadPoint(current_pose, velocity);
    
    // 检查是否到达目标
    const auto& goal = path_.back();
    double dx = goal.pose.position.x - current_pose.pose.position.x;
    double dy = goal.pose.position.y - current_pose.pose.position.y;
    double distance_to_goal = std::sqrt(dx * dx + dy * dy);
    
    double current_yaw = getYaw(current_pose.pose.orientation);
    double goal_yaw = getYaw(goal.pose.orientation);
    double yaw_error = std::abs(normalizeAngle(goal_yaw - current_yaw));
    
    if (distance_to_goal < params_.goal_position_tolerance &&
        yaw_error < params_.goal_orientation_tolerance)
    {
        goal_reached_ = true;
        status_.status = StanleyStatus::STATUS_GOAL_REACHED;
        cmd_vel.linear.x = 0.0;
        cmd_vel.angular.z = 0.0;
        return true;
    }
    
    // 确保索引有效
    size_t path_point_idx = std::min(lookahead_idx, path_.size() - 1);
    size_t next_point_idx = std::min(path_point_idx + 1, path_.size() - 1);
    
    // 计算横向误差
    double cross_track_error = calculateCrossTrackError(
        current_pose, path_[path_point_idx], path_[next_point_idx]);
    
    // 计算航向误差
    double heading_error = calculateHeadingError(current_pose, path_[path_point_idx]);
    
    // 应用死区
    if (std::abs(cross_track_error) < params_.cross_track_error_deadband)
    {
        cross_track_error = 0.0;
    }
    
    // 检查横向误差是否超限
    if (std::abs(cross_track_error) > params_.max_cross_track_error)
    {
        ROS_WARN_THROTTLE(1.0, "[StanleyController] Cross track error too large: %.2f m",
                          cross_track_error);
        status_.status = StanleyStatus::STATUS_FAILED;
        status_.error_message = "Cross track error exceeds limit";
        cmd_vel.linear.x = 0.0;
        cmd_vel.angular.z = 0.0;
        return false;
    }
    
    // 计算Stanley转向角
    double steering_angle = calculateSteeringAngle(cross_track_error, heading_error, velocity);
    
    // 限制转向角变化率
    double max_change = params_.max_steering_rate / params_.control_frequency;
    double steering_change = steering_angle - last_steering_angle_;
    steering_change = clamp(steering_change, -max_change, max_change);
    steering_angle = last_steering_angle_ + steering_change;
    
    // 限制转向角范围
    steering_angle = clamp(steering_angle, -params_.max_steering_angle, params_.max_steering_angle);
    
    // 应用低通滤波
    steering_angle = lowPassFilter(last_steering_angle_, steering_angle,
                                   params_.steering_filter_alpha);
    last_steering_angle_ = steering_angle;
    
    // 计算目标速度
    double curvature = calculateCurvature(path_point_idx);
    double target_velocity = calculateTargetVelocity(curvature, distance_to_goal);
    
    // 应用速度滤波
    target_velocity = lowPassFilter(last_velocity_, target_velocity,
                                    params_.velocity_filter_alpha);
    last_velocity_ = target_velocity;
    
    // 转换为Twist命令
    // 对于差速驱动机器人：angular_velocity = linear_velocity * tan(steering_angle) / wheelbase
    cmd_vel.linear.x = target_velocity;
    cmd_vel.angular.z = target_velocity * std::tan(steering_angle) / params_.wheelbase;
    
    // 更新状态
    status_.cross_track_error = cross_track_error;
    status_.heading_error = heading_error;
    status_.velocity = velocity;
    status_.steering_angle = steering_angle;
    status_.linear_velocity_cmd = cmd_vel.linear.x;
    status_.angular_velocity_cmd = cmd_vel.angular.z;
    status_.current_waypoint_index = current_index_;
    status_.distance_to_goal = distance_to_goal;
    status_.progress_percentage = 100.0 * current_index_ / (path_.size() - 1);
    status_.k_gain = params_.k_gain;
    status_.k_soft = params_.k_soft;
    status_.max_steering_angle = params_.max_steering_angle;
    
    return true;
}

bool StanleyController::isGoalReached() const
{
    return goal_reached_;
}

StanleyStatus StanleyController::getStatus() const
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    return status_;
}

void StanleyController::setParams(const StanleyParams& params)
{
    std::lock_guard<std::mutex> lock(params_mutex_);
    params_ = params;
}

StanleyParams StanleyController::getParams() const
{
    std::lock_guard<std::mutex> lock(params_mutex_);
    return params_;
}

void StanleyController::reset()
{
    std::lock_guard<std::mutex> lock(path_mutex_);
    path_.clear();
    current_index_ = 0;
    has_path_ = false;
    goal_reached_ = false;
    last_steering_angle_ = 0.0;
    last_velocity_ = 0.0;
    status_.status = StanleyStatus::STATUS_IDLE;
}

void StanleyController::stop()
{
    tracking_enabled_ = false;
    geometry_msgs::Twist stop_cmd;
    cmd_vel_pub_.publish(stop_cmd);
}

void StanleyController::pathCallback(const nav_msgs::Path::ConstPtr& path_msg)
{
    setPath(*path_msg);
}

void StanleyController::odomCallback(const nav_msgs::Odometry::ConstPtr& odom_msg)
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    current_vel_ = odom_msg->twist.twist;
}

void StanleyController::controlLoop(const ros::TimerEvent& event)
{
    if (!initialized_ || !tracking_enabled_ || !has_path_)
    {
        return;
    }
    
    // 获取当前位姿
    geometry_msgs::PoseStamped current_pose;
    if (!getCurrentPose(current_pose))
    {
        ROS_WARN_THROTTLE(1.0, "[StanleyController] Failed to get current pose");
        return;
    }
    
    // 获取当前速度
    geometry_msgs::Twist current_vel;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        current_vel = current_vel_;
    }
    
    // 计算控制命令
    geometry_msgs::Twist cmd_vel;
    if (computeControl(current_pose, current_vel, cmd_vel))
    {
        cmd_vel_pub_.publish(cmd_vel);
    }
    else if (!goal_reached_)
    {
        // 控制失败，发送停止命令
        geometry_msgs::Twist stop_cmd;
        cmd_vel_pub_.publish(stop_cmd);
    }
    
    // 更新并发布状态
    updateStatus();
    
    // 发布可视化
    publishVisualization();
}

void StanleyController::dynamicReconfigureCallback(StanleyControllerConfig& config,
                                                   uint32_t level)
{
    std::lock_guard<std::mutex> lock(params_mutex_);
    
    params_.k_gain = config.k_gain;
    params_.k_soft = config.k_soft;
    params_.k_heading = config.k_heading;
    params_.max_speed = config.max_speed;
    params_.min_speed = config.min_speed;
    params_.target_speed = config.target_speed;
    params_.max_steering_angle = config.max_steering_angle;
    params_.max_steering_rate = config.max_steering_rate;
    params_.lookahead_distance = config.lookahead_distance;
    params_.min_lookahead_distance = config.min_lookahead_distance;
    params_.lookahead_gain = config.lookahead_gain;
    params_.goal_position_tolerance = config.goal_position_tolerance;
    params_.goal_orientation_tolerance = config.goal_orientation_tolerance;
    params_.max_cross_track_error = config.max_cross_track_error;
    params_.cross_track_error_deadband = config.cross_track_error_deadband;
    params_.speed_reduction_factor = config.speed_reduction_factor;
    params_.curvature_threshold = config.curvature_threshold;
    params_.control_frequency = config.control_frequency;
    params_.steering_filter_alpha = config.steering_filter_alpha;
    params_.velocity_filter_alpha = config.velocity_filter_alpha;
    params_.allow_reverse = config.allow_reverse;
    params_.path_end_behavior = config.path_end_behavior;
    
    ROS_INFO("[StanleyController] Parameters updated");
}

bool StanleyController::getCurrentPose(geometry_msgs::PoseStamped& pose)
{
    try
    {
        geometry_msgs::TransformStamped transform = tf_buffer_.lookupTransform(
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
        ROS_WARN("[StanleyController] Transform error: %s", ex.what());
        return false;
    }
}

size_t StanleyController::findNearestPoint(const geometry_msgs::PoseStamped& current_pose)
{
    if (path_.empty())
    {
        return 0;
    }
    
    double min_dist = std::numeric_limits<double>::max();
    size_t nearest_idx = current_index_;
    
    // 从当前索引开始搜索
    for (size_t i = current_index_; i < path_.size(); i++)
    {
        double dx = path_[i].pose.position.x - current_pose.pose.position.x;
        double dy = path_[i].pose.position.y - current_pose.pose.position.y;
        double dist = dx * dx + dy * dy;
        
        if (dist < min_dist)
        {
            min_dist = dist;
            nearest_idx = i;
        }
    }
    
    return nearest_idx;
}

size_t StanleyController::findLookaheadPoint(const geometry_msgs::PoseStamped& current_pose,
                                             double velocity)
{
    if (path_.empty())
    {
        return 0;
    }
    
    // 动态前瞻距离
    double lookahead = params_.min_lookahead_distance +
                       params_.lookahead_gain * velocity;
    lookahead = clamp(lookahead, params_.min_lookahead_distance,
                      params_.lookahead_distance);
    
    size_t lookahead_idx = current_index_;
    double accumulated_dist = 0.0;
    
    for (size_t i = current_index_; i < path_.size() - 1; i++)
    {
        double dx = path_[i + 1].pose.position.x - path_[i].pose.position.x;
        double dy = path_[i + 1].pose.position.y - path_[i].pose.position.y;
        accumulated_dist += std::sqrt(dx * dx + dy * dy);
        
        if (accumulated_dist >= lookahead)
        {
            lookahead_idx = i + 1;
            break;
        }
        
        lookahead_idx = i + 1;
    }
    
    return lookahead_idx;
}

double StanleyController::calculateCrossTrackError(
    const geometry_msgs::PoseStamped& current_pose,
    const geometry_msgs::PoseStamped& path_point,
    const geometry_msgs::PoseStamped& next_point)
{
    // 路径方向向量
    double path_dx = next_point.pose.position.x - path_point.pose.position.x;
    double path_dy = next_point.pose.position.y - path_point.pose.position.y;
    double path_length = std::sqrt(path_dx * path_dx + path_dy * path_dy);
    
    if (path_length < 1e-6)
    {
        // 两点重合，使用简单距离
        double dx = current_pose.pose.position.x - path_point.pose.position.x;
        double dy = current_pose.pose.position.y - path_point.pose.position.y;
        return std::sqrt(dx * dx + dy * dy);
    }
    
    // 归一化路径方向
    double path_ux = path_dx / path_length;
    double path_uy = path_dy / path_length;
    
    // 从路径点到当前位置的向量
    double dx = current_pose.pose.position.x - path_point.pose.position.x;
    double dy = current_pose.pose.position.y - path_point.pose.position.y;
    
    // 横向误差 = 叉积（带符号）
    // 正值表示机器人在路径左侧，负值表示在右侧
    double cross_track_error = path_ux * dy - path_uy * dx;
    
    return cross_track_error;
}

double StanleyController::calculateHeadingError(
    const geometry_msgs::PoseStamped& current_pose,
    const geometry_msgs::PoseStamped& path_point)
{
    double current_yaw = getYaw(current_pose.pose.orientation);
    double path_yaw = getYaw(path_point.pose.orientation);
    
    return normalizeAngle(path_yaw - current_yaw);
}

double StanleyController::calculateSteeringAngle(double cross_track_error,
                                                  double heading_error,
                                                  double velocity)
{
    // Stanley控制律：
    // δ = θ_e + arctan(k * e / (v + k_soft))
    // 其中：θ_e是航向误差，k是增益，e是横向误差，v是速度，k_soft防止低速时分母为零
    
    double stanley_term = std::atan2(params_.k_gain * cross_track_error,
                                     velocity + params_.k_soft);
    
    double steering_angle = params_.k_heading * heading_error + stanley_term;
    
    return steering_angle;
}

double StanleyController::calculateTargetVelocity(double curvature, double distance_to_goal)
{
    double velocity = params_.target_speed;
    
    // 根据曲率减速
    if (std::abs(curvature) > params_.curvature_threshold)
    {
        double reduction = 1.0 - params_.speed_reduction_factor *
                           (std::abs(curvature) - params_.curvature_threshold);
        reduction = clamp(reduction, 0.3, 1.0);
        velocity *= reduction;
    }
    
    // 接近目标时减速
    if (distance_to_goal < 1.0)
    {
        velocity *= distance_to_goal;
    }
    
    // 限制速度范围
    velocity = clamp(velocity, params_.min_speed, params_.max_speed);
    
    return velocity;
}

double StanleyController::calculateCurvature(size_t index)
{
    if (path_.size() < 3 || index < 1 || index >= path_.size() - 1)
    {
        return 0.0;
    }
    
    // 使用三点估计曲率
    double x1 = path_[index - 1].pose.position.x;
    double y1 = path_[index - 1].pose.position.y;
    double x2 = path_[index].pose.position.x;
    double y2 = path_[index].pose.position.y;
    double x3 = path_[index + 1].pose.position.x;
    double y3 = path_[index + 1].pose.position.y;
    
    // 计算两个向量
    double v1x = x2 - x1;
    double v1y = y2 - y1;
    double v2x = x3 - x2;
    double v2y = y3 - y2;
    
    double len1 = std::sqrt(v1x * v1x + v1y * v1y);
    double len2 = std::sqrt(v2x * v2x + v2y * v2y);
    
    if (len1 < 1e-6 || len2 < 1e-6)
    {
        return 0.0;
    }
    
    // 叉积
    double cross = v1x * v2y - v1y * v2x;
    
    // 曲率 = 2 * sin(angle) / chord_length
    double chord_length = std::sqrt((x3 - x1) * (x3 - x1) + (y3 - y1) * (y3 - y1));
    
    if (chord_length < 1e-6)
    {
        return 0.0;
    }
    
    double curvature = 2.0 * cross / (len1 * len2 * chord_length);
    
    return curvature;
}

double StanleyController::clamp(double value, double min_val, double max_val)
{
    return std::max(min_val, std::min(max_val, value));
}

double StanleyController::normalizeAngle(double angle)
{
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}

double StanleyController::getYaw(const geometry_msgs::Quaternion& q)
{
    tf2::Quaternion quat(q.x, q.y, q.z, q.w);
    double roll, pitch, yaw;
    tf2::Matrix3x3(quat).getRPY(roll, pitch, yaw);
    return yaw;
}

double StanleyController::lowPassFilter(double current, double target, double alpha)
{
    return current + alpha * (target - current);
}

void StanleyController::publishVisualization()
{
    if (!has_path_ || path_.empty())
    {
        return;
    }
    
    visualization_msgs::MarkerArray marker_array;
    
    // 路径可视化
    visualization_msgs::Marker path_marker;
    path_marker.header.frame_id = global_frame_;
    path_marker.header.stamp = ros::Time::now();
    path_marker.ns = "stanley_path";
    path_marker.id = 0;
    path_marker.type = visualization_msgs::Marker::LINE_STRIP;
    path_marker.action = visualization_msgs::Marker::ADD;
    path_marker.scale.x = 0.03;
    path_marker.color.r = 0.0;
    path_marker.color.g = 0.0;
    path_marker.color.b = 1.0;
    path_marker.color.a = 1.0;
    
    for (const auto& pose : path_)
    {
        path_marker.points.push_back(pose.pose.position);
    }
    
    marker_array.markers.push_back(path_marker);
    
    // 当前目标点可视化
    if (current_index_ < path_.size())
    {
        visualization_msgs::Marker target_marker;
        target_marker.header.frame_id = global_frame_;
        target_marker.header.stamp = ros::Time::now();
        target_marker.ns = "stanley_target";
        target_marker.id = 1;
        target_marker.type = visualization_msgs::Marker::SPHERE;
        target_marker.action = visualization_msgs::Marker::ADD;
        target_marker.pose = path_[current_index_].pose;
        target_marker.scale.x = 0.15;
        target_marker.scale.y = 0.15;
        target_marker.scale.z = 0.15;
        target_marker.color.r = 1.0;
        target_marker.color.g = 0.0;
        target_marker.color.b = 0.0;
        target_marker.color.a = 1.0;
        
        marker_array.markers.push_back(target_marker);
        
        // 发布目标点
        target_point_pub_.publish(path_[current_index_]);
    }
    
    // 终点可视化
    visualization_msgs::Marker goal_marker;
    goal_marker.header.frame_id = global_frame_;
    goal_marker.header.stamp = ros::Time::now();
    goal_marker.ns = "stanley_goal";
    goal_marker.id = 2;
    goal_marker.type = visualization_msgs::Marker::ARROW;
    goal_marker.action = visualization_msgs::Marker::ADD;
    goal_marker.pose = path_.back().pose;
    goal_marker.scale.x = 0.3;
    goal_marker.scale.y = 0.1;
    goal_marker.scale.z = 0.1;
    goal_marker.color.r = 0.0;
    goal_marker.color.g = 1.0;
    goal_marker.color.b = 0.0;
    goal_marker.color.a = 1.0;
    
    marker_array.markers.push_back(goal_marker);
    
    visualization_pub_.publish(marker_array);
}

void StanleyController::updateStatus()
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    status_.header.stamp = ros::Time::now();
    
    if (goal_reached_)
    {
        status_.status = StanleyStatus::STATUS_GOAL_REACHED;
    }
    else if (has_path_)
    {
        status_.status = StanleyStatus::STATUS_TRACKING;
    }
    else
    {
        status_.status = StanleyStatus::STATUS_IDLE;
    }
    
    status_pub_.publish(status_);
}

}  // namespace autonomous_navigation
