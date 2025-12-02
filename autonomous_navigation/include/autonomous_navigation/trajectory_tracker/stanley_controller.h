/**
 * @file stanley_controller.h
 * @brief Stanley轨迹跟踪控制器头文件
 * @details 实现Stanley算法的轨迹跟踪控制
 * 
 * Stanley算法原理:
 * - 横向控制：基于前轮中心到最近路径点的横向误差
 * - 转向角计算：δ = θ_e + arctan(k * e_fa / v)
 *   其中：θ_e是航向误差，k是增益，e_fa是横向误差，v是速度
 * 
 * @author Developer
 * @date 2024
 * @version 1.0
 */

#ifndef AUTONOMOUS_NAVIGATION_STANLEY_CONTROLLER_H
#define AUTONOMOUS_NAVIGATION_STANLEY_CONTROLLER_H

#include <ros/ros.h>
#include <nav_msgs/Path.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TwistStamped.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <dynamic_reconfigure/server.h>
#include <autonomous_navigation/StanleyControllerConfig.h>
#include <autonomous_navigation/StanleyStatus.h>

#include <mutex>
#include <atomic>
#include <memory>
#include <vector>
#include <cmath>

namespace autonomous_navigation
{

/**
 * @brief Stanley控制器参数结构体
 */
struct StanleyParams
{
    // Stanley核心参数
    double k_gain;                  ///< Stanley增益参数k
    double k_soft;                  ///< 软化参数（防止低速时除零）
    double k_heading;               ///< 航向误差增益
    
    // 速度控制
    double max_speed;               ///< 最大速度 (m/s)
    double min_speed;               ///< 最小速度 (m/s)
    double target_speed;            ///< 目标速度 (m/s)
    
    // 转向控制
    double max_steering_angle;      ///< 最大转向角 (rad)
    double max_steering_rate;       ///< 最大转向角速率 (rad/s)
    
    // 前瞻控制
    double lookahead_distance;      ///< 前瞻距离 (m)
    double min_lookahead_distance;  ///< 最小前瞻距离 (m)
    double lookahead_gain;          ///< 前瞻增益
    
    // 目标到达判定
    double goal_position_tolerance;     ///< 目标位置容差 (m)
    double goal_orientation_tolerance;  ///< 目标姿态容差 (rad)
    
    // 误差限制
    double max_cross_track_error;       ///< 最大横向误差 (m)
    double cross_track_error_deadband;  ///< 横向误差死区 (m)
    
    // 速度调节
    double speed_reduction_factor;      ///< 曲率速度衰减因子
    double curvature_threshold;         ///< 曲率阈值
    
    // 控制频率
    double control_frequency;           ///< 控制频率 (Hz)
    
    // 平滑滤波
    double steering_filter_alpha;       ///< 转向滤波系数
    double velocity_filter_alpha;       ///< 速度滤波系数
    
    // 倒车支持
    bool allow_reverse;                 ///< 允许倒车
    
    // 路径结束行为: 0-停止, 1-保持, 2-继续
    int path_end_behavior;
    
    // 轴距（用于转换转向角到角速度）
    double wheelbase;
    
    StanleyParams()
        : k_gain(2.5)
        , k_soft(1.0)
        , k_heading(1.0)
        , max_speed(0.5)
        , min_speed(0.05)
        , target_speed(0.3)
        , max_steering_angle(0.6)
        , max_steering_rate(0.5)
        , lookahead_distance(1.0)
        , min_lookahead_distance(0.3)
        , lookahead_gain(0.3)
        , goal_position_tolerance(0.1)
        , goal_orientation_tolerance(0.1)
        , max_cross_track_error(2.0)
        , cross_track_error_deadband(0.02)
        , speed_reduction_factor(0.5)
        , curvature_threshold(0.5)
        , control_frequency(20.0)
        , steering_filter_alpha(0.3)
        , velocity_filter_alpha(0.3)
        , allow_reverse(false)
        , path_end_behavior(0)
        , wheelbase(0.5)
    {}
};

/**
 * @brief Stanley轨迹跟踪控制器
 * @details 基于Stanley算法实现精确的轨迹跟踪控制
 */
class StanleyController
{
public:
    /**
     * @brief 默认构造函数
     */
    StanleyController();
    
    /**
     * @brief 带ROS节点句柄的构造函数
     * @param nh 节点句柄
     * @param private_nh 私有节点句柄
     */
    StanleyController(ros::NodeHandle& nh, ros::NodeHandle& private_nh);
    
    /**
     * @brief 析构函数
     */
    ~StanleyController();
    
    /**
     * @brief 初始化控制器
     * @param nh 节点句柄
     * @param private_nh 私有节点句柄
     * @return 是否初始化成功
     */
    bool initialize(ros::NodeHandle& nh, ros::NodeHandle& private_nh);
    
    /**
     * @brief 设置跟踪路径
     * @param path 路径
     * @return 是否设置成功
     */
    bool setPath(const nav_msgs::Path& path);
    
    /**
     * @brief 设置跟踪路径
     * @param path 路径点列表
     * @return 是否设置成功
     */
    bool setPath(const std::vector<geometry_msgs::PoseStamped>& path);
    
    /**
     * @brief 计算控制命令
     * @param current_pose 当前位姿
     * @param current_vel 当前速度
     * @param cmd_vel 输出速度命令
     * @return 是否计算成功
     */
    bool computeControl(const geometry_msgs::PoseStamped& current_pose,
                       const geometry_msgs::Twist& current_vel,
                       geometry_msgs::Twist& cmd_vel);
    
    /**
     * @brief 检查是否到达目标
     * @return 是否到达目标
     */
    bool isGoalReached() const;
    
    /**
     * @brief 获取当前状态
     * @return 状态消息
     */
    StanleyStatus getStatus() const;
    
    /**
     * @brief 设置参数
     * @param params 参数
     */
    void setParams(const StanleyParams& params);
    
    /**
     * @brief 获取参数
     * @return 参数
     */
    StanleyParams getParams() const;
    
    /**
     * @brief 重置控制器
     */
    void reset();
    
    /**
     * @brief 停止控制
     */
    void stop();

private:
    /**
     * @brief 路径回调
     * @param path_msg 路径消息
     */
    void pathCallback(const nav_msgs::Path::ConstPtr& path_msg);
    
    /**
     * @brief 里程计回调
     * @param odom_msg 里程计消息
     */
    void odomCallback(const nav_msgs::Odometry::ConstPtr& odom_msg);
    
    /**
     * @brief 控制循环
     * @param event 定时器事件
     */
    void controlLoop(const ros::TimerEvent& event);
    
    /**
     * @brief 动态参数回调
     * @param config 配置
     * @param level 级别
     */
    void dynamicReconfigureCallback(StanleyControllerConfig& config, uint32_t level);
    
    /**
     * @brief 获取当前位姿
     * @param pose 输出位姿
     * @return 是否成功
     */
    bool getCurrentPose(geometry_msgs::PoseStamped& pose);
    
    /**
     * @brief 查找最近路径点
     * @param current_pose 当前位姿
     * @return 最近点索引
     */
    size_t findNearestPoint(const geometry_msgs::PoseStamped& current_pose);
    
    /**
     * @brief 查找前瞻点
     * @param current_pose 当前位姿
     * @param velocity 当前速度
     * @return 前瞻点索引
     */
    size_t findLookaheadPoint(const geometry_msgs::PoseStamped& current_pose,
                              double velocity);
    
    /**
     * @brief 计算横向误差
     * @param current_pose 当前位姿
     * @param path_point 路径点
     * @param next_point 下一路径点
     * @return 横向误差（正值表示偏左，负值表示偏右）
     */
    double calculateCrossTrackError(const geometry_msgs::PoseStamped& current_pose,
                                   const geometry_msgs::PoseStamped& path_point,
                                   const geometry_msgs::PoseStamped& next_point);
    
    /**
     * @brief 计算航向误差
     * @param current_pose 当前位姿
     * @param path_point 路径点
     * @return 航向误差
     */
    double calculateHeadingError(const geometry_msgs::PoseStamped& current_pose,
                                const geometry_msgs::PoseStamped& path_point);
    
    /**
     * @brief 计算Stanley转向角
     * @param cross_track_error 横向误差
     * @param heading_error 航向误差
     * @param velocity 当前速度
     * @return 转向角
     */
    double calculateSteeringAngle(double cross_track_error,
                                  double heading_error,
                                  double velocity);
    
    /**
     * @brief 计算目标速度
     * @param curvature 曲率
     * @param distance_to_goal 到目标的距离
     * @return 目标速度
     */
    double calculateTargetVelocity(double curvature, double distance_to_goal);
    
    /**
     * @brief 计算路径曲率
     * @param index 路径点索引
     * @return 曲率
     */
    double calculateCurvature(size_t index);
    
    /**
     * @brief 限制值范围
     * @param value 输入值
     * @param min_val 最小值
     * @param max_val 最大值
     * @return 限制后的值
     */
    double clamp(double value, double min_val, double max_val);
    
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
    
    /**
     * @brief 低通滤波
     * @param current 当前值
     * @param target 目标值
     * @param alpha 滤波系数
     * @return 滤波后的值
     */
    double lowPassFilter(double current, double target, double alpha);
    
    /**
     * @brief 发布可视化
     */
    void publishVisualization();
    
    /**
     * @brief 更新状态
     */
    void updateStatus();

private:
    // ROS相关
    ros::NodeHandle nh_;
    ros::NodeHandle private_nh_;
    
    // TF
    tf2_ros::Buffer tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    
    // 订阅者
    ros::Subscriber path_sub_;
    ros::Subscriber odom_sub_;
    
    // 发布者
    ros::Publisher cmd_vel_pub_;
    ros::Publisher status_pub_;
    ros::Publisher visualization_pub_;
    ros::Publisher target_point_pub_;
    
    // 定时器
    ros::Timer control_timer_;
    
    // 动态参数服务器
    std::shared_ptr<dynamic_reconfigure::Server<StanleyControllerConfig>> dyn_reconf_server_;
    
    // 参数
    StanleyParams params_;
    
    // 路径数据
    std::vector<geometry_msgs::PoseStamped> path_;
    size_t current_index_;
    
    // 当前状态
    geometry_msgs::PoseStamped current_pose_;
    geometry_msgs::Twist current_vel_;
    
    // 控制状态
    double last_steering_angle_;
    double last_velocity_;
    
    // 状态标志
    std::atomic<bool> initialized_;
    std::atomic<bool> has_path_;
    std::atomic<bool> goal_reached_;
    std::atomic<bool> tracking_enabled_;
    
    // 状态消息
    StanleyStatus status_;
    
    // 线程安全
    mutable std::mutex path_mutex_;
    mutable std::mutex state_mutex_;
    mutable std::mutex params_mutex_;
    
    // 帧ID
    std::string global_frame_;
    std::string robot_frame_;
};

}  // namespace autonomous_navigation

#endif  // AUTONOMOUS_NAVIGATION_STANLEY_CONTROLLER_H
