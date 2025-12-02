/**
 * @file local_planner_node.cpp
 * @brief 局部路径规划器ROS节点入口
 * @details 提供局部路径规划的独立节点
 * 
 * @author Developer
 * @date 2024
 * @version 1.0
 */

#include <ros/ros.h>
#include <nav_msgs/Path.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/PoseStamped.h>
#include <tf2_ros/transform_listener.h>
#include <costmap_2d/costmap_2d_ros.h>

#include "autonomous_navigation/path_planner/local_planner/dwa_planner.h"
#include "autonomous_navigation/PlannerStatus.h"

namespace autonomous_navigation
{

/**
 * @brief 局部路径规划器节点类
 */
class LocalPlannerNode
{
public:
    LocalPlannerNode(ros::NodeHandle& nh, ros::NodeHandle& private_nh)
        : nh_(nh)
        , private_nh_(private_nh)
        , tf_buffer_()
        , tf_listener_(tf_buffer_)
        , costmap_ros_(nullptr)
        , has_plan_(false)
    {
        initialize();
    }
    
    ~LocalPlannerNode()
    {
        if (costmap_ros_)
        {
            delete costmap_ros_;
        }
    }

private:
    void initialize()
    {
        // 加载参数
        private_nh_.param<std::string>("global_frame", global_frame_, "map");
        private_nh_.param<std::string>("robot_frame", robot_frame_, "base_link");
        private_nh_.param<double>("control_frequency", control_frequency_, 20.0);
        
        // 初始化代价地图
        costmap_ros_ = new costmap_2d::Costmap2DROS("local_costmap", tf_buffer_);
        costmap_ros_->pause();
        
        // 初始化规划器
        dwa_planner_ = std::make_shared<DWALocalPlanner>();
        dwa_planner_->initialize("dwa_local_planner", &tf_buffer_, costmap_ros_);
        
        // 发布者
        cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("cmd_vel", 1);
        status_pub_ = nh_.advertise<PlannerStatus>("local_planner_status", 1);
        
        // 订阅者
        global_path_sub_ = nh_.subscribe("global_path", 1,
                                         &LocalPlannerNode::globalPathCallback, this);
        odom_sub_ = nh_.subscribe("odom", 1,
                                  &LocalPlannerNode::odomCallback, this);
        
        // 启动代价地图
        costmap_ros_->start();
        
        // 控制循环定时器
        control_timer_ = nh_.createTimer(
            ros::Duration(1.0 / control_frequency_),
            &LocalPlannerNode::controlLoop, this);
        
        ROS_INFO("[LocalPlannerNode] Initialized");
    }
    
    void globalPathCallback(const nav_msgs::Path::ConstPtr& path_msg)
    {
        ROS_INFO("[LocalPlannerNode] Received global path with %lu waypoints",
                 path_msg->poses.size());
        
        std::vector<geometry_msgs::PoseStamped> plan = path_msg->poses;
        
        if (dwa_planner_->setPlan(plan))
        {
            has_plan_ = true;
        }
        else
        {
            ROS_WARN("[LocalPlannerNode] Failed to set plan");
            has_plan_ = false;
        }
    }
    
    void odomCallback(const nav_msgs::Odometry::ConstPtr& odom_msg)
    {
        current_vel_ = odom_msg->twist.twist;
    }
    
    void controlLoop(const ros::TimerEvent& event)
    {
        if (!has_plan_)
        {
            return;
        }
        
        // 检查是否到达目标
        if (dwa_planner_->isGoalReached())
        {
            ROS_INFO_THROTTLE(1.0, "[LocalPlannerNode] Goal reached!");
            geometry_msgs::Twist stop_cmd;
            cmd_vel_pub_.publish(stop_cmd);
            publishStatus(PlannerStatus::STATUS_SUCCESS, true);
            has_plan_ = false;
            return;
        }
        
        // 计算速度命令
        geometry_msgs::Twist cmd_vel;
        if (dwa_planner_->computeVelocityCommands(cmd_vel))
        {
            cmd_vel_pub_.publish(cmd_vel);
            publishStatus(PlannerStatus::STATUS_PLANNING, false);
        }
        else
        {
            ROS_WARN_THROTTLE(1.0, "[LocalPlannerNode] Failed to compute velocity commands");
            geometry_msgs::Twist stop_cmd;
            cmd_vel_pub_.publish(stop_cmd);
            publishStatus(PlannerStatus::STATUS_FAILED, false);
        }
    }
    
    void publishStatus(int8_t status_code, bool goal_reached)
    {
        PlannerStatus status;
        status.header.stamp = ros::Time::now();
        status.status = status_code;
        status.planner_type = PlannerStatus::PLANNER_LOCAL;
        status.algorithm_name = dwa_planner_->getAlgorithmName();
        
        LocalPlannerStats stats = dwa_planner_->getStats();
        status.planning_time = stats.compute_time;
        
        status_pub_.publish(status);
    }

private:
    ros::NodeHandle nh_;
    ros::NodeHandle private_nh_;
    
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    
    costmap_2d::Costmap2DROS* costmap_ros_;
    
    std::shared_ptr<DWALocalPlanner> dwa_planner_;
    
    ros::Publisher cmd_vel_pub_;
    ros::Publisher status_pub_;
    
    ros::Subscriber global_path_sub_;
    ros::Subscriber odom_sub_;
    
    ros::Timer control_timer_;
    
    geometry_msgs::Twist current_vel_;
    
    std::string global_frame_;
    std::string robot_frame_;
    double control_frequency_;
    bool has_plan_;
};

}  // namespace autonomous_navigation

int main(int argc, char** argv)
{
    ros::init(argc, argv, "local_planner_node");
    
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");
    
    ROS_INFO("===========================================");
    ROS_INFO("    Local Planner Node Starting...");
    ROS_INFO("===========================================");
    
    try
    {
        autonomous_navigation::LocalPlannerNode node(nh, private_nh);
        
        ROS_INFO("[LocalPlannerNode] Node initialized successfully");
        ROS_INFO("[LocalPlannerNode] Subscribed topics:");
        ROS_INFO("  - global_path (nav_msgs/Path)");
        ROS_INFO("  - odom (nav_msgs/Odometry)");
        ROS_INFO("[LocalPlannerNode] Published topics:");
        ROS_INFO("  - cmd_vel (geometry_msgs/Twist)");
        ROS_INFO("  - local_planner_status (PlannerStatus)");
        ROS_INFO("===========================================");
        
        ros::spin();
    }
    catch (const std::exception& e)
    {
        ROS_FATAL("[LocalPlannerNode] Exception: %s", e.what());
        return 1;
    }
    
    return 0;
}
