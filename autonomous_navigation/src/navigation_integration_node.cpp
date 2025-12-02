/**
 * @file navigation_integration_node.cpp
 * @brief 导航系统集成节点
 * @details 集成地图转换、路径规划和轨迹跟踪的完整导航流程
 * 
 * @author Developer
 * @date 2024
 * @version 1.0
 */

#include <ros/ros.h>
#include <actionlib/server/simple_action_server.h>
#include <actionlib/client/simple_action_client.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <nav_msgs/Path.h>
#include <nav_msgs/OccupancyGrid.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <std_srvs/Empty.h>
#include <tf2_ros/transform_listener.h>

#include "autonomous_navigation/map_converter/map_converter.h"
#include "autonomous_navigation/path_planner/global_planner/astar_planner.h"
#include "autonomous_navigation/path_planner/local_planner/dwa_planner.h"
#include "autonomous_navigation/trajectory_tracker/stanley_controller.h"
#include "autonomous_navigation/GetPath.h"
#include "autonomous_navigation/SetGoal.h"

namespace autonomous_navigation
{

/**
 * @brief 导航集成节点类
 * @details 将所有模块集成，提供完整的导航功能
 */
class NavigationIntegrationNode
{
public:
    NavigationIntegrationNode(ros::NodeHandle& nh, ros::NodeHandle& private_nh)
        : nh_(nh)
        , private_nh_(private_nh)
        , tf_buffer_()
        , tf_listener_(tf_buffer_)
        , costmap_ros_(nullptr)
        , navigation_active_(false)
    {
        initialize();
    }
    
    ~NavigationIntegrationNode()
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
        private_nh_.param<bool>("use_stanley_tracker", use_stanley_tracker_, true);
        private_nh_.param<double>("control_frequency", control_frequency_, 20.0);
        
        // 初始化地图转换器
        ros::NodeHandle map_converter_nh(nh_, "map_converter");
        ros::NodeHandle map_converter_private_nh(private_nh_, "map_converter");
        map_converter_ = std::make_shared<MapConverter>(map_converter_nh, map_converter_private_nh);
        
        // 初始化代价地图
        costmap_ros_ = new costmap_2d::Costmap2DROS("navigation_costmap", tf_buffer_);
        costmap_ros_->pause();
        
        // 初始化全局规划器
        global_planner_ = std::make_shared<AStarGlobalPlanner>();
        global_planner_->initialize("astar_global_planner", costmap_ros_);
        
        // 初始化局部规划器
        local_planner_ = std::make_shared<DWALocalPlanner>();
        local_planner_->initialize("dwa_local_planner", &tf_buffer_, costmap_ros_);
        
        // 初始化Stanley控制器
        ros::NodeHandle stanley_nh(nh_, "stanley_controller");
        ros::NodeHandle stanley_private_nh(private_nh_, "stanley_controller");
        stanley_controller_ = std::make_shared<StanleyController>(stanley_nh, stanley_private_nh);
        
        // 发布者
        cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("cmd_vel", 1);
        global_path_pub_ = nh_.advertise<nav_msgs::Path>("global_path", 1, true);
        local_path_pub_ = nh_.advertise<nav_msgs::Path>("local_path", 1);
        
        // 订阅者
        goal_sub_ = nh_.subscribe("move_base_simple/goal", 1,
                                  &NavigationIntegrationNode::goalCallback, this);
        map_sub_ = nh_.subscribe("map", 1,
                                 &NavigationIntegrationNode::mapCallback, this);
        
        // 服务
        set_goal_srv_ = nh_.advertiseService("set_navigation_goal",
                                             &NavigationIntegrationNode::setGoalCallback, this);
        cancel_srv_ = nh_.advertiseService("cancel_navigation",
                                           &NavigationIntegrationNode::cancelCallback, this);
        
        // 启动代价地图
        costmap_ros_->start();
        
        // 控制循环定时器
        control_timer_ = nh_.createTimer(
            ros::Duration(1.0 / control_frequency_),
            &NavigationIntegrationNode::controlLoop, this);
        
        ROS_INFO("[NavigationIntegration] Initialized");
        ROS_INFO("[NavigationIntegration] Use Stanley tracker: %s",
                 use_stanley_tracker_ ? "true" : "false");
    }
    
    void goalCallback(const geometry_msgs::PoseStamped::ConstPtr& goal_msg)
    {
        ROS_INFO("[NavigationIntegration] Received new goal");
        
        // 获取当前位置
        geometry_msgs::PoseStamped start;
        if (!getCurrentPose(start))
        {
            ROS_ERROR("[NavigationIntegration] Failed to get current pose");
            return;
        }
        
        // 全局路径规划
        std::vector<geometry_msgs::PoseStamped> global_plan;
        if (!global_planner_->makePlan(start, *goal_msg, global_plan))
        {
            ROS_ERROR("[NavigationIntegration] Failed to find global path");
            return;
        }
        
        // 发布全局路径
        nav_msgs::Path path_msg;
        path_msg.header.stamp = ros::Time::now();
        path_msg.header.frame_id = global_frame_;
        path_msg.poses = global_plan;
        global_path_pub_.publish(path_msg);
        
        // 设置路径到相应的跟踪器
        if (use_stanley_tracker_)
        {
            stanley_controller_->setPath(global_plan);
        }
        else
        {
            local_planner_->setPlan(global_plan);
        }
        
        current_goal_ = *goal_msg;
        navigation_active_ = true;
        
        ROS_INFO("[NavigationIntegration] Navigation started with %lu waypoints",
                 global_plan.size());
    }
    
    void mapCallback(const nav_msgs::OccupancyGrid::ConstPtr& map_msg)
    {
        // 可以在这里处理地图更新
        ROS_DEBUG("[NavigationIntegration] Received map update");
    }
    
    bool setGoalCallback(SetGoal::Request& req, SetGoal::Response& res)
    {
        ROS_INFO("[NavigationIntegration] Set goal service called");
        
        // 更新Stanley参数（如果请求）
        if (req.override_stanley_params)
        {
            StanleyParams params = stanley_controller_->getParams();
            params.k_gain = req.k_gain;
            params.k_soft = req.k_soft;
            params.max_speed = req.max_speed;
            stanley_controller_->setParams(params);
        }
        
        // 获取当前位置
        geometry_msgs::PoseStamped start;
        if (!getCurrentPose(start))
        {
            res.accepted = false;
            res.message = "Failed to get current pose";
            return true;
        }
        
        // 全局路径规划
        std::vector<geometry_msgs::PoseStamped> global_plan;
        if (!global_planner_->makePlan(start, req.goal, global_plan))
        {
            res.accepted = false;
            res.message = "Failed to find global path";
            return true;
        }
        
        // 发布全局路径
        nav_msgs::Path path_msg;
        path_msg.header.stamp = ros::Time::now();
        path_msg.header.frame_id = global_frame_;
        path_msg.poses = global_plan;
        global_path_pub_.publish(path_msg);
        
        // 设置路径
        bool use_stanley = req.use_stanley_tracker;
        if (use_stanley)
        {
            stanley_controller_->setPath(global_plan);
        }
        else
        {
            local_planner_->setPlan(global_plan);
        }
        
        current_goal_ = req.goal;
        navigation_active_ = true;
        use_stanley_tracker_ = use_stanley;
        
        // 估计到达时间和距离
        PlannerStats stats = global_planner_->getStats();
        res.estimated_distance = stats.path_distance;
        
        StanleyParams params = stanley_controller_->getParams();
        res.estimated_time = stats.path_distance / params.target_speed;
        
        res.accepted = true;
        res.message = "Navigation goal accepted";
        
        return true;
    }
    
    bool cancelCallback(std_srvs::Empty::Request& req, std_srvs::Empty::Response& res)
    {
        ROS_INFO("[NavigationIntegration] Cancel navigation");
        
        navigation_active_ = false;
        
        // 发送停止命令
        geometry_msgs::Twist stop_cmd;
        cmd_vel_pub_.publish(stop_cmd);
        
        // 重置控制器
        if (use_stanley_tracker_)
        {
            stanley_controller_->reset();
        }
        
        return true;
    }
    
    void controlLoop(const ros::TimerEvent& event)
    {
        if (!navigation_active_)
        {
            return;
        }
        
        // 检查是否到达目标
        bool goal_reached = false;
        if (use_stanley_tracker_)
        {
            goal_reached = stanley_controller_->isGoalReached();
        }
        else
        {
            goal_reached = local_planner_->isGoalReached();
        }
        
        if (goal_reached)
        {
            ROS_INFO("[NavigationIntegration] Goal reached!");
            navigation_active_ = false;
            
            // 发送停止命令
            geometry_msgs::Twist stop_cmd;
            cmd_vel_pub_.publish(stop_cmd);
            
            return;
        }
        
        // 计算并发布速度命令
        if (!use_stanley_tracker_)
        {
            geometry_msgs::Twist cmd_vel;
            if (local_planner_->computeVelocityCommands(cmd_vel))
            {
                cmd_vel_pub_.publish(cmd_vel);
            }
            else
            {
                ROS_WARN_THROTTLE(1.0, "[NavigationIntegration] Local planner failed");
                geometry_msgs::Twist stop_cmd;
                cmd_vel_pub_.publish(stop_cmd);
            }
        }
        // Stanley控制器有自己的控制循环
    }
    
    bool getCurrentPose(geometry_msgs::PoseStamped& pose)
    {
        try
        {
            geometry_msgs::TransformStamped transform = tf_buffer_.lookupTransform(
                global_frame_, robot_frame_, ros::Time(0), ros::Duration(1.0));
            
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
            ROS_WARN("[NavigationIntegration] Transform error: %s", ex.what());
            return false;
        }
    }

private:
    ros::NodeHandle nh_;
    ros::NodeHandle private_nh_;
    
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    
    costmap_2d::Costmap2DROS* costmap_ros_;
    
    // 模块
    std::shared_ptr<MapConverter> map_converter_;
    std::shared_ptr<AStarGlobalPlanner> global_planner_;
    std::shared_ptr<DWALocalPlanner> local_planner_;
    std::shared_ptr<StanleyController> stanley_controller_;
    
    // 发布者
    ros::Publisher cmd_vel_pub_;
    ros::Publisher global_path_pub_;
    ros::Publisher local_path_pub_;
    
    // 订阅者
    ros::Subscriber goal_sub_;
    ros::Subscriber map_sub_;
    
    // 服务
    ros::ServiceServer set_goal_srv_;
    ros::ServiceServer cancel_srv_;
    
    // 定时器
    ros::Timer control_timer_;
    
    // 参数
    std::string global_frame_;
    std::string robot_frame_;
    bool use_stanley_tracker_;
    double control_frequency_;
    
    // 状态
    geometry_msgs::PoseStamped current_goal_;
    bool navigation_active_;
};

}  // namespace autonomous_navigation

int main(int argc, char** argv)
{
    ros::init(argc, argv, "navigation_integration_node");
    
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");
    
    ROS_INFO("===========================================");
    ROS_INFO("    Navigation Integration Node Starting...");
    ROS_INFO("===========================================");
    
    try
    {
        autonomous_navigation::NavigationIntegrationNode node(nh, private_nh);
        
        ROS_INFO("[NavigationIntegration] Node initialized successfully");
        ROS_INFO("[NavigationIntegration] Services:");
        ROS_INFO("  - set_navigation_goal (SetGoal)");
        ROS_INFO("  - cancel_navigation (std_srvs/Empty)");
        ROS_INFO("===========================================");
        
        ros::MultiThreadedSpinner spinner(4);
        spinner.spin();
    }
    catch (const std::exception& e)
    {
        ROS_FATAL("[NavigationIntegration] Exception: %s", e.what());
        return 1;
    }
    
    return 0;
}
