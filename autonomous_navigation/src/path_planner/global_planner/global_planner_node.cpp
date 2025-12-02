/**
 * @file global_planner_node.cpp
 * @brief 全局路径规划器ROS节点入口
 * @details 提供全局路径规划的独立节点
 * 
 * @author Developer
 * @date 2024
 * @version 1.0
 */

#include <ros/ros.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Path.h>
#include <nav_msgs/GetPlan.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <visualization_msgs/Marker.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <costmap_2d/costmap_2d_ros.h>

#include "autonomous_navigation/path_planner/global_planner/astar_planner.h"
#include "autonomous_navigation/path_planner/global_planner/dijkstra_planner.h"
#include "autonomous_navigation/GetPath.h"
#include "autonomous_navigation/PlannerStatus.h"

namespace autonomous_navigation
{

/**
 * @brief 全局路径规划器节点类
 */
class GlobalPlannerNode
{
public:
    GlobalPlannerNode(ros::NodeHandle& nh, ros::NodeHandle& private_nh)
        : nh_(nh)
        , private_nh_(private_nh)
        , tf_buffer_()
        , tf_listener_(tf_buffer_)
        , costmap_ros_(nullptr)
        , current_algorithm_("astar")
    {
        initialize();
    }
    
    ~GlobalPlannerNode()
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
        private_nh_.param<std::string>("algorithm", current_algorithm_, "astar");
        private_nh_.param<std::string>("global_frame", global_frame_, "map");
        private_nh_.param<std::string>("robot_frame", robot_frame_, "base_link");
        private_nh_.param<double>("publish_rate", publish_rate_, 1.0);
        
        // 初始化代价地图
        costmap_ros_ = new costmap_2d::Costmap2DROS("global_costmap", tf_buffer_);
        costmap_ros_->pause();
        
        // 初始化规划器
        astar_planner_ = std::make_shared<AStarGlobalPlanner>();
        astar_planner_->initialize("astar_planner", costmap_ros_);
        
        dijkstra_planner_ = std::make_shared<DijkstraGlobalPlanner>();
        dijkstra_planner_->initialize("dijkstra_planner", costmap_ros_);
        
        // 设置当前规划器
        if (current_algorithm_ == "dijkstra")
        {
            current_planner_ = dijkstra_planner_;
        }
        else
        {
            current_planner_ = astar_planner_;
        }
        
        // 发布者
        path_pub_ = nh_.advertise<nav_msgs::Path>("global_path", 1, true);
        status_pub_ = nh_.advertise<PlannerStatus>("global_planner_status", 1);
        marker_pub_ = nh_.advertise<visualization_msgs::Marker>("global_path_marker", 1);
        
        // 订阅者
        goal_sub_ = nh_.subscribe("move_base_simple/goal", 1,
                                  &GlobalPlannerNode::goalCallback, this);
        initial_pose_sub_ = nh_.subscribe("initialpose", 1,
                                          &GlobalPlannerNode::initialPoseCallback, this);
        
        // 服务
        get_path_srv_ = nh_.advertiseService("get_global_path",
                                             &GlobalPlannerNode::getPathServiceCallback, this);
        make_plan_srv_ = nh_.advertiseService("make_plan",
                                              &GlobalPlannerNode::makePlanServiceCallback, this);
        
        // 启动代价地图
        costmap_ros_->start();
        
        ROS_INFO("[GlobalPlannerNode] Initialized with algorithm: %s",
                 current_algorithm_.c_str());
    }
    
    void goalCallback(const geometry_msgs::PoseStamped::ConstPtr& goal_msg)
    {
        ROS_INFO("[GlobalPlannerNode] Received new goal");
        
        // 获取机器人当前位置
        geometry_msgs::PoseStamped start;
        if (!getCurrentPose(start))
        {
            ROS_ERROR("[GlobalPlannerNode] Failed to get current pose");
            return;
        }
        
        // 规划路径
        std::vector<geometry_msgs::PoseStamped> plan;
        if (current_planner_->makePlan(start, *goal_msg, plan))
        {
            // 发布路径
            nav_msgs::Path path_msg;
            path_msg.header.stamp = ros::Time::now();
            path_msg.header.frame_id = global_frame_;
            path_msg.poses = plan;
            path_pub_.publish(path_msg);
            
            // 发布可视化
            publishPathMarker(plan);
            
            // 发布状态
            publishStatus(PlannerStatus::STATUS_SUCCESS, plan);
            
            ROS_INFO("[GlobalPlannerNode] Path published with %lu waypoints",
                     plan.size());
        }
        else
        {
            ROS_WARN("[GlobalPlannerNode] Failed to find path");
            publishStatus(PlannerStatus::STATUS_FAILED, {});
        }
    }
    
    void initialPoseCallback(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg)
    {
        ROS_INFO("[GlobalPlannerNode] Received initial pose");
        // 可以用于记录起始位置
    }
    
    bool getPathServiceCallback(GetPath::Request& req, GetPath::Response& res)
    {
        // 选择算法
        std::shared_ptr<GlobalPlannerInterface> planner;
        if (req.global_algorithm == "dijkstra")
        {
            planner = dijkstra_planner_;
        }
        else if (req.global_algorithm == "astar" || req.global_algorithm.empty())
        {
            planner = astar_planner_;
        }
        else
        {
            res.success = false;
            res.message = "Unknown algorithm: " + req.global_algorithm;
            return true;
        }
        
        // 规划路径
        std::vector<geometry_msgs::PoseStamped> plan;
        if (planner->makePlan(req.start, req.goal, plan))
        {
            nav_msgs::Path path_msg;
            path_msg.header.stamp = ros::Time::now();
            path_msg.header.frame_id = global_frame_;
            path_msg.poses = plan;
            
            res.global_path = path_msg;
            res.success = true;
            res.message = "Path found";
            
            // 填充状态
            PlannerStats stats = planner->getStats();
            res.status.header.stamp = ros::Time::now();
            res.status.status = PlannerStatus::STATUS_SUCCESS;
            res.status.planner_type = PlannerStatus::PLANNER_GLOBAL;
            res.status.algorithm_name = planner->getAlgorithmName();
            res.status.path_length = plan.size();
            res.status.path_distance = stats.path_distance;
            res.status.planning_time = stats.planning_time;
            res.status.start_pose = req.start;
            res.status.goal_pose = req.goal;
            
            // 发布路径
            path_pub_.publish(path_msg);
            publishPathMarker(plan);
        }
        else
        {
            res.success = false;
            res.message = "Failed to find path";
            res.status.status = PlannerStatus::STATUS_FAILED;
        }
        
        return true;
    }
    
    bool makePlanServiceCallback(nav_msgs::GetPlan::Request& req,
                                 nav_msgs::GetPlan::Response& res)
    {
        std::vector<geometry_msgs::PoseStamped> plan;
        if (current_planner_->makePlan(req.start, req.goal, plan))
        {
            res.plan.header.stamp = ros::Time::now();
            res.plan.header.frame_id = global_frame_;
            res.plan.poses = plan;
            return true;
        }
        return false;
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
            ROS_WARN("[GlobalPlannerNode] Transform error: %s", ex.what());
            return false;
        }
    }
    
    void publishPathMarker(const std::vector<geometry_msgs::PoseStamped>& plan)
    {
        visualization_msgs::Marker marker;
        marker.header.frame_id = global_frame_;
        marker.header.stamp = ros::Time::now();
        marker.ns = "global_path";
        marker.id = 0;
        marker.type = visualization_msgs::Marker::LINE_STRIP;
        marker.action = visualization_msgs::Marker::ADD;
        marker.scale.x = 0.05;
        marker.color.r = 0.0;
        marker.color.g = 1.0;
        marker.color.b = 0.0;
        marker.color.a = 1.0;
        marker.lifetime = ros::Duration(0);
        
        for (const auto& pose : plan)
        {
            marker.points.push_back(pose.pose.position);
        }
        
        marker_pub_.publish(marker);
    }
    
    void publishStatus(int8_t status_code,
                      const std::vector<geometry_msgs::PoseStamped>& plan)
    {
        PlannerStatus status;
        status.header.stamp = ros::Time::now();
        status.status = status_code;
        status.planner_type = PlannerStatus::PLANNER_GLOBAL;
        status.algorithm_name = current_planner_->getAlgorithmName();
        
        if (!plan.empty())
        {
            PlannerStats stats = current_planner_->getStats();
            status.path_length = plan.size();
            status.path_distance = stats.path_distance;
            status.planning_time = stats.planning_time;
        }
        
        status_pub_.publish(status);
    }

private:
    ros::NodeHandle nh_;
    ros::NodeHandle private_nh_;
    
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    
    costmap_2d::Costmap2DROS* costmap_ros_;
    
    std::shared_ptr<AStarGlobalPlanner> astar_planner_;
    std::shared_ptr<DijkstraGlobalPlanner> dijkstra_planner_;
    std::shared_ptr<GlobalPlannerInterface> current_planner_;
    
    ros::Publisher path_pub_;
    ros::Publisher status_pub_;
    ros::Publisher marker_pub_;
    
    ros::Subscriber goal_sub_;
    ros::Subscriber initial_pose_sub_;
    
    ros::ServiceServer get_path_srv_;
    ros::ServiceServer make_plan_srv_;
    
    std::string current_algorithm_;
    std::string global_frame_;
    std::string robot_frame_;
    double publish_rate_;
};

}  // namespace autonomous_navigation

int main(int argc, char** argv)
{
    ros::init(argc, argv, "global_planner_node");
    
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");
    
    ROS_INFO("===========================================");
    ROS_INFO("    Global Planner Node Starting...");
    ROS_INFO("===========================================");
    
    try
    {
        autonomous_navigation::GlobalPlannerNode node(nh, private_nh);
        
        ROS_INFO("[GlobalPlannerNode] Node initialized successfully");
        ROS_INFO("[GlobalPlannerNode] Subscribed topics:");
        ROS_INFO("  - move_base_simple/goal (geometry_msgs/PoseStamped)");
        ROS_INFO("[GlobalPlannerNode] Published topics:");
        ROS_INFO("  - global_path (nav_msgs/Path)");
        ROS_INFO("  - global_planner_status (PlannerStatus)");
        ROS_INFO("[GlobalPlannerNode] Services:");
        ROS_INFO("  - get_global_path (GetPath)");
        ROS_INFO("  - make_plan (nav_msgs/GetPlan)");
        ROS_INFO("===========================================");
        
        ros::spin();
    }
    catch (const std::exception& e)
    {
        ROS_FATAL("[GlobalPlannerNode] Exception: %s", e.what());
        return 1;
    }
    
    return 0;
}
