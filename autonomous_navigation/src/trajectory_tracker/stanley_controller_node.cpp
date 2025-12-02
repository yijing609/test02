/**
 * @file stanley_controller_node.cpp
 * @brief Stanley轨迹跟踪控制器ROS节点入口
 * @details 提供Stanley轨迹跟踪的独立节点
 * 
 * @author Developer
 * @date 2024
 * @version 1.0
 */

#include <ros/ros.h>
#include "autonomous_navigation/trajectory_tracker/stanley_controller.h"

int main(int argc, char** argv)
{
    ros::init(argc, argv, "stanley_controller_node");
    
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");
    
    ROS_INFO("===========================================");
    ROS_INFO("    Stanley Controller Node Starting...");
    ROS_INFO("===========================================");
    
    try
    {
        autonomous_navigation::StanleyController controller(nh, private_nh);
        
        ROS_INFO("[StanleyController] Node initialized successfully");
        ROS_INFO("[StanleyController] Subscribed topics:");
        ROS_INFO("  - path (nav_msgs/Path)");
        ROS_INFO("  - odom (nav_msgs/Odometry)");
        ROS_INFO("[StanleyController] Published topics:");
        ROS_INFO("  - cmd_vel (geometry_msgs/Twist)");
        ROS_INFO("  - stanley_status (StanleyStatus)");
        ROS_INFO("  - stanley_visualization (visualization_msgs/MarkerArray)");
        ROS_INFO("  - stanley_target_point (geometry_msgs/PoseStamped)");
        ROS_INFO("===========================================");
        
        ros::spin();
    }
    catch (const std::exception& e)
    {
        ROS_FATAL("[StanleyController] Exception: %s", e.what());
        return 1;
    }
    
    return 0;
}
