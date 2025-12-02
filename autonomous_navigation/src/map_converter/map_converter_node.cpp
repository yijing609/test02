/**
 * @file map_converter_node.cpp
 * @brief 地图转换器ROS节点入口
 * @details 提供三维地图转二维地图的独立节点
 * 
 * @author Developer
 * @date 2024
 * @version 1.0
 */

#include <ros/ros.h>
#include "autonomous_navigation/map_converter/map_converter.h"

int main(int argc, char** argv)
{
    ros::init(argc, argv, "map_converter_node");
    
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");
    
    ROS_INFO("===========================================");
    ROS_INFO("    Map Converter Node Starting...");
    ROS_INFO("===========================================");
    
    try
    {
        autonomous_navigation::MapConverter converter(nh, private_nh);
        
        ROS_INFO("[MapConverter] Node initialized successfully");
        ROS_INFO("[MapConverter] Subscribed topics:");
        ROS_INFO("  - input_pointcloud (sensor_msgs/PointCloud2)");
        ROS_INFO("  - input_octomap (octomap_msgs/Octomap)");
        ROS_INFO("[MapConverter] Published topics:");
        ROS_INFO("  - output_occupancy_grid (nav_msgs/OccupancyGrid)");
        ROS_INFO("  - map_converter_status (MapConverterStatus)");
        ROS_INFO("[MapConverter] Services:");
        ROS_INFO("  - convert_map (ConvertMap)");
        ROS_INFO("===========================================");
        
        // 使用多线程Spinner以处理回调
        ros::MultiThreadedSpinner spinner(4);
        spinner.spin();
    }
    catch (const std::exception& e)
    {
        ROS_FATAL("[MapConverter] Exception: %s", e.what());
        return 1;
    }
    
    return 0;
}
