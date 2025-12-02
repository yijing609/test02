/**
 * @file map_converter.h
 * @brief 三维地图转二维地图转换器头文件
 * @details 支持将点云地图和OctoMap转换为二维占据栅格地图
 * 
 * @author Developer
 * @date 2024
 * @version 1.0
 */

#ifndef AUTONOMOUS_NAVIGATION_MAP_CONVERTER_H
#define AUTONOMOUS_NAVIGATION_MAP_CONVERTER_H

#include <ros/ros.h>
#include <nav_msgs/OccupancyGrid.h>
#include <sensor_msgs/PointCloud2.h>
#include <octomap_msgs/Octomap.h>
#include <octomap/octomap.h>
#include <octomap/OcTree.h>
#include <octomap_msgs/conversions.h>

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/passthrough.h>

#include <dynamic_reconfigure/server.h>
#include <autonomous_navigation/MapConverterConfig.h>
#include <autonomous_navigation/MapConverterStatus.h>
#include <autonomous_navigation/ConvertMap.h>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>

#include <mutex>
#include <memory>
#include <string>
#include <vector>

namespace autonomous_navigation
{

/**
 * @brief 地图转换器参数结构体
 */
struct MapConverterParams
{
    // 地图参数
    double resolution;           ///< 地图分辨率 (m/cell)
    double height_min;           ///< 最小高度阈值 (m)
    double height_max;           ///< 最大高度阈值 (m)
    double occupied_threshold;   ///< 占据阈值
    double free_threshold;       ///< 空闲阈值
    
    // 点云滤波参数
    double voxel_leaf_size;      ///< 体素滤波叶大小 (m)
    int statistical_mean_k;      ///< 统计滤波邻居数
    double statistical_std_dev;  ///< 统计滤波标准差倍数
    
    // 地图边界
    double map_padding;          ///< 地图边界扩展 (m)
    
    // 未知区域处理模式: 0-空闲, 1-占据, 2-未知
    int unknown_mode;
    
    // 障碍物膨胀半径
    double inflation_radius;
    
    // 输入源: 0-点云, 1-OctoMap
    int input_source;
    
    // 发布频率
    double publish_rate;
    
    MapConverterParams()
        : resolution(0.05)
        , height_min(0.1)
        , height_max(2.0)
        , occupied_threshold(0.65)
        , free_threshold(0.25)
        , voxel_leaf_size(0.05)
        , statistical_mean_k(50)
        , statistical_std_dev(1.0)
        , map_padding(1.0)
        , unknown_mode(2)
        , inflation_radius(0.3)
        , input_source(0)
        , publish_rate(1.0)
    {}
};

/**
 * @brief 地图转换器类
 * @details 将三维点云地图或OctoMap转换为二维占据栅格地图
 */
class MapConverter
{
public:
    using PointT = pcl::PointXYZ;
    using PointCloudT = pcl::PointCloud<PointT>;
    
    /**
     * @brief 构造函数
     */
    MapConverter();
    
    /**
     * @brief 带ROS节点句柄的构造函数
     * @param nh 节点句柄
     * @param private_nh 私有节点句柄
     */
    MapConverter(ros::NodeHandle& nh, ros::NodeHandle& private_nh);
    
    /**
     * @brief 析构函数
     */
    ~MapConverter();
    
    /**
     * @brief 初始化地图转换器
     * @param nh 节点句柄
     * @param private_nh 私有节点句柄
     * @return 是否初始化成功
     */
    bool initialize(ros::NodeHandle& nh, ros::NodeHandle& private_nh);
    
    /**
     * @brief 将点云转换为占据栅格地图
     * @param cloud 输入点云
     * @param grid 输出占据栅格地图
     * @return 是否转换成功
     */
    bool convertPointCloudToOccupancyGrid(
        const PointCloudT::Ptr& cloud,
        nav_msgs::OccupancyGrid& grid);
    
    /**
     * @brief 将点云消息转换为占据栅格地图
     * @param cloud_msg 输入点云消息
     * @param grid 输出占据栅格地图
     * @return 是否转换成功
     */
    bool convertPointCloud2ToOccupancyGrid(
        const sensor_msgs::PointCloud2& cloud_msg,
        nav_msgs::OccupancyGrid& grid);
    
    /**
     * @brief 将OctoMap转换为占据栅格地图
     * @param octomap 输入OctoMap
     * @param grid 输出占据栅格地图
     * @return 是否转换成功
     */
    bool convertOctomapToOccupancyGrid(
        const octomap::OcTree* octomap,
        nav_msgs::OccupancyGrid& grid);
    
    /**
     * @brief 将OctoMap消息转换为占据栅格地图
     * @param octomap_msg 输入OctoMap消息
     * @param grid 输出占据栅格地图
     * @return 是否转换成功
     */
    bool convertOctomapMsgToOccupancyGrid(
        const octomap_msgs::Octomap& octomap_msg,
        nav_msgs::OccupancyGrid& grid);
    
    /**
     * @brief 从文件加载点云并转换
     * @param file_path 点云文件路径
     * @param grid 输出占据栅格地图
     * @return 是否成功
     */
    bool loadPointCloudAndConvert(
        const std::string& file_path,
        nav_msgs::OccupancyGrid& grid);
    
    /**
     * @brief 从文件加载OctoMap并转换
     * @param file_path OctoMap文件路径
     * @param grid 输出占据栅格地图
     * @return 是否成功
     */
    bool loadOctomapAndConvert(
        const std::string& file_path,
        nav_msgs::OccupancyGrid& grid);
    
    /**
     * @brief 保存占据栅格地图到文件
     * @param grid 占据栅格地图
     * @param file_path 输出文件路径
     * @return 是否成功
     */
    bool saveOccupancyGrid(
        const nav_msgs::OccupancyGrid& grid,
        const std::string& file_path);
    
    /**
     * @brief 设置参数
     * @param params 参数结构体
     */
    void setParams(const MapConverterParams& params);
    
    /**
     * @brief 获取当前参数
     * @return 参数结构体
     */
    MapConverterParams getParams() const;
    
    /**
     * @brief 获取最新的占据栅格地图
     * @return 占据栅格地图
     */
    nav_msgs::OccupancyGrid getLatestOccupancyGrid() const;
    
    /**
     * @brief 获取转换状态
     * @return 状态消息
     */
    MapConverterStatus getStatus() const;
    
    /**
     * @brief 检查是否有有效的地图
     * @return 是否有有效地图
     */
    bool hasValidMap() const;

private:
    /**
     * @brief 点云回调函数
     * @param cloud_msg 点云消息
     */
    void pointCloudCallback(const sensor_msgs::PointCloud2::ConstPtr& cloud_msg);
    
    /**
     * @brief OctoMap回调函数
     * @param octomap_msg OctoMap消息
     */
    void octomapCallback(const octomap_msgs::Octomap::ConstPtr& octomap_msg);
    
    /**
     * @brief 地图转换服务回调
     * @param req 请求
     * @param res 响应
     * @return 是否成功
     */
    bool convertMapServiceCallback(
        ConvertMap::Request& req,
        ConvertMap::Response& res);
    
    /**
     * @brief 动态参数重配置回调
     * @param config 配置
     * @param level 级别
     */
    void dynamicReconfigureCallback(
        MapConverterConfig& config,
        uint32_t level);
    
    /**
     * @brief 定时发布地图
     * @param event 定时器事件
     */
    void publishTimerCallback(const ros::TimerEvent& event);
    
    /**
     * @brief 点云预处理
     * @param cloud_in 输入点云
     * @param cloud_out 输出点云
     */
    void preprocessPointCloud(
        const PointCloudT::Ptr& cloud_in,
        PointCloudT::Ptr& cloud_out);
    
    /**
     * @brief 高度过滤
     * @param cloud_in 输入点云
     * @param cloud_out 输出点云
     */
    void filterByHeight(
        const PointCloudT::Ptr& cloud_in,
        PointCloudT::Ptr& cloud_out);
    
    /**
     * @brief 计算点云边界
     * @param cloud 点云
     * @param min_x 最小X
     * @param max_x 最大X
     * @param min_y 最小Y
     * @param max_y 最大Y
     */
    void computeCloudBounds(
        const PointCloudT::Ptr& cloud,
        double& min_x, double& max_x,
        double& min_y, double& max_y);
    
    /**
     * @brief 障碍物膨胀
     * @param grid 占据栅格地图
     */
    void inflateObstacles(nav_msgs::OccupancyGrid& grid);
    
    /**
     * @brief 更新状态
     * @param status_code 状态代码
     * @param error_msg 错误信息
     */
    void updateStatus(int8_t status_code, const std::string& error_msg = "");

private:
    // ROS相关
    ros::NodeHandle nh_;
    ros::NodeHandle private_nh_;
    
    // 订阅者
    ros::Subscriber pointcloud_sub_;
    ros::Subscriber octomap_sub_;
    
    // 发布者
    ros::Publisher occupancy_grid_pub_;
    ros::Publisher status_pub_;
    ros::Publisher visualization_pub_;
    
    // 服务
    ros::ServiceServer convert_map_srv_;
    
    // 定时器
    ros::Timer publish_timer_;
    
    // 动态参数服务器
    std::shared_ptr<dynamic_reconfigure::Server<MapConverterConfig>> dyn_reconf_server_;
    
    // TF
    tf2_ros::Buffer tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    
    // 参数
    MapConverterParams params_;
    
    // 数据
    nav_msgs::OccupancyGrid latest_grid_;
    MapConverterStatus status_;
    
    // 线程安全
    mutable std::mutex grid_mutex_;
    mutable std::mutex params_mutex_;
    
    // 状态标志
    bool initialized_;
    bool has_valid_map_;
    ros::Time last_conversion_time_;
    
    // 帧ID
    std::string map_frame_id_;
};

}  // namespace autonomous_navigation

#endif  // AUTONOMOUS_NAVIGATION_MAP_CONVERTER_H
