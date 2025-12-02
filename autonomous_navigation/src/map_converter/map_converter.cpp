/**
 * @file map_converter.cpp
 * @brief 三维地图转二维地图转换器实现
 * @details 支持将点云地图和OctoMap转换为二维占据栅格地图
 * 
 * @author Developer
 * @date 2024
 * @version 1.0
 */

#include "autonomous_navigation/map_converter/map_converter.h"
#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <chrono>
#include <algorithm>
#include <cmath>

namespace autonomous_navigation
{

MapConverter::MapConverter()
    : initialized_(false)
    , has_valid_map_(false)
    , map_frame_id_("map")
{
}

MapConverter::MapConverter(ros::NodeHandle& nh, ros::NodeHandle& private_nh)
    : initialized_(false)
    , has_valid_map_(false)
    , map_frame_id_("map")
{
    initialize(nh, private_nh);
}

MapConverter::~MapConverter()
{
    if (publish_timer_.isValid())
    {
        publish_timer_.stop();
    }
}

bool MapConverter::initialize(ros::NodeHandle& nh, ros::NodeHandle& private_nh)
{
    nh_ = nh;
    private_nh_ = private_nh;
    
    // 初始化TF监听器
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(tf_buffer_);
    
    // 加载参数
    private_nh_.param<double>("resolution", params_.resolution, 0.05);
    private_nh_.param<double>("height_min", params_.height_min, 0.1);
    private_nh_.param<double>("height_max", params_.height_max, 2.0);
    private_nh_.param<double>("occupied_threshold", params_.occupied_threshold, 0.65);
    private_nh_.param<double>("free_threshold", params_.free_threshold, 0.25);
    private_nh_.param<double>("voxel_leaf_size", params_.voxel_leaf_size, 0.05);
    private_nh_.param<int>("statistical_mean_k", params_.statistical_mean_k, 50);
    private_nh_.param<double>("statistical_std_dev", params_.statistical_std_dev, 1.0);
    private_nh_.param<double>("map_padding", params_.map_padding, 1.0);
    private_nh_.param<int>("unknown_mode", params_.unknown_mode, 2);
    private_nh_.param<double>("inflation_radius", params_.inflation_radius, 0.3);
    private_nh_.param<int>("input_source", params_.input_source, 0);
    private_nh_.param<double>("publish_rate", params_.publish_rate, 1.0);
    private_nh_.param<std::string>("map_frame_id", map_frame_id_, "map");
    
    // 初始化订阅者
    pointcloud_sub_ = nh_.subscribe<sensor_msgs::PointCloud2>(
        "input_pointcloud", 1,
        &MapConverter::pointCloudCallback, this);
    
    octomap_sub_ = nh_.subscribe<octomap_msgs::Octomap>(
        "input_octomap", 1,
        &MapConverter::octomapCallback, this);
    
    // 初始化发布者
    occupancy_grid_pub_ = nh_.advertise<nav_msgs::OccupancyGrid>(
        "output_occupancy_grid", 1, true);  // latched
    
    status_pub_ = nh_.advertise<MapConverterStatus>(
        "map_converter_status", 1);
    
    // 初始化服务
    convert_map_srv_ = nh_.advertiseService(
        "convert_map",
        &MapConverter::convertMapServiceCallback, this);
    
    // 初始化动态参数服务器
    dyn_reconf_server_ = std::make_shared<dynamic_reconfigure::Server<MapConverterConfig>>(
        private_nh_);
    dyn_reconf_server_->setCallback(
        boost::bind(&MapConverter::dynamicReconfigureCallback, this, _1, _2));
    
    // 初始化发布定时器
    if (params_.publish_rate > 0)
    {
        publish_timer_ = nh_.createTimer(
            ros::Duration(1.0 / params_.publish_rate),
            &MapConverter::publishTimerCallback, this);
    }
    
    // 初始化状态
    status_.status = MapConverterStatus::STATUS_IDLE;
    status_.input_map_type = params_.input_source;
    
    initialized_ = true;
    ROS_INFO("[MapConverter] Initialized successfully");
    
    return true;
}

bool MapConverter::convertPointCloudToOccupancyGrid(
    const PointCloudT::Ptr& cloud,
    nav_msgs::OccupancyGrid& grid)
{
    if (!cloud || cloud->empty())
    {
        ROS_ERROR("[MapConverter] Input point cloud is empty");
        updateStatus(MapConverterStatus::STATUS_ERROR, "Input point cloud is empty");
        return false;
    }
    
    updateStatus(MapConverterStatus::STATUS_CONVERTING);
    auto start_time = std::chrono::high_resolution_clock::now();
    
    try
    {
        // 预处理点云
        PointCloudT::Ptr filtered_cloud(new PointCloudT);
        preprocessPointCloud(cloud, filtered_cloud);
        
        if (filtered_cloud->empty())
        {
            ROS_WARN("[MapConverter] Filtered point cloud is empty");
            updateStatus(MapConverterStatus::STATUS_ERROR, "Filtered point cloud is empty");
            return false;
        }
        
        // 高度过滤
        PointCloudT::Ptr height_filtered(new PointCloudT);
        filterByHeight(filtered_cloud, height_filtered);
        
        if (height_filtered->empty())
        {
            ROS_WARN("[MapConverter] Height filtered point cloud is empty");
            updateStatus(MapConverterStatus::STATUS_ERROR, "Height filtered point cloud is empty");
            return false;
        }
        
        // 计算边界
        double min_x, max_x, min_y, max_y;
        computeCloudBounds(height_filtered, min_x, max_x, min_y, max_y);
        
        // 添加边界扩展
        min_x -= params_.map_padding;
        max_x += params_.map_padding;
        min_y -= params_.map_padding;
        max_y += params_.map_padding;
        
        // 计算地图尺寸
        int width = static_cast<int>(std::ceil((max_x - min_x) / params_.resolution));
        int height = static_cast<int>(std::ceil((max_y - min_y) / params_.resolution));
        
        // 初始化占据栅格地图
        grid.header.stamp = ros::Time::now();
        grid.header.frame_id = map_frame_id_;
        grid.info.resolution = params_.resolution;
        grid.info.width = width;
        grid.info.height = height;
        grid.info.origin.position.x = min_x;
        grid.info.origin.position.y = min_y;
        grid.info.origin.position.z = 0.0;
        grid.info.origin.orientation.w = 1.0;
        
        // 初始化地图数据
        int default_value = -1;  // 未知
        if (params_.unknown_mode == 0)
        {
            default_value = 0;  // 空闲
        }
        else if (params_.unknown_mode == 1)
        {
            default_value = 100;  // 占据
        }
        grid.data.assign(width * height, default_value);
        
        // 创建计数器用于概率计算
        std::vector<int> hit_count(width * height, 0);
        std::vector<int> total_count(width * height, 0);
        
        // 遍历点云，更新栅格
        for (const auto& point : height_filtered->points)
        {
            int grid_x = static_cast<int>((point.x - min_x) / params_.resolution);
            int grid_y = static_cast<int>((point.y - min_y) / params_.resolution);
            
            if (grid_x >= 0 && grid_x < width && grid_y >= 0 && grid_y < height)
            {
                int idx = grid_y * width + grid_x;
                hit_count[idx]++;
                total_count[idx]++;
            }
        }
        
        // 计算占据概率并更新地图
        int occupied_cells = 0;
        int free_cells = 0;
        int unknown_cells = 0;
        
        for (int i = 0; i < width * height; i++)
        {
            if (total_count[i] > 0)
            {
                double occupancy = static_cast<double>(hit_count[i]) / total_count[i];
                if (occupancy >= params_.occupied_threshold)
                {
                    grid.data[i] = 100;  // 占据
                    occupied_cells++;
                }
                else if (occupancy <= params_.free_threshold)
                {
                    grid.data[i] = 0;  // 空闲
                    free_cells++;
                }
                else
                {
                    grid.data[i] = static_cast<int8_t>(occupancy * 100);
                }
            }
            else
            {
                if (grid.data[i] == -1)
                {
                    unknown_cells++;
                }
                else if (grid.data[i] == 0)
                {
                    free_cells++;
                }
                else
                {
                    occupied_cells++;
                }
            }
        }
        
        // 障碍物膨胀
        if (params_.inflation_radius > 0)
        {
            inflateObstacles(grid);
        }
        
        // 计算转换时间
        auto end_time = std::chrono::high_resolution_clock::now();
        double conversion_time = std::chrono::duration<double>(end_time - start_time).count();
        
        // 更新状态
        {
            std::lock_guard<std::mutex> lock(grid_mutex_);
            latest_grid_ = grid;
            has_valid_map_ = true;
            last_conversion_time_ = ros::Time::now();
            
            status_.map_resolution = params_.resolution;
            status_.map_width = width;
            status_.map_height = height;
            status_.map_origin = grid.info.origin;
            status_.conversion_time = conversion_time;
            status_.occupied_cells = occupied_cells;
            status_.free_cells = free_cells;
            status_.unknown_cells = unknown_cells;
        }
        
        updateStatus(MapConverterStatus::STATUS_COMPLETE);
        ROS_INFO("[MapConverter] Conversion complete: %dx%d grid, %.3fs",
                 width, height, conversion_time);
        
        return true;
    }
    catch (const std::exception& e)
    {
        ROS_ERROR("[MapConverter] Exception during conversion: %s", e.what());
        updateStatus(MapConverterStatus::STATUS_ERROR, e.what());
        return false;
    }
}

bool MapConverter::convertPointCloud2ToOccupancyGrid(
    const sensor_msgs::PointCloud2& cloud_msg,
    nav_msgs::OccupancyGrid& grid)
{
    PointCloudT::Ptr cloud(new PointCloudT);
    pcl::fromROSMsg(cloud_msg, *cloud);
    return convertPointCloudToOccupancyGrid(cloud, grid);
}

bool MapConverter::convertOctomapToOccupancyGrid(
    const octomap::OcTree* octree,
    nav_msgs::OccupancyGrid& grid)
{
    if (!octree)
    {
        ROS_ERROR("[MapConverter] Input OctoMap is null");
        updateStatus(MapConverterStatus::STATUS_ERROR, "Input OctoMap is null");
        return false;
    }
    
    updateStatus(MapConverterStatus::STATUS_CONVERTING);
    auto start_time = std::chrono::high_resolution_clock::now();
    
    try
    {
        // 获取OctoMap边界
        double min_x, min_y, min_z, max_x, max_y, max_z;
        octree->getMetricMin(min_x, min_y, min_z);
        octree->getMetricMax(max_x, max_y, max_z);
        
        // 添加边界扩展
        min_x -= params_.map_padding;
        max_x += params_.map_padding;
        min_y -= params_.map_padding;
        max_y += params_.map_padding;
        
        // 计算地图尺寸
        int width = static_cast<int>(std::ceil((max_x - min_x) / params_.resolution));
        int height = static_cast<int>(std::ceil((max_y - min_y) / params_.resolution));
        
        // 初始化占据栅格地图
        grid.header.stamp = ros::Time::now();
        grid.header.frame_id = map_frame_id_;
        grid.info.resolution = params_.resolution;
        grid.info.width = width;
        grid.info.height = height;
        grid.info.origin.position.x = min_x;
        grid.info.origin.position.y = min_y;
        grid.info.origin.position.z = 0.0;
        grid.info.origin.orientation.w = 1.0;
        
        // 初始化地图数据
        int default_value = -1;  // 未知
        if (params_.unknown_mode == 0)
        {
            default_value = 0;  // 空闲
        }
        else if (params_.unknown_mode == 1)
        {
            default_value = 100;  // 占据
        }
        grid.data.assign(width * height, default_value);
        
        // 计数器
        std::vector<int> occupied_count(width * height, 0);
        std::vector<int> free_count(width * height, 0);
        
        // 遍历OctoMap
        for (octomap::OcTree::leaf_iterator it = octree->begin_leafs();
             it != octree->end_leafs(); ++it)
        {
            octomap::point3d coord = it.getCoordinate();
            
            // 高度过滤
            if (coord.z() < params_.height_min || coord.z() > params_.height_max)
            {
                continue;
            }
            
            int grid_x = static_cast<int>((coord.x() - min_x) / params_.resolution);
            int grid_y = static_cast<int>((coord.y() - min_y) / params_.resolution);
            
            if (grid_x >= 0 && grid_x < width && grid_y >= 0 && grid_y < height)
            {
                int idx = grid_y * width + grid_x;
                
                if (octree->isNodeOccupied(*it))
                {
                    occupied_count[idx]++;
                }
                else
                {
                    free_count[idx]++;
                }
            }
        }
        
        // 计算占据概率并更新地图
        int total_occupied = 0;
        int total_free = 0;
        int total_unknown = 0;
        
        for (int i = 0; i < width * height; i++)
        {
            int total = occupied_count[i] + free_count[i];
            if (total > 0)
            {
                double occupancy = static_cast<double>(occupied_count[i]) / total;
                if (occupancy >= params_.occupied_threshold)
                {
                    grid.data[i] = 100;
                    total_occupied++;
                }
                else if (occupancy <= params_.free_threshold)
                {
                    grid.data[i] = 0;
                    total_free++;
                }
                else
                {
                    grid.data[i] = static_cast<int8_t>(occupancy * 100);
                }
            }
            else
            {
                if (grid.data[i] == -1)
                {
                    total_unknown++;
                }
                else if (grid.data[i] == 0)
                {
                    total_free++;
                }
                else
                {
                    total_occupied++;
                }
            }
        }
        
        // 障碍物膨胀
        if (params_.inflation_radius > 0)
        {
            inflateObstacles(grid);
        }
        
        // 计算转换时间
        auto end_time = std::chrono::high_resolution_clock::now();
        double conversion_time = std::chrono::duration<double>(end_time - start_time).count();
        
        // 更新状态
        {
            std::lock_guard<std::mutex> lock(grid_mutex_);
            latest_grid_ = grid;
            has_valid_map_ = true;
            last_conversion_time_ = ros::Time::now();
            
            status_.map_resolution = params_.resolution;
            status_.map_width = width;
            status_.map_height = height;
            status_.map_origin = grid.info.origin;
            status_.conversion_time = conversion_time;
            status_.occupied_cells = total_occupied;
            status_.free_cells = total_free;
            status_.unknown_cells = total_unknown;
        }
        
        updateStatus(MapConverterStatus::STATUS_COMPLETE);
        ROS_INFO("[MapConverter] OctoMap conversion complete: %dx%d grid, %.3fs",
                 width, height, conversion_time);
        
        return true;
    }
    catch (const std::exception& e)
    {
        ROS_ERROR("[MapConverter] Exception during OctoMap conversion: %s", e.what());
        updateStatus(MapConverterStatus::STATUS_ERROR, e.what());
        return false;
    }
}

bool MapConverter::convertOctomapMsgToOccupancyGrid(
    const octomap_msgs::Octomap& octomap_msg,
    nav_msgs::OccupancyGrid& grid)
{
    octomap::AbstractOcTree* tree = octomap_msgs::msgToMap(octomap_msg);
    if (!tree)
    {
        ROS_ERROR("[MapConverter] Failed to deserialize OctoMap message");
        updateStatus(MapConverterStatus::STATUS_ERROR, "Failed to deserialize OctoMap message");
        return false;
    }
    
    octomap::OcTree* octree = dynamic_cast<octomap::OcTree*>(tree);
    if (!octree)
    {
        ROS_ERROR("[MapConverter] Failed to cast to OcTree");
        delete tree;
        updateStatus(MapConverterStatus::STATUS_ERROR, "Failed to cast to OcTree");
        return false;
    }
    
    bool result = convertOctomapToOccupancyGrid(octree, grid);
    delete octree;
    
    return result;
}

bool MapConverter::loadPointCloudAndConvert(
    const std::string& file_path,
    nav_msgs::OccupancyGrid& grid)
{
    PointCloudT::Ptr cloud(new PointCloudT);
    
    // 根据文件扩展名选择加载方式
    std::string extension = file_path.substr(file_path.find_last_of(".") + 1);
    
    int result = -1;
    if (extension == "pcd")
    {
        result = pcl::io::loadPCDFile(file_path, *cloud);
    }
    else if (extension == "ply")
    {
        result = pcl::io::loadPLYFile(file_path, *cloud);
    }
    else
    {
        ROS_ERROR("[MapConverter] Unsupported file format: %s", extension.c_str());
        return false;
    }
    
    if (result < 0)
    {
        ROS_ERROR("[MapConverter] Failed to load point cloud from: %s", file_path.c_str());
        return false;
    }
    
    ROS_INFO("[MapConverter] Loaded %lu points from %s", cloud->size(), file_path.c_str());
    
    return convertPointCloudToOccupancyGrid(cloud, grid);
}

bool MapConverter::loadOctomapAndConvert(
    const std::string& file_path,
    nav_msgs::OccupancyGrid& grid)
{
    octomap::OcTree* octree = new octomap::OcTree(file_path);
    
    if (!octree || octree->size() == 0)
    {
        ROS_ERROR("[MapConverter] Failed to load OctoMap from: %s", file_path.c_str());
        if (octree) delete octree;
        return false;
    }
    
    ROS_INFO("[MapConverter] Loaded OctoMap with %lu nodes from %s",
             octree->size(), file_path.c_str());
    
    bool result = convertOctomapToOccupancyGrid(octree, grid);
    delete octree;
    
    return result;
}

bool MapConverter::saveOccupancyGrid(
    const nav_msgs::OccupancyGrid& grid,
    const std::string& file_path)
{
    try
    {
        // 保存PGM图像
        std::string pgm_path = file_path + ".pgm";
        std::ofstream pgm_file(pgm_path, std::ios::binary);
        
        if (!pgm_file.is_open())
        {
            ROS_ERROR("[MapConverter] Failed to open file for writing: %s", pgm_path.c_str());
            return false;
        }
        
        // 写入PGM头
        pgm_file << "P5\n";
        pgm_file << grid.info.width << " " << grid.info.height << "\n";
        pgm_file << "255\n";
        
        // 写入图像数据（翻转Y轴）
        for (int y = grid.info.height - 1; y >= 0; y--)
        {
            for (unsigned int x = 0; x < grid.info.width; x++)
            {
                int idx = y * grid.info.width + x;
                int8_t value = grid.data[idx];
                unsigned char pixel;
                
                if (value == -1)
                {
                    pixel = 205;  // 未知
                }
                else if (value == 0)
                {
                    pixel = 254;  // 空闲
                }
                else if (value == 100)
                {
                    pixel = 0;  // 占据
                }
                else
                {
                    pixel = static_cast<unsigned char>((100 - value) * 255 / 100);
                }
                
                pgm_file.write(reinterpret_cast<char*>(&pixel), 1);
            }
        }
        
        pgm_file.close();
        
        // 保存YAML元数据
        std::string yaml_path = file_path + ".yaml";
        std::ofstream yaml_file(yaml_path);
        
        if (!yaml_file.is_open())
        {
            ROS_ERROR("[MapConverter] Failed to open file for writing: %s", yaml_path.c_str());
            return false;
        }
        
        yaml_file << "image: " << pgm_path << "\n";
        yaml_file << "resolution: " << grid.info.resolution << "\n";
        yaml_file << "origin: [" << grid.info.origin.position.x << ", "
                  << grid.info.origin.position.y << ", 0.0]\n";
        yaml_file << "negate: 0\n";
        yaml_file << "occupied_thresh: " << params_.occupied_threshold << "\n";
        yaml_file << "free_thresh: " << params_.free_threshold << "\n";
        
        yaml_file.close();
        
        ROS_INFO("[MapConverter] Saved occupancy grid to: %s", file_path.c_str());
        return true;
    }
    catch (const std::exception& e)
    {
        ROS_ERROR("[MapConverter] Exception while saving map: %s", e.what());
        return false;
    }
}

void MapConverter::setParams(const MapConverterParams& params)
{
    std::lock_guard<std::mutex> lock(params_mutex_);
    params_ = params;
}

MapConverterParams MapConverter::getParams() const
{
    std::lock_guard<std::mutex> lock(params_mutex_);
    return params_;
}

nav_msgs::OccupancyGrid MapConverter::getLatestOccupancyGrid() const
{
    std::lock_guard<std::mutex> lock(grid_mutex_);
    return latest_grid_;
}

MapConverterStatus MapConverter::getStatus() const
{
    std::lock_guard<std::mutex> lock(grid_mutex_);
    return status_;
}

bool MapConverter::hasValidMap() const
{
    std::lock_guard<std::mutex> lock(grid_mutex_);
    return has_valid_map_;
}

void MapConverter::pointCloudCallback(const sensor_msgs::PointCloud2::ConstPtr& cloud_msg)
{
    if (params_.input_source != 0)
    {
        return;  // 忽略，因为当前设置为OctoMap输入
    }
    
    nav_msgs::OccupancyGrid grid;
    if (convertPointCloud2ToOccupancyGrid(*cloud_msg, grid))
    {
        occupancy_grid_pub_.publish(grid);
    }
}

void MapConverter::octomapCallback(const octomap_msgs::Octomap::ConstPtr& octomap_msg)
{
    if (params_.input_source != 1)
    {
        return;  // 忽略，因为当前设置为点云输入
    }
    
    nav_msgs::OccupancyGrid grid;
    if (convertOctomapMsgToOccupancyGrid(*octomap_msg, grid))
    {
        occupancy_grid_pub_.publish(grid);
    }
}

bool MapConverter::convertMapServiceCallback(
    ConvertMap::Request& req,
    ConvertMap::Response& res)
{
    // 更新参数
    if (req.resolution > 0)
    {
        params_.resolution = req.resolution;
    }
    if (req.height_min != 0 || req.height_max != 0)
    {
        params_.height_min = req.height_min;
        params_.height_max = req.height_max;
    }
    if (req.occupied_threshold > 0)
    {
        params_.occupied_threshold = req.occupied_threshold;
    }
    if (req.free_threshold >= 0)
    {
        params_.free_threshold = req.free_threshold;
    }
    
    nav_msgs::OccupancyGrid grid;
    bool success = false;
    
    switch (req.input_type)
    {
        case ConvertMap::Request::INPUT_SUBSCRIBED_POINTCLOUD:
        {
            // 使用最新接收的点云
            ROS_INFO("[MapConverter] Converting from subscribed point cloud");
            // 等待点云消息
            sensor_msgs::PointCloud2::ConstPtr cloud_msg =
                ros::topic::waitForMessage<sensor_msgs::PointCloud2>(
                    "input_pointcloud", nh_, ros::Duration(5.0));
            
            if (cloud_msg)
            {
                success = convertPointCloud2ToOccupancyGrid(*cloud_msg, grid);
            }
            else
            {
                res.message = "Timeout waiting for point cloud message";
                res.success = false;
                return true;
            }
            break;
        }
        
        case ConvertMap::Request::INPUT_SUBSCRIBED_OCTOMAP:
        {
            // 使用最新接收的OctoMap
            ROS_INFO("[MapConverter] Converting from subscribed OctoMap");
            octomap_msgs::Octomap::ConstPtr octomap_msg =
                ros::topic::waitForMessage<octomap_msgs::Octomap>(
                    "input_octomap", nh_, ros::Duration(5.0));
            
            if (octomap_msg)
            {
                success = convertOctomapMsgToOccupancyGrid(*octomap_msg, grid);
            }
            else
            {
                res.message = "Timeout waiting for OctoMap message";
                res.success = false;
                return true;
            }
            break;
        }
        
        case ConvertMap::Request::INPUT_FROM_FILE:
        {
            // 从文件加载
            ROS_INFO("[MapConverter] Converting from file: %s", req.input_file_path.c_str());
            std::string extension = req.input_file_path.substr(
                req.input_file_path.find_last_of(".") + 1);
            
            if (extension == "bt" || extension == "ot")
            {
                success = loadOctomapAndConvert(req.input_file_path, grid);
            }
            else if (extension == "pcd" || extension == "ply")
            {
                success = loadPointCloudAndConvert(req.input_file_path, grid);
            }
            else
            {
                res.message = "Unsupported file format: " + extension;
                res.success = false;
                return true;
            }
            break;
        }
        
        default:
            res.message = "Invalid input type";
            res.success = false;
            return true;
    }
    
    if (success)
    {
        res.occupancy_grid = grid;
        res.status = getStatus();
        res.success = true;
        res.message = "Conversion successful";
        
        // 发布地图
        occupancy_grid_pub_.publish(grid);
        
        // 保存地图（如果请求）
        if (req.save_map && !req.output_file_path.empty())
        {
            if (!saveOccupancyGrid(grid, req.output_file_path))
            {
                res.message += " (Warning: Failed to save map to file)";
            }
        }
    }
    else
    {
        res.success = false;
        res.status = getStatus();
        res.message = status_.error_message;
    }
    
    return true;
}

void MapConverter::dynamicReconfigureCallback(
    MapConverterConfig& config,
    uint32_t level)
{
    std::lock_guard<std::mutex> lock(params_mutex_);
    
    params_.resolution = config.resolution;
    params_.height_min = config.height_min;
    params_.height_max = config.height_max;
    params_.occupied_threshold = config.occupied_threshold;
    params_.free_threshold = config.free_threshold;
    params_.voxel_leaf_size = config.voxel_leaf_size;
    params_.statistical_mean_k = config.statistical_mean_k;
    params_.statistical_std_dev = config.statistical_std_dev;
    params_.map_padding = config.map_padding;
    params_.unknown_mode = config.unknown_mode;
    params_.inflation_radius = config.inflation_radius;
    params_.input_source = config.input_source;
    params_.publish_rate = config.publish_rate;
    
    ROS_INFO("[MapConverter] Parameters updated via dynamic reconfigure");
}

void MapConverter::publishTimerCallback(const ros::TimerEvent& event)
{
    std::lock_guard<std::mutex> lock(grid_mutex_);
    
    if (has_valid_map_)
    {
        latest_grid_.header.stamp = ros::Time::now();
        occupancy_grid_pub_.publish(latest_grid_);
    }
    
    status_.header.stamp = ros::Time::now();
    status_pub_.publish(status_);
}

void MapConverter::preprocessPointCloud(
    const PointCloudT::Ptr& cloud_in,
    PointCloudT::Ptr& cloud_out)
{
    // 体素滤波
    PointCloudT::Ptr voxel_filtered(new PointCloudT);
    pcl::VoxelGrid<PointT> voxel_filter;
    voxel_filter.setInputCloud(cloud_in);
    voxel_filter.setLeafSize(params_.voxel_leaf_size,
                             params_.voxel_leaf_size,
                             params_.voxel_leaf_size);
    voxel_filter.filter(*voxel_filtered);
    
    // 统计滤波去除离群点
    pcl::StatisticalOutlierRemoval<PointT> sor;
    sor.setInputCloud(voxel_filtered);
    sor.setMeanK(params_.statistical_mean_k);
    sor.setStddevMulThresh(params_.statistical_std_dev);
    sor.filter(*cloud_out);
    
    ROS_DEBUG("[MapConverter] Preprocessed cloud: %lu -> %lu points",
              cloud_in->size(), cloud_out->size());
}

void MapConverter::filterByHeight(
    const PointCloudT::Ptr& cloud_in,
    PointCloudT::Ptr& cloud_out)
{
    pcl::PassThrough<PointT> pass;
    pass.setInputCloud(cloud_in);
    pass.setFilterFieldName("z");
    pass.setFilterLimits(params_.height_min, params_.height_max);
    pass.filter(*cloud_out);
    
    ROS_DEBUG("[MapConverter] Height filtered: %lu -> %lu points",
              cloud_in->size(), cloud_out->size());
}

void MapConverter::computeCloudBounds(
    const PointCloudT::Ptr& cloud,
    double& min_x, double& max_x,
    double& min_y, double& max_y)
{
    min_x = std::numeric_limits<double>::max();
    max_x = std::numeric_limits<double>::lowest();
    min_y = std::numeric_limits<double>::max();
    max_y = std::numeric_limits<double>::lowest();
    
    for (const auto& point : cloud->points)
    {
        if (point.x < min_x) min_x = point.x;
        if (point.x > max_x) max_x = point.x;
        if (point.y < min_y) min_y = point.y;
        if (point.y > max_y) max_y = point.y;
    }
}

void MapConverter::inflateObstacles(nav_msgs::OccupancyGrid& grid)
{
    int inflation_cells = static_cast<int>(std::ceil(params_.inflation_radius / params_.resolution));
    
    if (inflation_cells <= 0)
    {
        return;
    }
    
    // 创建临时地图副本
    std::vector<int8_t> original_data = grid.data;
    
    int width = grid.info.width;
    int height = grid.info.height;
    
    // 遍历所有占据的格子
    for (int y = 0; y < height; y++)
    {
        for (int x = 0; x < width; x++)
        {
            int idx = y * width + x;
            
            if (original_data[idx] == 100)  // 占据
            {
                // 膨胀周围格子
                for (int dy = -inflation_cells; dy <= inflation_cells; dy++)
                {
                    for (int dx = -inflation_cells; dx <= inflation_cells; dx++)
                    {
                        int nx = x + dx;
                        int ny = y + dy;
                        
                        if (nx >= 0 && nx < width && ny >= 0 && ny < height)
                        {
                            double dist = std::sqrt(dx * dx + dy * dy) * params_.resolution;
                            
                            if (dist <= params_.inflation_radius)
                            {
                                int nidx = ny * width + nx;
                                
                                if (grid.data[nidx] != 100)
                                {
                                    // 计算衰减代价
                                    double cost = 100.0 * (1.0 - dist / params_.inflation_radius);
                                    grid.data[nidx] = std::max(grid.data[nidx],
                                                               static_cast<int8_t>(cost));
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}

void MapConverter::updateStatus(int8_t status_code, const std::string& error_msg)
{
    std::lock_guard<std::mutex> lock(grid_mutex_);
    status_.header.stamp = ros::Time::now();
    status_.status = status_code;
    status_.input_map_type = params_.input_source;
    status_.error_message = error_msg;
}

}  // namespace autonomous_navigation
