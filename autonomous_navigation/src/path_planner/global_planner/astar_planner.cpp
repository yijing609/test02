/**
 * @file astar_planner.cpp
 * @brief A*全局路径规划器实现
 * @details 实现A*算法的全局路径规划
 * 
 * @author Developer
 * @date 2024
 * @version 1.0
 */

#include "autonomous_navigation/path_planner/global_planner/astar_planner.h"
#include <pluginlib/class_list_macros.h>
#include <tf2/utils.h>
#include <chrono>
#include <cmath>
#include <algorithm>

// 注册插件
PLUGINLIB_EXPORT_CLASS(autonomous_navigation::AStarGlobalPlanner, nav_core::BaseGlobalPlanner)

namespace autonomous_navigation
{

// 静态成员定义
constexpr int AStarGlobalPlanner::dx8_[8];
constexpr int AStarGlobalPlanner::dy8_[8];
constexpr int AStarGlobalPlanner::dx4_[4];
constexpr int AStarGlobalPlanner::dy4_[4];

AStarGlobalPlanner::AStarGlobalPlanner()
    : GlobalPlannerInterface()
    , heuristic_weight_(1.0)
    , heuristic_type_(1)
    , neighbor_mode_(1)
    , lethal_cost_(253.0)
    , neutral_cost_(50.0)
    , cost_factor_(0.8)
    , path_smoothing_(true)
    , smoothing_weight_(0.3)
    , max_iterations_(10000)
    , goal_tolerance_(0.1)
    , obstacle_check_radius_(0.2)
    , planning_timeout_(5.0)
    , allow_unknown_(false)
{
}

AStarGlobalPlanner::AStarGlobalPlanner(std::string name,
                                       costmap_2d::Costmap2DROS* costmap_ros)
    : AStarGlobalPlanner()
{
    initialize(name, costmap_ros);
}

AStarGlobalPlanner::~AStarGlobalPlanner()
{
    cleanupNodes();
}

void AStarGlobalPlanner::initialize(std::string name,
                                    costmap_2d::Costmap2DROS* costmap_ros)
{
    if (initialized_)
    {
        ROS_WARN("[AStarPlanner] Already initialized");
        return;
    }
    
    name_ = name;
    costmap_ros_ = costmap_ros;
    costmap_ = costmap_ros_->getCostmap();
    
    ros::NodeHandle private_nh("~/" + name);
    
    // 加载参数
    private_nh.param("heuristic_weight", heuristic_weight_, 1.0);
    private_nh.param("heuristic_type", heuristic_type_, 1);
    private_nh.param("neighbor_mode", neighbor_mode_, 1);
    private_nh.param("lethal_cost", lethal_cost_, 253.0);
    private_nh.param("neutral_cost", neutral_cost_, 50.0);
    private_nh.param("cost_factor", cost_factor_, 0.8);
    private_nh.param("path_smoothing", path_smoothing_, true);
    private_nh.param("smoothing_weight", smoothing_weight_, 0.3);
    private_nh.param("max_iterations", max_iterations_, 10000);
    private_nh.param("goal_tolerance", goal_tolerance_, 0.1);
    private_nh.param("obstacle_check_radius", obstacle_check_radius_, 0.2);
    private_nh.param("planning_timeout", planning_timeout_, 5.0);
    private_nh.param("allow_unknown", allow_unknown_, false);
    
    // 初始化动态参数服务器
    dyn_reconf_server_ = std::make_shared<dynamic_reconfigure::Server<GlobalPlannerConfig>>(
        private_nh);
    dyn_reconf_server_->setCallback(
        boost::bind(&AStarGlobalPlanner::dynamicReconfigureCallback, this, _1, _2));
    
    initialized_ = true;
    cancelled_ = false;
    
    ROS_INFO("[AStarPlanner] Initialized with name: %s", name.c_str());
}

bool AStarGlobalPlanner::makePlan(const geometry_msgs::PoseStamped& start,
                                  const geometry_msgs::PoseStamped& goal,
                                  std::vector<geometry_msgs::PoseStamped>& plan)
{
    if (!initialized_)
    {
        ROS_ERROR("[AStarPlanner] Not initialized");
        return false;
    }
    
    // 清理之前的数据
    plan.clear();
    cleanupNodes();
    cancelled_ = false;
    stats_ = PlannerStats();
    
    auto start_time = std::chrono::high_resolution_clock::now();
    
    // 获取代价地图
    costmap_ = costmap_ros_->getCostmap();
    std::string global_frame = costmap_ros_->getGlobalFrameID();
    
    // 检查起点和目标帧
    if (start.header.frame_id != global_frame)
    {
        ROS_ERROR("[AStarPlanner] Start pose frame (%s) doesn't match costmap frame (%s)",
                  start.header.frame_id.c_str(), global_frame.c_str());
        return false;
    }
    
    if (goal.header.frame_id != global_frame)
    {
        ROS_ERROR("[AStarPlanner] Goal pose frame (%s) doesn't match costmap frame (%s)",
                  goal.header.frame_id.c_str(), global_frame.c_str());
        return false;
    }
    
    // 转换为栅格坐标
    unsigned int start_x, start_y, goal_x, goal_y;
    
    if (!costmap_->worldToMap(start.pose.position.x, start.pose.position.y,
                              start_x, start_y))
    {
        ROS_WARN("[AStarPlanner] Start position is outside the map");
        return false;
    }
    
    if (!costmap_->worldToMap(goal.pose.position.x, goal.pose.position.y,
                              goal_x, goal_y))
    {
        ROS_WARN("[AStarPlanner] Goal position is outside the map");
        return false;
    }
    
    // 检查起点和目标是否有效
    if (!isValidPosition(start_x, start_y))
    {
        ROS_WARN("[AStarPlanner] Start position is occupied or unknown");
        return false;
    }
    
    if (!isValidPosition(goal_x, goal_y))
    {
        ROS_WARN("[AStarPlanner] Goal position is occupied or unknown");
        return false;
    }
    
    // 如果起点和目标相同
    if (start_x == goal_x && start_y == goal_y)
    {
        plan.push_back(start);
        stats_.planning_time = 0.0;
        stats_.path_length = 1;
        return true;
    }
    
    // A*搜索
    std::priority_queue<AStarNode*, std::vector<AStarNode*>, AStarNodeComparator> open_list;
    std::unordered_map<int, AStarNode*> all_nodes;
    std::unordered_set<int> closed_set;
    
    // 起始节点
    AStarNode* start_node = new AStarNode(
        start_x, start_y, 0.0,
        calculateHeuristic(start_x, start_y, goal_x, goal_y));
    
    allocated_nodes_.push_back(start_node);
    open_list.push(start_node);
    all_nodes[start_y * costmap_->getSizeInCellsX() + start_x] = start_node;
    
    int iterations = 0;
    AStarNode* goal_node = nullptr;
    
    // 获取邻居偏移
    const int* dx = (neighbor_mode_ == 1) ? dx8_ : dx4_;
    const int* dy = (neighbor_mode_ == 1) ? dy8_ : dy4_;
    int num_neighbors = (neighbor_mode_ == 1) ? 8 : 4;
    
    while (!open_list.empty() && !cancelled_)
    {
        iterations++;
        
        if (iterations > max_iterations_)
        {
            ROS_WARN("[AStarPlanner] Exceeded maximum iterations (%d)", max_iterations_);
            break;
        }
        
        // 检查超时
        auto current_time = std::chrono::high_resolution_clock::now();
        double elapsed = std::chrono::duration<double>(current_time - start_time).count();
        if (elapsed > planning_timeout_)
        {
            ROS_WARN("[AStarPlanner] Planning timeout (%.2f s)", planning_timeout_);
            break;
        }
        
        // 获取代价最小的节点
        AStarNode* current = open_list.top();
        open_list.pop();
        
        int current_idx = current->y * costmap_->getSizeInCellsX() + current->x;
        
        // 如果已在closed set中，跳过
        if (closed_set.find(current_idx) != closed_set.end())
        {
            continue;
        }
        
        closed_set.insert(current_idx);
        
        // 检查是否到达目标
        if (current->x == static_cast<int>(goal_x) && 
            current->y == static_cast<int>(goal_y))
        {
            goal_node = current;
            break;
        }
        
        // 扩展邻居
        for (int i = 0; i < num_neighbors; i++)
        {
            int nx = current->x + dx[i];
            int ny = current->y + dy[i];
            
            if (!isValidPosition(nx, ny))
            {
                continue;
            }
            
            int neighbor_idx = ny * costmap_->getSizeInCellsX() + nx;
            
            if (closed_set.find(neighbor_idx) != closed_set.end())
            {
                continue;
            }
            
            double move_cost = getMoveCost(current->x, current->y, nx, ny);
            double new_g = current->g_cost + move_cost;
            
            auto it = all_nodes.find(neighbor_idx);
            if (it != all_nodes.end())
            {
                // 节点已存在，检查是否需要更新
                if (new_g < it->second->g_cost)
                {
                    it->second->g_cost = new_g;
                    it->second->f_cost = new_g + it->second->h_cost;
                    it->second->parent = current;
                    open_list.push(it->second);
                }
            }
            else
            {
                // 创建新节点
                double h = calculateHeuristic(nx, ny, goal_x, goal_y);
                AStarNode* neighbor = new AStarNode(nx, ny, new_g, h, current);
                allocated_nodes_.push_back(neighbor);
                all_nodes[neighbor_idx] = neighbor;
                open_list.push(neighbor);
            }
        }
    }
    
    // 计算统计信息
    auto end_time = std::chrono::high_resolution_clock::now();
    stats_.planning_time = std::chrono::duration<double>(end_time - start_time).count();
    stats_.nodes_expanded = closed_set.size();
    
    if (goal_node == nullptr)
    {
        ROS_WARN("[AStarPlanner] Failed to find path");
        return false;
    }
    
    // 提取路径
    extractPath(goal_node, start, goal, plan);
    
    // 路径平滑
    if (path_smoothing_)
    {
        smoothPath(plan);
    }
    
    // 更新统计
    stats_.path_length = plan.size();
    stats_.path_cost = goal_node->g_cost;
    
    // 计算路径距离
    stats_.path_distance = 0.0;
    for (size_t i = 1; i < plan.size(); i++)
    {
        double dx = plan[i].pose.position.x - plan[i-1].pose.position.x;
        double dy = plan[i].pose.position.y - plan[i-1].pose.position.y;
        stats_.path_distance += std::sqrt(dx * dx + dy * dy);
    }
    
    ROS_INFO("[AStarPlanner] Path found: %d points, %.2f m, %.3f s",
             stats_.path_length, stats_.path_distance, stats_.planning_time);
    
    return true;
}

double AStarGlobalPlanner::calculateHeuristic(int x1, int y1, int x2, int y2)
{
    double h = 0.0;
    
    switch (heuristic_type_)
    {
        case 0:  // 曼哈顿距离
            h = std::abs(x2 - x1) + std::abs(y2 - y1);
            break;
            
        case 1:  // 欧几里得距离
            h = std::sqrt(std::pow(x2 - x1, 2) + std::pow(y2 - y1, 2));
            break;
            
        case 2:  // 对角线距离
        {
            int dx = std::abs(x2 - x1);
            int dy = std::abs(y2 - y1);
            h = std::max(dx, dy) + (std::sqrt(2.0) - 1) * std::min(dx, dy);
            break;
        }
        
        default:
            h = std::sqrt(std::pow(x2 - x1, 2) + std::pow(y2 - y1, 2));
    }
    
    return h * heuristic_weight_;
}

bool AStarGlobalPlanner::isValidPosition(int x, int y)
{
    if (x < 0 || y < 0 ||
        x >= static_cast<int>(costmap_->getSizeInCellsX()) ||
        y >= static_cast<int>(costmap_->getSizeInCellsY()))
    {
        return false;
    }
    
    unsigned char cost = costmap_->getCost(x, y);
    
    if (cost >= costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
    {
        return false;
    }
    
    if (!allow_unknown_ && cost == costmap_2d::NO_INFORMATION)
    {
        return false;
    }
    
    return true;
}

double AStarGlobalPlanner::getMoveCost(int x1, int y1, int x2, int y2)
{
    // 基础移动代价
    double base_cost = (x1 != x2 && y1 != y2) ? std::sqrt(2.0) : 1.0;
    
    // 获取目标格子的代价
    unsigned char cell_cost = costmap_->getCost(x2, y2);
    
    // 代价调整
    double cost_penalty = 0.0;
    if (cell_cost > 0 && cell_cost < costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
    {
        cost_penalty = cost_factor_ * static_cast<double>(cell_cost) / neutral_cost_;
    }
    
    return base_cost + cost_penalty;
}

void AStarGlobalPlanner::extractPath(AStarNode* goal_node,
                                     const geometry_msgs::PoseStamped& start,
                                     const geometry_msgs::PoseStamped& goal,
                                     std::vector<geometry_msgs::PoseStamped>& plan)
{
    // 从目标回溯到起点
    std::vector<AStarNode*> path_nodes;
    AStarNode* current = goal_node;
    
    while (current != nullptr)
    {
        path_nodes.push_back(current);
        current = current->parent;
    }
    
    // 反转路径
    std::reverse(path_nodes.begin(), path_nodes.end());
    
    // 转换为位姿
    plan.clear();
    plan.reserve(path_nodes.size());
    
    for (size_t i = 0; i < path_nodes.size(); i++)
    {
        geometry_msgs::PoseStamped pose;
        pose.header.stamp = ros::Time::now();
        pose.header.frame_id = costmap_ros_->getGlobalFrameID();
        
        costmap_->mapToWorld(path_nodes[i]->x, path_nodes[i]->y,
                            pose.pose.position.x, pose.pose.position.y);
        pose.pose.position.z = 0.0;
        
        // 计算方向
        if (i < path_nodes.size() - 1)
        {
            double next_x, next_y;
            costmap_->mapToWorld(path_nodes[i + 1]->x, path_nodes[i + 1]->y,
                                next_x, next_y);
            double yaw = std::atan2(next_y - pose.pose.position.y,
                                    next_x - pose.pose.position.x);
            pose.pose.orientation = tf2::toMsg(tf2::Quaternion(tf2::Vector3(0, 0, 1), yaw));
        }
        else
        {
            // 使用目标方向
            pose.pose.orientation = goal.pose.orientation;
        }
        
        plan.push_back(pose);
    }
}

void AStarGlobalPlanner::smoothPath(std::vector<geometry_msgs::PoseStamped>& plan)
{
    if (plan.size() < 3)
    {
        return;
    }
    
    // 梯度下降平滑
    std::vector<geometry_msgs::PoseStamped> smoothed = plan;
    double tolerance = 0.00001;
    double change = tolerance;
    int iterations = 0;
    int max_smooth_iterations = 100;
    
    while (change >= tolerance && iterations < max_smooth_iterations)
    {
        change = 0.0;
        
        for (size_t i = 1; i < smoothed.size() - 1; i++)
        {
            double old_x = smoothed[i].pose.position.x;
            double old_y = smoothed[i].pose.position.y;
            
            // 数据项
            smoothed[i].pose.position.x += smoothing_weight_ *
                (plan[i].pose.position.x - smoothed[i].pose.position.x);
            smoothed[i].pose.position.y += smoothing_weight_ *
                (plan[i].pose.position.y - smoothed[i].pose.position.y);
            
            // 平滑项
            smoothed[i].pose.position.x += (1.0 - smoothing_weight_) *
                (smoothed[i - 1].pose.position.x + smoothed[i + 1].pose.position.x -
                 2.0 * smoothed[i].pose.position.x);
            smoothed[i].pose.position.y += (1.0 - smoothing_weight_) *
                (smoothed[i - 1].pose.position.y + smoothed[i + 1].pose.position.y -
                 2.0 * smoothed[i].pose.position.y);
            
            // 检查碰撞
            unsigned int mx, my;
            if (costmap_->worldToMap(smoothed[i].pose.position.x,
                                     smoothed[i].pose.position.y, mx, my))
            {
                if (!isValidPosition(mx, my))
                {
                    // 恢复原位置
                    smoothed[i].pose.position.x = old_x;
                    smoothed[i].pose.position.y = old_y;
                    continue;
                }
            }
            
            change += std::abs(old_x - smoothed[i].pose.position.x) +
                      std::abs(old_y - smoothed[i].pose.position.y);
        }
        
        iterations++;
    }
    
    // 更新方向
    for (size_t i = 0; i < smoothed.size() - 1; i++)
    {
        double yaw = std::atan2(
            smoothed[i + 1].pose.position.y - smoothed[i].pose.position.y,
            smoothed[i + 1].pose.position.x - smoothed[i].pose.position.x);
        smoothed[i].pose.orientation = tf2::toMsg(tf2::Quaternion(tf2::Vector3(0, 0, 1), yaw));
    }
    
    plan = smoothed;
}

void AStarGlobalPlanner::dynamicReconfigureCallback(GlobalPlannerConfig& config,
                                                    uint32_t level)
{
    heuristic_weight_ = config.astar_heuristic_weight;
    heuristic_type_ = config.heuristic_type;
    neighbor_mode_ = config.neighbor_mode;
    lethal_cost_ = config.lethal_cost;
    neutral_cost_ = config.neutral_cost;
    cost_factor_ = config.cost_factor;
    path_smoothing_ = config.path_smoothing;
    smoothing_weight_ = config.smoothing_weight;
    max_iterations_ = config.max_iterations;
    goal_tolerance_ = config.goal_tolerance;
    obstacle_check_radius_ = config.obstacle_check_radius;
    planning_timeout_ = config.planning_timeout;
    allow_unknown_ = config.allow_unknown;
    
    ROS_INFO("[AStarPlanner] Parameters updated");
}

void AStarGlobalPlanner::cleanupNodes()
{
    std::lock_guard<std::mutex> lock(nodes_mutex_);
    for (AStarNode* node : allocated_nodes_)
    {
        delete node;
    }
    allocated_nodes_.clear();
}

}  // namespace autonomous_navigation
