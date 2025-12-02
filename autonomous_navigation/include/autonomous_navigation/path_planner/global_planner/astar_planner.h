/**
 * @file astar_planner.h
 * @brief A*全局路径规划器头文件
 * @details 实现A*算法的全局路径规划
 * 
 * @author Developer
 * @date 2024
 * @version 1.0
 */

#ifndef AUTONOMOUS_NAVIGATION_ASTAR_PLANNER_H
#define AUTONOMOUS_NAVIGATION_ASTAR_PLANNER_H

#include "autonomous_navigation/path_planner/global_planner/global_planner_interface.h"
#include <dynamic_reconfigure/server.h>
#include <autonomous_navigation/GlobalPlannerConfig.h>

#include <queue>
#include <unordered_set>
#include <unordered_map>
#include <mutex>

namespace autonomous_navigation
{

/**
 * @brief A*算法节点
 */
struct AStarNode
{
    int x, y;              ///< 栅格坐标
    double g_cost;         ///< 从起点到该节点的代价
    double h_cost;         ///< 启发式估计代价
    double f_cost;         ///< 总代价 f = g + h
    AStarNode* parent;     ///< 父节点指针
    
    AStarNode(int x, int y, double g = 0.0, double h = 0.0, AStarNode* parent = nullptr)
        : x(x), y(y), g_cost(g), h_cost(h), f_cost(g + h), parent(parent) {}
    
    bool operator>(const AStarNode& other) const
    {
        return f_cost > other.f_cost;
    }
};

/**
 * @brief 节点比较器（用于优先队列）
 */
struct AStarNodeComparator
{
    bool operator()(const AStarNode* a, const AStarNode* b) const
    {
        return a->f_cost > b->f_cost;
    }
};

/**
 * @brief A*全局路径规划器
 * @details 实现nav_core::BaseGlobalPlanner接口，可作为move_base插件使用
 */
class AStarGlobalPlanner : public GlobalPlannerInterface
{
public:
    /**
     * @brief 默认构造函数
     */
    AStarGlobalPlanner();
    
    /**
     * @brief 带参数构造函数
     * @param name 规划器名称
     * @param costmap_ros 代价地图ROS封装
     */
    AStarGlobalPlanner(std::string name, costmap_2d::Costmap2DROS* costmap_ros);
    
    /**
     * @brief 析构函数
     */
    ~AStarGlobalPlanner() override;
    
    /**
     * @brief 初始化规划器
     * @param name 规划器名称
     * @param costmap_ros 代价地图ROS封装
     */
    void initialize(std::string name,
                   costmap_2d::Costmap2DROS* costmap_ros) override;
    
    /**
     * @brief 规划全局路径
     * @param start 起点
     * @param goal 目标点
     * @param plan 输出路径
     * @return 是否规划成功
     */
    bool makePlan(const geometry_msgs::PoseStamped& start,
                 const geometry_msgs::PoseStamped& goal,
                 std::vector<geometry_msgs::PoseStamped>& plan) override;
    
    /**
     * @brief 获取算法名称
     * @return "A*"
     */
    std::string getAlgorithmName() const override { return "A*"; }

private:
    /**
     * @brief 计算启发式代价
     * @param x1 起始点X
     * @param y1 起始点Y
     * @param x2 目标点X
     * @param y2 目标点Y
     * @return 启发式代价
     */
    double calculateHeuristic(int x1, int y1, int x2, int y2);
    
    /**
     * @brief 检查位置是否有效
     * @param x X坐标
     * @param y Y坐标
     * @return 是否有效
     */
    bool isValidPosition(int x, int y);
    
    /**
     * @brief 获取移动代价
     * @param x1 起始点X
     * @param y1 起始点Y
     * @param x2 目标点X
     * @param y2 目标点Y
     * @return 移动代价
     */
    double getMoveCost(int x1, int y1, int x2, int y2);
    
    /**
     * @brief 从路径节点生成路径
     * @param goal_node 目标节点
     * @param start 起点位姿
     * @param goal 目标位姿
     * @param plan 输出路径
     */
    void extractPath(AStarNode* goal_node,
                    const geometry_msgs::PoseStamped& start,
                    const geometry_msgs::PoseStamped& goal,
                    std::vector<geometry_msgs::PoseStamped>& plan);
    
    /**
     * @brief 路径平滑
     * @param plan 路径
     */
    void smoothPath(std::vector<geometry_msgs::PoseStamped>& plan);
    
    /**
     * @brief 动态参数回调
     * @param config 配置
     * @param level 级别
     */
    void dynamicReconfigureCallback(GlobalPlannerConfig& config, uint32_t level);
    
    /**
     * @brief 清理已分配的节点
     */
    void cleanupNodes();

private:
    // 参数
    double heuristic_weight_;     ///< 启发式权重
    int heuristic_type_;          ///< 启发式类型: 0-曼哈顿, 1-欧几里得, 2-对角线
    int neighbor_mode_;           ///< 邻居模式: 0-4连通, 1-8连通
    double lethal_cost_;          ///< 致命代价
    double neutral_cost_;         ///< 中性代价
    double cost_factor_;          ///< 代价因子
    bool path_smoothing_;         ///< 是否启用路径平滑
    double smoothing_weight_;     ///< 平滑权重
    int max_iterations_;          ///< 最大迭代次数
    double goal_tolerance_;       ///< 目标容差
    double obstacle_check_radius_;///< 障碍物检测半径
    double planning_timeout_;     ///< 规划超时时间
    bool allow_unknown_;          ///< 是否允许通过未知区域
    
    // 动态参数服务器
    std::shared_ptr<dynamic_reconfigure::Server<GlobalPlannerConfig>> dyn_reconf_server_;
    
    // 节点内存管理
    std::vector<AStarNode*> allocated_nodes_;
    std::mutex nodes_mutex_;
    
    // 方向偏移量（8连通）
    static constexpr int dx8_[8] = {-1, 0, 1, -1, 1, -1, 0, 1};
    static constexpr int dy8_[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
    
    // 方向偏移量（4连通）
    static constexpr int dx4_[4] = {0, -1, 1, 0};
    static constexpr int dy4_[4] = {-1, 0, 0, 1};
};

}  // namespace autonomous_navigation

#endif  // AUTONOMOUS_NAVIGATION_ASTAR_PLANNER_H
