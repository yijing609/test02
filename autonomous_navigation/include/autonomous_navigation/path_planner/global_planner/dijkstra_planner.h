/**
 * @file dijkstra_planner.h
 * @brief Dijkstra全局路径规划器头文件
 * @details 实现Dijkstra算法的全局路径规划
 * 
 * @author Developer
 * @date 2024
 * @version 1.0
 */

#ifndef AUTONOMOUS_NAVIGATION_DIJKSTRA_PLANNER_H
#define AUTONOMOUS_NAVIGATION_DIJKSTRA_PLANNER_H

#include "autonomous_navigation/path_planner/global_planner/global_planner_interface.h"
#include <dynamic_reconfigure/server.h>
#include <autonomous_navigation/GlobalPlannerConfig.h>

#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <mutex>

namespace autonomous_navigation
{

/**
 * @brief Dijkstra算法节点
 */
struct DijkstraNode
{
    int x, y;              ///< 栅格坐标
    double cost;           ///< 从起点到该节点的代价
    DijkstraNode* parent;  ///< 父节点指针
    
    DijkstraNode(int x, int y, double cost = std::numeric_limits<double>::infinity(),
                 DijkstraNode* parent = nullptr)
        : x(x), y(y), cost(cost), parent(parent) {}
    
    bool operator>(const DijkstraNode& other) const
    {
        return cost > other.cost;
    }
};

/**
 * @brief 节点比较器
 */
struct DijkstraNodeComparator
{
    bool operator()(const DijkstraNode* a, const DijkstraNode* b) const
    {
        return a->cost > b->cost;
    }
};

/**
 * @brief Dijkstra全局路径规划器
 * @details 实现nav_core::BaseGlobalPlanner接口，可作为move_base插件使用
 */
class DijkstraGlobalPlanner : public GlobalPlannerInterface
{
public:
    /**
     * @brief 默认构造函数
     */
    DijkstraGlobalPlanner();
    
    /**
     * @brief 带参数构造函数
     * @param name 规划器名称
     * @param costmap_ros 代价地图ROS封装
     */
    DijkstraGlobalPlanner(std::string name, costmap_2d::Costmap2DROS* costmap_ros);
    
    /**
     * @brief 析构函数
     */
    ~DijkstraGlobalPlanner() override;
    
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
     * @return "Dijkstra"
     */
    std::string getAlgorithmName() const override { return "Dijkstra"; }

private:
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
    void extractPath(DijkstraNode* goal_node,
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
    int neighbor_mode_;           ///< 邻居模式: 0-4连通, 1-8连通
    double lethal_cost_;          ///< 致命代价
    double neutral_cost_;         ///< 中性代价
    double cost_factor_;          ///< 代价因子
    bool path_smoothing_;         ///< 是否启用路径平滑
    double smoothing_weight_;     ///< 平滑权重
    int max_iterations_;          ///< 最大迭代次数
    double goal_tolerance_;       ///< 目标容差
    double planning_timeout_;     ///< 规划超时时间
    bool allow_unknown_;          ///< 是否允许通过未知区域
    
    // 动态参数服务器
    std::shared_ptr<dynamic_reconfigure::Server<GlobalPlannerConfig>> dyn_reconf_server_;
    
    // 节点内存管理
    std::vector<DijkstraNode*> allocated_nodes_;
    std::mutex nodes_mutex_;
    
    // 方向偏移量（8连通）
    static constexpr int dx8_[8] = {-1, 0, 1, -1, 1, -1, 0, 1};
    static constexpr int dy8_[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
    
    // 方向偏移量（4连通）
    static constexpr int dx4_[4] = {0, -1, 1, 0};
    static constexpr int dy4_[4] = {-1, 0, 0, 1};
};

}  // namespace autonomous_navigation

#endif  // AUTONOMOUS_NAVIGATION_DIJKSTRA_PLANNER_H
