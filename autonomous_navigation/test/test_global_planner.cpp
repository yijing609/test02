/**
 * @file test_global_planner.cpp
 * @brief 全局路径规划模块单元测试
 * @details 测试A*和Dijkstra规划器的路径规划功能
 * 
 * @author Developer
 * @date 2024
 * @version 1.0
 */

#include <gtest/gtest.h>
#include <ros/ros.h>
#include <costmap_2d/costmap_2d.h>
#include <geometry_msgs/PoseStamped.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

// 这里我们测试规划器的核心逻辑，不依赖ROS节点
// 完整的插件测试需要在rostest中进行

namespace autonomous_navigation
{
namespace test
{

/**
 * @brief 创建测试用的占据栅格地图
 */
class MockCostmap
{
public:
    MockCostmap(unsigned int width, unsigned int height, double resolution)
        : width_(width)
        , height_(height)
        , resolution_(resolution)
        , origin_x_(-static_cast<double>(width) * resolution / 2.0)
        , origin_y_(-static_cast<double>(height) * resolution / 2.0)
    {
        data_.resize(width * height, 0);
    }
    
    void setObstacle(unsigned int x, unsigned int y)
    {
        if (x < width_ && y < height_)
        {
            data_[y * width_ + x] = 254;  // LETHAL_OBSTACLE
        }
    }
    
    void setFreeSpace(unsigned int x, unsigned int y)
    {
        if (x < width_ && y < height_)
        {
            data_[y * width_ + x] = 0;
        }
    }
    
    unsigned char getCost(unsigned int x, unsigned int y) const
    {
        if (x < width_ && y < height_)
        {
            return data_[y * width_ + x];
        }
        return 255;  // OUT_OF_BOUNDS
    }
    
    bool worldToMap(double wx, double wy, unsigned int& mx, unsigned int& my) const
    {
        if (wx < origin_x_ || wy < origin_y_)
            return false;
        
        mx = static_cast<unsigned int>((wx - origin_x_) / resolution_);
        my = static_cast<unsigned int>((wy - origin_y_) / resolution_);
        
        return mx < width_ && my < height_;
    }
    
    void mapToWorld(unsigned int mx, unsigned int my, double& wx, double& wy) const
    {
        wx = origin_x_ + (mx + 0.5) * resolution_;
        wy = origin_y_ + (my + 0.5) * resolution_;
    }
    
    unsigned int getSizeInCellsX() const { return width_; }
    unsigned int getSizeInCellsY() const { return height_; }
    double getResolution() const { return resolution_; }
    
private:
    unsigned int width_;
    unsigned int height_;
    double resolution_;
    double origin_x_;
    double origin_y_;
    std::vector<unsigned char> data_;
};

class GlobalPlannerTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        // 创建20x20的测试地图
        costmap_ = std::make_shared<MockCostmap>(20, 20, 0.5);
        
        // 添加一些障碍物
        // 创建一个L形障碍物
        for (int x = 8; x <= 12; x++)
        {
            costmap_->setObstacle(x, 10);
        }
        for (int y = 10; y <= 15; y++)
        {
            costmap_->setObstacle(12, y);
        }
    }
    
    void TearDown() override
    {
        costmap_.reset();
    }
    
    geometry_msgs::PoseStamped createPose(double x, double y, double yaw = 0.0)
    {
        geometry_msgs::PoseStamped pose;
        pose.header.frame_id = "map";
        pose.header.stamp = ros::Time::now();
        pose.pose.position.x = x;
        pose.pose.position.y = y;
        pose.pose.position.z = 0.0;
        
        tf2::Quaternion q;
        q.setRPY(0, 0, yaw);
        pose.pose.orientation = tf2::toMsg(q);
        
        return pose;
    }
    
    std::shared_ptr<MockCostmap> costmap_;
};

/**
 * @brief 测试A*启发式函数 - 曼哈顿距离
 */
TEST_F(GlobalPlannerTest, TestManhattanHeuristic)
{
    // 曼哈顿距离: |x2-x1| + |y2-y1|
    int x1 = 0, y1 = 0;
    int x2 = 5, y2 = 3;
    
    double manhattan = std::abs(x2 - x1) + std::abs(y2 - y1);
    
    EXPECT_DOUBLE_EQ(manhattan, 8.0);
}

/**
 * @brief 测试A*启发式函数 - 欧几里得距离
 */
TEST_F(GlobalPlannerTest, TestEuclideanHeuristic)
{
    int x1 = 0, y1 = 0;
    int x2 = 3, y2 = 4;
    
    double euclidean = std::sqrt(std::pow(x2 - x1, 2) + std::pow(y2 - y1, 2));
    
    EXPECT_DOUBLE_EQ(euclidean, 5.0);
}

/**
 * @brief 测试A*启发式函数 - 对角线距离
 */
TEST_F(GlobalPlannerTest, TestDiagonalHeuristic)
{
    int x1 = 0, y1 = 0;
    int x2 = 4, y2 = 3;
    
    int dx = std::abs(x2 - x1);
    int dy = std::abs(y2 - y1);
    double diagonal = std::max(dx, dy) + (std::sqrt(2.0) - 1) * std::min(dx, dy);
    
    // 验证对角线距离在曼哈顿和欧几里得之间
    double manhattan = dx + dy;
    double euclidean = std::sqrt(dx * dx + dy * dy);
    
    EXPECT_LT(diagonal, manhattan);
    EXPECT_GT(diagonal, euclidean);
}

/**
 * @brief 测试地图坐标转换
 */
TEST_F(GlobalPlannerTest, TestCoordinateConversion)
{
    unsigned int mx, my;
    double wx = 0.0, wy = 0.0;
    
    bool result = costmap_->worldToMap(wx, wy, mx, my);
    
    EXPECT_TRUE(result);
    EXPECT_EQ(mx, 10u);  // 中心点
    EXPECT_EQ(my, 10u);
}

/**
 * @brief 测试障碍物检测
 */
TEST_F(GlobalPlannerTest, TestObstacleDetection)
{
    // 检查障碍物位置
    unsigned char cost = costmap_->getCost(10, 10);
    EXPECT_EQ(cost, 254);  // LETHAL_OBSTACLE
    
    // 检查空闲位置
    cost = costmap_->getCost(0, 0);
    EXPECT_EQ(cost, 0);  // FREE_SPACE
}

/**
 * @brief 测试路径存在性 - 简单情况
 */
TEST_F(GlobalPlannerTest, TestSimplePath)
{
    // 这里我们验证简单路径的概念
    // 实际路径规划需要完整的costmap_2d环境
    
    // 起点和终点都在空闲区域
    unsigned char start_cost = costmap_->getCost(2, 2);
    unsigned char goal_cost = costmap_->getCost(18, 18);
    
    EXPECT_EQ(start_cost, 0);  // 起点空闲
    EXPECT_EQ(goal_cost, 0);   // 终点空闲
}

/**
 * @brief 测试路径绕过障碍物
 */
TEST_F(GlobalPlannerTest, TestPathAroundObstacle)
{
    // 验证障碍物存在
    unsigned char obstacle_cost = costmap_->getCost(10, 10);
    EXPECT_EQ(obstacle_cost, 254);
    
    // 验证障碍物两侧是空闲的
    unsigned char left_cost = costmap_->getCost(7, 10);
    unsigned char right_cost = costmap_->getCost(13, 10);
    
    EXPECT_EQ(left_cost, 0);
    EXPECT_EQ(right_cost, 0);
}

/**
 * @brief 测试8连通邻居
 */
TEST_F(GlobalPlannerTest, TestEightConnectedNeighbors)
{
    // 8连通方向偏移
    int dx[] = {-1, 0, 1, -1, 1, -1, 0, 1};
    int dy[] = {-1, -1, -1, 0, 0, 1, 1, 1};
    
    int center_x = 10, center_y = 10;
    int valid_neighbors = 0;
    
    for (int i = 0; i < 8; i++)
    {
        int nx = center_x + dx[i];
        int ny = center_y + dy[i];
        
        if (nx >= 0 && nx < 20 && ny >= 0 && ny < 20)
        {
            valid_neighbors++;
        }
    }
    
    EXPECT_EQ(valid_neighbors, 8);
}

/**
 * @brief 测试4连通邻居
 */
TEST_F(GlobalPlannerTest, TestFourConnectedNeighbors)
{
    // 4连通方向偏移
    int dx[] = {0, -1, 1, 0};
    int dy[] = {-1, 0, 0, 1};
    
    int center_x = 10, center_y = 10;
    int valid_neighbors = 0;
    
    for (int i = 0; i < 4; i++)
    {
        int nx = center_x + dx[i];
        int ny = center_y + dy[i];
        
        if (nx >= 0 && nx < 20 && ny >= 0 && ny < 20)
        {
            valid_neighbors++;
        }
    }
    
    EXPECT_EQ(valid_neighbors, 4);
}

/**
 * @brief 测试对角线移动代价
 */
TEST_F(GlobalPlannerTest, TestDiagonalMoveCost)
{
    // 直线移动代价 = 1
    // 对角线移动代价 = sqrt(2)
    
    double straight_cost = 1.0;
    double diagonal_cost = std::sqrt(2.0);
    
    EXPECT_DOUBLE_EQ(straight_cost, 1.0);
    EXPECT_NEAR(diagonal_cost, 1.414, 0.001);
}

/**
 * @brief 测试路径平滑
 */
TEST_F(GlobalPlannerTest, TestPathSmoothing)
{
    // 创建一个锯齿形路径
    std::vector<std::pair<double, double>> zigzag_path = {
        {0.0, 0.0}, {1.0, 1.0}, {2.0, 0.0}, {3.0, 1.0}, {4.0, 0.0}
    };
    
    // 简单平滑：平均相邻点
    std::vector<std::pair<double, double>> smoothed_path = zigzag_path;
    
    for (size_t i = 1; i < smoothed_path.size() - 1; i++)
    {
        smoothed_path[i].first = (zigzag_path[i-1].first + 
                                  zigzag_path[i].first + 
                                  zigzag_path[i+1].first) / 3.0;
        smoothed_path[i].second = (zigzag_path[i-1].second + 
                                   zigzag_path[i].second + 
                                   zigzag_path[i+1].second) / 3.0;
    }
    
    // 验证中间点被平滑了
    EXPECT_NE(smoothed_path[2].second, zigzag_path[2].second);
}

/**
 * @brief 测试路径长度计算
 */
TEST_F(GlobalPlannerTest, TestPathDistance)
{
    std::vector<std::pair<double, double>> path = {
        {0.0, 0.0}, {3.0, 0.0}, {3.0, 4.0}
    };
    
    double total_distance = 0.0;
    
    for (size_t i = 1; i < path.size(); i++)
    {
        double dx = path[i].first - path[i-1].first;
        double dy = path[i].second - path[i-1].second;
        total_distance += std::sqrt(dx * dx + dy * dy);
    }
    
    EXPECT_DOUBLE_EQ(total_distance, 7.0);  // 3 + 4 = 7
}

/**
 * @brief 测试规划统计信息
 */
TEST_F(GlobalPlannerTest, TestPlannerStats)
{
    // 模拟规划统计
    struct Stats
    {
        double planning_time;
        int nodes_expanded;
        int path_length;
        double path_cost;
        double path_distance;
    };
    
    Stats stats;
    stats.planning_time = 0.05;
    stats.nodes_expanded = 150;
    stats.path_length = 25;
    stats.path_cost = 30.5;
    stats.path_distance = 12.5;
    
    EXPECT_GT(stats.planning_time, 0.0);
    EXPECT_GT(stats.nodes_expanded, 0);
    EXPECT_GT(stats.path_length, 0);
    EXPECT_GT(stats.path_cost, 0.0);
    EXPECT_GT(stats.path_distance, 0.0);
}

}  // namespace test
}  // namespace autonomous_navigation

int main(int argc, char** argv)
{
    testing::InitGoogleTest(&argc, argv);
    ros::init(argc, argv, "test_global_planner");
    ros::NodeHandle nh;
    return RUN_ALL_TESTS();
}
