# 路径规划模块状态消息
# Status message for path planner module

std_msgs/Header header

# 规划状态: 0-空闲, 1-规划中, 2-规划成功, 3-规划失败
int8 status
int8 STATUS_IDLE = 0
int8 STATUS_PLANNING = 1
int8 STATUS_SUCCESS = 2
int8 STATUS_FAILED = 3

# 规划类型: 0-全局规划, 1-局部规划
int8 planner_type
int8 PLANNER_GLOBAL = 0
int8 PLANNER_LOCAL = 1

# 使用的算法
string algorithm_name

# 路径信息
uint32 path_length              # 路径点数量
float64 path_distance           # 路径总长度(米)
float64 planning_time           # 规划耗时(秒)

# 起点和终点
geometry_msgs/PoseStamped start_pose
geometry_msgs/PoseStamped goal_pose

# 是否需要重新规划
bool replanning_needed

# 错误信息
string error_message
