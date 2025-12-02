# Stanley轨迹跟踪模块状态消息
# Status message for Stanley trajectory tracker module

std_msgs/Header header

# 跟踪状态: 0-空闲, 1-跟踪中, 2-到达目标, 3-跟踪失败
int8 status
int8 STATUS_IDLE = 0
int8 STATUS_TRACKING = 1
int8 STATUS_GOAL_REACHED = 2
int8 STATUS_FAILED = 3

# 当前跟踪信息
float64 cross_track_error       # 横向误差(米)
float64 heading_error           # 航向误差(弧度)
float64 velocity                # 当前速度(m/s)

# Stanley控制器输出
float64 steering_angle          # 转向角(弧度)
float64 linear_velocity_cmd     # 线速度命令(m/s)
float64 angular_velocity_cmd    # 角速度命令(rad/s)

# 路径跟踪进度
uint32 current_waypoint_index   # 当前目标路径点索引
uint32 total_waypoints          # 总路径点数量
float64 distance_to_goal        # 到目标点的距离(米)
float64 progress_percentage     # 跟踪进度百分比

# Stanley参数
float64 k_gain                  # Stanley增益参数k
float64 k_soft                  # 软化参数
float64 max_steering_angle      # 最大转向角

# 错误信息
string error_message
