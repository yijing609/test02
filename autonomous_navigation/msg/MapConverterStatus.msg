# 地图转换模块状态消息
# Status message for map converter module

std_msgs/Header header

# 状态代码: 0-空闲, 1-转换中, 2-转换完成, 3-错误
int8 status
int8 STATUS_IDLE = 0
int8 STATUS_CONVERTING = 1
int8 STATUS_COMPLETE = 2
int8 STATUS_ERROR = 3

# 输入地图类型: 0-点云, 1-OctoMap
int8 input_map_type
int8 INPUT_POINTCLOUD = 0
int8 INPUT_OCTOMAP = 1

# 输出地图信息
float32 map_resolution          # 地图分辨率(m/cell)
uint32 map_width                # 地图宽度(cells)
uint32 map_height               # 地图高度(cells)
geometry_msgs/Pose map_origin   # 地图原点位置

# 转换统计
float64 conversion_time         # 转换耗时(秒)
uint32 occupied_cells           # 占据格子数量
uint32 free_cells               # 空闲格子数量
uint32 unknown_cells            # 未知格子数量

# 错误信息
string error_message
