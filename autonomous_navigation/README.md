# Autonomous Navigation System（自主导航系统）

[![ROS Version](https://img.shields.io/badge/ROS-Noetic-blue)](http://wiki.ros.org/noetic)
[![License](https://img.shields.io/badge/License-MIT-green)](LICENSE)

一个基于ROS的模块化自主导航系统，包含三维地图转换、路径规划和Stanley轨迹跟踪功能。

## 功能特性

- 🗺️ **地图转换**：将点云/OctoMap转换为二维占据栅格地图
- 🛤️ **全局路径规划**：A*和Dijkstra算法
- 🚗 **局部路径规划**：DWA动态窗口算法
- 🎯 **轨迹跟踪**：Stanley控制器
- 🧪 **完整测试**：单元测试、集成测试、Gazebo仿真

## 快速开始

### 环境要求

- Ubuntu 20.04
- ROS Noetic
- Gazebo 11

### 安装

```bash
# 安装依赖
sudo apt install -y ros-noetic-navigation ros-noetic-octomap-ros ros-noetic-pcl-ros

# 创建工作空间
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
git clone <repository_url> autonomous_navigation

# 编译
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

### 运行

```bash
# 启动Gazebo仿真
roslaunch autonomous_navigation gazebo_simulation.launch

# 或者单独启动各模块
roslaunch autonomous_navigation map_converter.launch
roslaunch autonomous_navigation global_planner.launch
roslaunch autonomous_navigation stanley_tracker.launch
```

## 模块说明

| 模块 | 功能 | 节点 |
|------|------|------|
| 地图转换 | 3D→2D地图 | `map_converter_node` |
| 全局规划 | A*/Dijkstra | `global_planner_node` |
| 局部规划 | DWA避障 | `local_planner_node` |
| 轨迹跟踪 | Stanley控制 | `stanley_controller_node` |

## 项目结构

```
autonomous_navigation/
├── include/          # 头文件
├── src/              # 源代码
├── msg/              # 消息定义
├── srv/              # 服务定义
├── cfg/              # 动态参数配置
├── config/           # YAML配置文件
├── launch/           # 启动文件
├── test/             # 测试代码
├── worlds/           # Gazebo世界
├── urdf/             # 机器人模型
├── rviz/             # RViz配置
└── docs/             # 文档
```

## 使用文档

- [项目结构说明](docs/项目结构说明.md)
- [模块说明文档](docs/模块说明文档.md)
- [接口说明文档](docs/接口说明文档.md)
- [测试运行文档](docs/测试运行文档.md)
- [项目总结](docs/项目总结.md)

## 配置参数

### Stanley控制器核心参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| k_gain | 2.5 | Stanley增益 |
| k_soft | 1.0 | 软化参数 |
| max_speed | 0.5 | 最大速度(m/s) |
| max_steering_angle | 0.6 | 最大转向角(rad) |

### 运行时参数调整

```bash
rosrun rqt_reconfigure rqt_reconfigure
```

## 测试

```bash
# 运行所有单元测试
catkin_make run_tests

# 运行特定测试
rosrun autonomous_navigation test_stanley_controller

# Gazebo仿真测试
roslaunch autonomous_navigation gazebo_simulation.launch
rosrun autonomous_navigation test_navigation.py
```

## 话题接口

### 输入
- `/input_pointcloud` - 点云数据
- `/path` - 待跟踪路径
- `/odom` - 里程计

### 输出
- `/output_occupancy_grid` - 占据栅格地图
- `/global_path` - 全局路径
- `/cmd_vel` - 速度命令
- `/stanley_status` - 跟踪状态

## 许可证

MIT License

## 作者

Developer - developer@example.com

## 致谢

- ROS Navigation Stack
- Stanford Stanley Paper
- PCL Library
