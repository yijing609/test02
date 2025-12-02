from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params_file = LaunchConfiguration('params_file')

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'params_file',
                default_value='$(find-pkg-share map_plan_stanley)/config/params.yaml',
            ),
            Node(
                package='map_plan_stanley',
                executable='pointcloud_to_grid',
                name='pointcloud_to_grid',
                parameters=[params_file],
                output='screen',
            ),
            Node(
                package='map_plan_stanley',
                executable='a_star_planner',
                name='a_star_planner',
                parameters=[params_file],
                output='screen',
            ),
            Node(
                package='map_plan_stanley',
                executable='stanley_tracker',
                name='stanley_tracker',
                parameters=[params_file],
                output='screen',
            ),
            Node(
                package='map_plan_stanley',
                executable='publish_demo_goals',
                name='publish_demo_goals',
                parameters=[params_file],
                output='screen',
            ),
        ]
    )
