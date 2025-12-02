from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('map_plan_stanley')
    params_file = LaunchConfiguration('params_file')
    world_file = PathJoinSubstitution([pkg_share, 'gazebo', 'worlds', 'flat_track.world'])
    model_path = PathJoinSubstitution([pkg_share, 'gazebo', 'models', 'stanley_bot', 'model.sdf'])
    desc_file = PathJoinSubstitution([pkg_share, 'description', 'stanley_bot.urdf'])

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('gazebo_ros'), 'launch', 'gazebo.launch.py'])
        ),
        launch_arguments={'world': world_file}.items(),
    )

    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_stanley_bot',
        arguments=['-entity', 'stanley_bot', '-file', model_path],
    )

    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        arguments=[desc_file],
    )

    nodes = [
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
        ),
    ]

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'params_file',
                default_value=PathJoinSubstitution([pkg_share, 'config', 'params.yaml']),
            ),
            gazebo_launch,
            spawn_robot,
            robot_state_pub,
        ]
        + nodes
    )
