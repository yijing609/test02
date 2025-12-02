from setuptools import setup

package_name = 'map_plan_stanley'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', [
            'launch/pipeline.launch.py',
            'launch/gazebo_pipeline.launch.py'
        ]),
        ('share/' + package_name + '/config', ['config/params.yaml']),
        ('share/' + package_name + '/gazebo/worlds', ['gazebo/worlds/flat_track.world']),
        ('share/' + package_name + '/gazebo/models/stanley_bot', ['gazebo/models/stanley_bot/model.sdf']),
        ('share/' + package_name + '/description', ['description/stanley_bot.urdf']),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=False,
    maintainer='GPT-5.1 Codex',
    maintainer_email='dev@example.com',
    description='Pipeline: 3D map projection, path planning, Stanley tracking with Gazebo sim.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pointcloud_to_grid = map_plan_stanley.pointcloud_to_grid_node:main',
            'a_star_planner = map_plan_stanley.a_star_planner_node:main',
            'stanley_tracker = map_plan_stanley.stanley_tracker_node:main',
            'publish_demo_goals = map_plan_stanley.publish_demo_goals:main'
        ],
    },
)
