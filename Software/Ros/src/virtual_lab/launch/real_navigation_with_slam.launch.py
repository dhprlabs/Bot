import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    pkg_virtual_lab = get_package_share_directory('virtual_lab')

    default_slam_params = os.path.join(pkg_virtual_lab, 'config', 'slam_toolbox_real.yaml')
    default_nav_params = os.path.join(pkg_virtual_lab, 'config', 'navigation_real.yaml')
    default_rviz_config = 'real_exploration.rviz'

    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='false',
        description='Launch RViz2 (default false for headless SBC/Jetson)'
    )

    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config', default_value=default_rviz_config,
        description='RViz config file'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Flag to enable use_sim_time (false for real robot)'
    )

    autostart_arg = DeclareLaunchArgument(
        'autostart', default_value='true',
        description='Automatically startup the nav2 stack'
    )

    # Path to SLAM Toolbox online async launch
    slam_toolbox_launch_path = os.path.join(
        get_package_share_directory('slam_toolbox'),
        'launch',
        'online_async_launch.py'
    )

    # Path to Nav2 navigation launch (planner, controller, costmaps, recoveries, bt_navigator)
    nav2_navigation_launch_path = os.path.join(
        get_package_share_directory('nav2_bringup'),
        'launch',
        'navigation_launch.py'
    )

    # Launch SLAM Toolbox
    slam_toolbox_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(slam_toolbox_launch_path),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'slam_params_file': default_slam_params,
        }.items()
    )

    # Launch Nav2 (without AMCL — SLAM provides map and map->odom)
    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_navigation_launch_path),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'params_file': default_nav_params,
            'autostart': LaunchConfiguration('autostart'),
        }.items()
    )

    # Launch RViz optionally
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', PathJoinSubstitution([pkg_virtual_lab, 'rviz', LaunchConfiguration('rviz_config')])],
        condition=IfCondition(LaunchConfiguration('rviz')),
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]
    )

    return LaunchDescription([
        rviz_arg,
        rviz_config_arg,
        use_sim_time_arg,
        autostart_arg,
        slam_toolbox_launch,
        navigation_launch,
        rviz_node,
    ])
