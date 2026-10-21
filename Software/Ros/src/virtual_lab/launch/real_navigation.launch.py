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

    default_map = '/home/student/jetbot/maps/my_map.yaml'
    default_amcl_params = os.path.join(pkg_virtual_lab, 'config', 'amcl_real.yaml')
    default_nav_params = os.path.join(pkg_virtual_lab, 'config', 'navigation_real.yaml')

    map_arg = DeclareLaunchArgument(
        'map', default_value=default_map,
        description='Full path to map yaml file to load'
    )

    autostart_arg = DeclareLaunchArgument(
        'autostart', default_value='true',
        description='Automatically startup the nav2 stack'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Use simulation (Gazebo) clock if true'
    )

    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='false',
        description='Launch RViz2 (default false for headless SBC/Jetson)'
    )

    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config', default_value='real_navigation.rviz',
        description='RViz config file'
    )

    nav2_localization_launch_path = os.path.join(
        get_package_share_directory('nav2_bringup'),
        'launch',
        'localization_launch.py'
    )

    nav2_navigation_launch_path = os.path.join(
        get_package_share_directory('nav2_bringup'),
        'launch',
        'navigation_launch.py'
    )

    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_localization_launch_path),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'params_file': default_amcl_params,
            'map': LaunchConfiguration('map'),
            'autostart': LaunchConfiguration('autostart'),
        }.items()
    )

    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_navigation_launch_path),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'params_file': default_nav_params,
            'autostart': LaunchConfiguration('autostart'),
        }.items()
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', PathJoinSubstitution([pkg_virtual_lab, 'rviz', LaunchConfiguration('rviz_config')])],
        condition=IfCondition(LaunchConfiguration('rviz')),
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]
    )

    return LaunchDescription([
        map_arg,
        autostart_arg,
        use_sim_time_arg,
        rviz_arg,
        rviz_config_arg,
        localization_launch,
        navigation_launch,
        rviz_node,
    ])
