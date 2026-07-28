import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    pkg_virtual_lab = get_package_share_directory('virtual_lab')

    gazebo_models_path, _ = os.path.split(pkg_virtual_lab)
    os.environ["IGN_GAZEBO_RESOURCE_PATH"] += os.pathsep + gazebo_models_path

    # ------------------------------------------------------------------
    # Launch Arguments
    # ------------------------------------------------------------------

    rviz_launch_arg = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Open RViz'
    )

    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value='localization.rviz',
        description='RViz config file'
    )

    sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='True',
        description='Use simulation clock'
    )

    # ------------------------------------------------------------------
    # Paths
    # ------------------------------------------------------------------

    interactive_marker_config = os.path.join(
        get_package_share_directory('interactive_marker_twist_server'),
        'config',
        'linear.yaml'
    )

    localization_params = os.path.join(
        pkg_virtual_lab,
        'config',
        'amcl_localization.yaml'
    )

    map_yaml = os.path.join(
        pkg_virtual_lab,
        'maps',
        'industrial_warehouse.yaml'
    )

    # ------------------------------------------------------------------
    # RViz
    # ------------------------------------------------------------------

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=[
            '-d',
            PathJoinSubstitution([
                pkg_virtual_lab,
                'rviz',
                LaunchConfiguration('rviz_config')
            ])
        ],
        condition=IfCondition(LaunchConfiguration('rviz')),
        parameters=[
            {
                'use_sim_time': LaunchConfiguration('use_sim_time')
            }
        ]
    )

    # ------------------------------------------------------------------
    # Interactive Marker
    # ------------------------------------------------------------------

    marker_server = Node(
        package='interactive_marker_twist_server',
        executable='marker_server',
        name='twist_server_node',
        output='screen',
        parameters=[
            interactive_marker_config,
            {
                'use_sim_time': LaunchConfiguration('use_sim_time')
            }
        ]
    )

    # ------------------------------------------------------------------
    # Map Server
    # ------------------------------------------------------------------

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'yaml_filename': map_yaml
            }
        ]
    )

    # ------------------------------------------------------------------
    # AMCL
    # ------------------------------------------------------------------

    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[
            localization_params,
            {
                'use_sim_time': LaunchConfiguration('use_sim_time')
            }
        ]
    )

    # ------------------------------------------------------------------
    # Lifecycle Manager
    # ------------------------------------------------------------------

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'autostart': True,
                'node_names': [
                    'map_server',
                    'amcl'
                ]
            }
        ]
    )

    # ------------------------------------------------------------------
    # Launch Description
    # ------------------------------------------------------------------

    ld = LaunchDescription()

    ld.add_action(rviz_launch_arg)
    ld.add_action(rviz_config_arg)
    ld.add_action(sim_time_arg)

    ld.add_action(rviz_node)
    ld.add_action(marker_server)
    ld.add_action(map_server)
    ld.add_action(amcl)
    ld.add_action(lifecycle_manager)

    return ld
