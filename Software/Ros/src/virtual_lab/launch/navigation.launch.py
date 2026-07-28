import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    pkg_virtual_lab = get_package_share_directory("virtual_lab")

    rviz_arg = DeclareLaunchArgument(
        "rviz",
        default_value="false"
    )

    rviz_config_arg = DeclareLaunchArgument(
        "rviz_config",
        default_value="navigation.rviz"
    )

    sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="True"
    )

    navigation_params = os.path.join(
        pkg_virtual_lab,
        "config",
        "navigation.yaml"
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        condition=IfCondition(LaunchConfiguration("rviz")),
        arguments=[
            "-d",
            PathJoinSubstitution([
                pkg_virtual_lab,
                "rviz",
                LaunchConfiguration("rviz_config")
            ])
        ],
        parameters=[
            {
                "use_sim_time": LaunchConfiguration("use_sim_time")
            }
        ]
    )

    controller_server = Node(
        package="nav2_controller",
        executable="controller_server",
        output="screen",
        parameters=[
            navigation_params,
            {
                "use_sim_time": LaunchConfiguration("use_sim_time")
            }
        ]
    )

    planner_server = Node(
        package="nav2_planner",
        executable="planner_server",
        output="screen",
        parameters=[
            navigation_params,
            {
                "use_sim_time": LaunchConfiguration("use_sim_time")
            }
        ]
    )

    behavior_server = Node(
        package="nav2_behaviors",
        executable="behavior_server",
        output="screen",
        parameters=[
            navigation_params,
            {
                "use_sim_time": LaunchConfiguration("use_sim_time")
            }
        ]
    )

    bt_navigator = Node(
        package="nav2_bt_navigator",
        executable="bt_navigator",
        output="screen",
        parameters=[
            navigation_params,
            {
                "use_sim_time": LaunchConfiguration("use_sim_time")
            }
        ]
    )

    smoother_server = Node(
        package="nav2_smoother",
        executable="smoother_server",
        output="screen",
        parameters=[
            navigation_params,
            {
                "use_sim_time": LaunchConfiguration("use_sim_time")
            }
        ]
    )

    waypoint_follower = Node(
        package="nav2_waypoint_follower",
        executable="waypoint_follower",
        output="screen",
        parameters=[
            navigation_params,
            {
                "use_sim_time": LaunchConfiguration("use_sim_time")
            }
        ]
    )

    velocity_smoother = Node(
        package="nav2_velocity_smoother",
        executable="velocity_smoother",
        output="screen",
        parameters=[
            navigation_params,
            {
                "use_sim_time": LaunchConfiguration("use_sim_time")
            }
        ]
    )

    lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        output="screen",
        parameters=[
            {
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "autostart": True,
                "node_names": [
                    "controller_server",
                    "planner_server",
                    "behavior_server",
                    "bt_navigator",
                    "smoother_server",
                    "waypoint_follower",
                    "velocity_smoother",
                ]
            }
        ]
    )

    ld = LaunchDescription()

    ld.add_action(rviz_arg)
    ld.add_action(rviz_config_arg)
    ld.add_action(sim_time_arg)

    ld.add_action(rviz)

    ld.add_action(controller_server)
    ld.add_action(planner_server)
    ld.add_action(behavior_server)
    ld.add_action(bt_navigator)
    ld.add_action(smoother_server)
    ld.add_action(waypoint_follower)
    ld.add_action(velocity_smoother)
    ld.add_action(lifecycle_manager)

    return ld
