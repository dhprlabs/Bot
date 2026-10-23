import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_explore = get_package_share_directory("explore")
    default_config = os.path.join(pkg_explore, "config", "params_real.yaml")

    use_sim_time = LaunchConfiguration("use_sim_time")
    namespace = LaunchConfiguration("namespace")
    params_file = LaunchConfiguration("params_file")

    declare_use_sim_time = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation clock if true (default false for real robot)"
    )

    declare_namespace = DeclareLaunchArgument(
        "namespace",
        default_value="",
        description="Namespace for the explore node"
    )

    declare_params_file = DeclareLaunchArgument(
        "params_file",
        default_value=default_config,
        description="Full path to parameter file for explore node"
    )

    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]

    explore_node = Node(
        package="explore",
        name="explore_node",
        namespace=namespace,
        executable="explore",
        parameters=[params_file, {"use_sim_time": use_sim_time}],
        output="screen",
        remappings=remappings,
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_namespace,
        declare_params_file,
        explore_node,
    ])
