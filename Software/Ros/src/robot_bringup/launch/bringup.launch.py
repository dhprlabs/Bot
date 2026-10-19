import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def static_tf(parent, child, x, y, z, yaw=0.0):
    return Node(
        package='tf2_ros', executable='static_transform_publisher',
        arguments=['--x', str(x), '--y', str(y), '--z', str(z),
                   '--roll', '0', '--pitch', '0', '--yaw', str(yaw),
                   '--frame-id', parent, '--child-frame-id', child])


def generate_launch_description():
    share = get_package_share_directory('robot_bringup')
    ekf_yaml = os.path.join(share, 'config', 'ekf.yaml')
    lidar_launch = os.path.join(
        get_package_share_directory('rp_lidar_c1'), 'launch', 'sllidar_c1_launch.py')

    return LaunchDescription([
        Node(package='servo_motor', executable='mecanum_driver',
             name='mecanum_driver_node', output='screen'),

        Node(package='bno08x_driver', executable='bno08x_driver',
             name='bno_imu_node', output='screen',
             parameters=[{
                 'i2c.bus': '/dev/i2c-7',
                 'i2c.address': '0x4A',
                 'frame_id': 'imu_link',
                 'publish.imu.rate': 50,
                 'publish.magnetic_field.enabled': False,
             }],
             remappings=[('/imu', '/imu/data')]),

        Node(package='robot_localization', executable='ekf_node',
             name='ekf_filter_node', output='screen', parameters=[ekf_yaml],
             remappings=[('odometry/filtered', '/odom')]),

        IncludeLaunchDescription(PythonLaunchDescriptionSource(lidar_launch)),

        # MEASURE these on the robot (metres from the robot centre)
        # imu_link has its Y-axis pointing forward, so yaw is -90 deg (-1.5707963 rad)
        static_tf('base_link', 'imu_link', 0.0, 0.0, 0.05, yaw=-1.5707963),
        static_tf('base_link', 'laser', 0.0, 0.0, 0.15),
    ])