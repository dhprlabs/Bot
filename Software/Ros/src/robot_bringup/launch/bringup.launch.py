import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def static_tf(parent, child, x=0.0, y=0.0, z=0.0, roll=0.0, pitch=0.0, yaw=0.0):
    return Node(
        package='tf2_ros', executable='static_transform_publisher',
        arguments=['--x', str(x), '--y', str(y), '--z', str(z),
                   '--roll', str(roll), '--pitch', str(pitch), '--yaw', str(yaw),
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

        # ── Static transforms (all positions from CAD, REP-103: X-fwd, Y-left, Z-up) ──

        # IMU (BNO085): sensor Y->robot +X (fwd), sensor Z->robot +Z (up, verified by
        # accel=+9.65 m/s²), sensor X->robot -Y (right, by right-hand rule).
        # This is a pure -90° yaw rotation. No roll — chip is right-side up.
        static_tf('base_link', 'imu_link',
                  x=0.035947, y=0.045000, z=0.054000,
                  yaw=-1.5707963),

        # LiDAR (RPLidar C1): child frame must be 'laser' to match sllidar_ros2 default.
        # CAD xyz=(0.0621, 0.0, 0.1953). yaw=pi because the lidar's 0° scan direction
        # faces the robot's BACK — 180° rotation aligns scan X with robot forward (+X).
        static_tf('base_link', 'laser',
                  x=0.062147, y=0.000000, z=0.195300,
                  yaw=3.14159265),

        # Camera (RealSense D435i): tilted down 30.96 deg (pitch = -0.5404 rad).
        # y~0 (centred), x=0.0892 m forward, z=0.1264 m height.
        static_tf('base_link', 'camera_link',
                  x=0.089194, y=-0.000054, z=0.126412,
                  pitch=-0.540420),

        # Camera optical frame (standard REP-103 optical convention: Z-fwd, X-right, Y-down)
        static_tf('camera_link', 'camera_color_optical_frame',
                  x=0.0, y=0.0, z=0.0,
                  roll=-1.5707963, pitch=0.0, yaw=-1.5707963),
    ])