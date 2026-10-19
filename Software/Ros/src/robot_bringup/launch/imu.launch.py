from launch import LaunchDescription
from launch_ros.actions import Node


def static_tf(parent, child, x, y, z, yaw=0.0):
    return Node(
        package='tf2_ros', executable='static_transform_publisher',
        arguments=['--x', str(x), '--y', str(y), '--z', str(z),
                   '--roll', '0', '--pitch', '0', '--yaw', str(yaw),
                   '--frame-id', parent, '--child-frame-id', child])


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='bno08x_driver',
            executable='bno08x_driver',
            name='bno_imu_node',
            output='screen',
            parameters=[{
                'i2c.bus': '/dev/i2c-7',
                'i2c.address': '0x4A',
                'frame_id': 'imu_link',
                'publish.imu.rate': 50,
                'publish.magnetic_field.enabled': False,
            }],
            remappings=[('/imu', '/imu/data')],
        ),

        # Sensor Y-axis faces forward -> yaw = -90 deg (-1.5707963 rad)
        static_tf('base_link', 'imu_link', 0.0, 0.0, 0.05, yaw=-1.5707963),
    ])
