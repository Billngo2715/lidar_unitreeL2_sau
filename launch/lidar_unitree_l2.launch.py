from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    args = [
        DeclareLaunchArgument('local_ip',       default_value='192.168.1.2',         description='Local IP to bind'),
        DeclareLaunchArgument('local_port',      default_value='6201',              description='Local UDP port'),
        DeclareLaunchArgument('frame_id',        default_value='unilidar_lidar',    description='TF frame_id'),
        DeclareLaunchArgument('cloud_topic',     default_value='unilidar/cloud',    description='3D PointCloud2 topic'),
    ]

    lidar_node = Node(
        package='lidar_unitree_l2',
        executable='lidar_unitree_l2_node',
        name='lidar_unitree_l2',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'local_ip':       LaunchConfiguration('local_ip'),
            'local_port':     LaunchConfiguration('local_port'),
            'frame_id':       LaunchConfiguration('frame_id'),
            'cloud_topic':    LaunchConfiguration('cloud_topic'),
        }],
    )

    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='lidar_static_tf',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'unilidar_lidar'],
    )

    return LaunchDescription(args + [lidar_node, static_tf])
