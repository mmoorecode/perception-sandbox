import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    rviz_config = os.path.join(get_package_share_directory('pointcloud_perception'), 'config', 'perception.rviz')
    return LaunchDescription([
        Node(
            package='pointcloud_perception',
            executable='perception_node',
            name='pointcloud_perception',
            output='screen'
        ),
        Node(
            package='rviz2',
            executable="rviz2",
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config]
        ),
        Node(
            package='tf2_ros',
            executable="static_transform_publisher",
            name='tf2_ros',
            output='screen',
            arguments=['--x', '0.0', '--y', '0.0', '--z', '0.5', '--roll', '0.0', '--pitch', '0.2618', '--yaw', '0.0', '--frame-id', 'base_link', '--child-frame-id', 'sensor_link']
        )
    ])