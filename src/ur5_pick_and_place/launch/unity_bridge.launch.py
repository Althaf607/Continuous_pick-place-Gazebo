"""
Launch file to start the ROS-TCP-Endpoint alongside the pick-and-place system.
The ROS-TCP-Endpoint creates a TCP server that Unity's ROS-TCP-Connector connects to.

Usage:
  ros2 launch ur5_pick_and_place unity_bridge.launch.py

This starts:
  1. The original pick_and_place.launch.py (Gazebo + MoveIt + pick_and_place_node)
  2. The ROS-TCP-Endpoint node that bridges Unity ↔ ROS 2

PREREQUISITES:
  Install ros_tcp_endpoint:
    cd ~/cont_pick_place/src
    git clone -b main-ros2 https://github.com/Unity-Technologies/ROS-TCP-Endpoint.git ros_tcp_endpoint
    cd ~/cont_pick_place
    colcon build --packages-select ros_tcp_endpoint
    source install/setup.bash
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('ur5_pick_and_place')

    # ─── Arguments ──────────────────────────────────────────────────
    tcp_ip_arg = DeclareLaunchArgument(
        'tcp_ip',
        default_value='0.0.0.0',
        description='IP address for the ROS-TCP-Endpoint to bind on',
    )
    tcp_port_arg = DeclareLaunchArgument(
        'tcp_port',
        default_value='10000',
        description='Port for the ROS-TCP-Endpoint',
    )

    # ─── 1. Include the original pick-and-place launch ──────────────
    pick_and_place_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'pick_and_place.launch.py')
        ),
    )

    # ─── 2. ROS-TCP-Endpoint node ───────────────────────────────────
    # This creates the TCP server that Unity connects to
    ros_tcp_endpoint = Node(
        package='ros_tcp_endpoint',
        executable='default_server_endpoint',
        name='ros_tcp_endpoint',
        output='screen',
        parameters=[{
            'ROS_IP': LaunchConfiguration('tcp_ip'),
            'ROS_TCP_PORT': LaunchConfiguration('tcp_port'),
        }],
        emulate_tty=True,
    )

    return LaunchDescription([
        tcp_ip_arg,
        tcp_port_arg,
        pick_and_place_launch,
        ros_tcp_endpoint,
    ])
