# Uruchomienie: conda activate ros_env, potem w tym folderze:
#   ros2 launch display.launch.py
import os
from launch import LaunchDescription
from launch_ros.actions import Node

FOLDER = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description():
    with open(os.path.join(FOLDER, 'ramie.urdf')) as f:
        urdf = f.read()

    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(FOLDER, 'ramie.rviz')]),
    ])
