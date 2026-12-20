# Symulator rękawicy w RViz (suwaki dłoni + mapowanie v2.2 z hamowaniem barku).
# Uruchomienie: conda activate ros_env, potem w tym folderze:
#   ros2 launch rekawica_sim.launch.py
#   ros2 launch rekawica_sim.launch.py demo:=true   ← samo przenosi kostkę (po 4 s)
import os
import sys
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

FOLDER = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description():
    with open(os.path.join(FOLDER, 'ramie.urdf')) as f:
        urdf = f.read()

    sim = [sys.executable, os.path.join(FOLDER, 'rekawica_sim.py')]
    demo = LaunchConfiguration('demo')
    return LaunchDescription([
        DeclareLaunchArgument('demo', default_value='false'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf}]),
        ExecuteProcess(cmd=sim, cwd=FOLDER, output='screen', condition=UnlessCondition(demo)),
        ExecuteProcess(cmd=sim + ['--demo'], cwd=FOLDER, output='screen', condition=IfCondition(demo)),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(FOLDER, 'ramie.rviz')]),
    ])
