from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Enable Matplotlib visualizer'),
        Node(package='warehouse_amr', executable='simulator', output='screen'),
        Node(package='warehouse_amr', executable='planner', output='screen'),
        Node(package='warehouse_amr', executable='controller', output='screen'),
        Node(package='warehouse_amr', executable='gui', output='screen',
             condition=IfCondition(LaunchConfiguration('gui'))),
    ])
