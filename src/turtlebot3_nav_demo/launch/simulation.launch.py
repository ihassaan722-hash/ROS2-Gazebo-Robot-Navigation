"""Launch TurtleBot3 Gazebo simulation, RViz, and an optional baseline controller.

Examples:
  ros2 launch turtlebot3_nav_demo simulation.launch.py controller:=none
  ros2 launch turtlebot3_nav_demo simulation.launch.py controller:=obstacle_avoider
  ros2 launch turtlebot3_nav_demo simulation.launch.py controller:=goal_navigator

The goal_navigator baseline ignores LiDAR obstacles; use it only as a demonstration.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    tb3 = get_package_share_directory('turtlebot3_gazebo')
    pkg = get_package_share_directory('turtlebot3_nav_demo')
    cfg = os.path.join(pkg, 'rviz', 'navigation.rviz')
    controller = LaunchConfiguration('controller')
    no_controller = PythonExpression(["'", controller, "' == 'none'"])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3, 'launch', 'turtlebot3_world.launch.py'))
    )
    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2',
        arguments=['-d', cfg],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )
    driver = Node(
        package='turtlebot3_nav_demo', executable=controller, name=controller,
        parameters=[{'use_sim_time': True}],
        condition=UnlessCondition(no_controller),
        output='screen',
    )
    return LaunchDescription([
        DeclareLaunchArgument('controller', default_value='obstacle_avoider',
            description='obstacle_avoider | goal_navigator | none'),
        gazebo,
        rviz,
        TimerAction(period=8.0, actions=[driver]),
    ])
