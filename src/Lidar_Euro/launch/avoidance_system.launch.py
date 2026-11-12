"""
avoidance_system.launch.py — One-click launch for the entire Eurobot Avoidance System & RShow Studio.
Launches:
  1. tracker_node
  2. safety_node
  3. avoidance_node
  4. rshow_node (Interactive Studio at http://localhost:8080)
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        # Tracker: Converts raw detections to 50 Hz Kalman/Alpha-Beta filtered track
        Node(
            package='lidar_localization',
            executable='tracker_node',
            name='tracker_node',
            output='screen'
        ),

        # Safety Node: 50 Hz forward braking sweep and speed limit computation
        Node(
            package='lidar_localization',
            executable='safety_node',
            name='safety_node',
            output='screen'
        ),

        # Avoidance Node: State machine (CLEAR / SLOWING / STOPPED / REPLAN / BLOCKED)
        Node(
            package='lidar_localization',
            executable='avoidance_node',
            name='avoidance_node',
            output='screen'
        ),

        # RShow Studio: Web dashboard & STM32 motion mimic simulator
        Node(
            package='lidar_localization',
            executable='rshow_node',
            name='rshow_node',
            output='screen'
        ),
    ])
