"""
avoidance_system.launch.py — One-click launch for the Eurobot Avoidance System & RShow Studio.
Launches the full production pipeline:
  1. beacon_detection_node (/scan -> /opponent/position)
  2. tracker_node (/opponent/position -> /opponent/track)
  3. safety_node (/opponent/track + STM32 topics -> /safety/speed_limit)
  4. avoidance_node (State machine)
  5. rshow_node (Interactive Studio at http://localhost:8080)

When sim:=true (default):
  6. lidar_mimic_node (Adversary wandering + 10 Hz /scan raycaster)
  7. stm32_mimic_node (Robot kinematics + 50 Hz STM32 topics)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sim_arg = DeclareLaunchArgument(
        'sim',
        default_value='true',
        description='Launch bench simulation nodes (lidar_mimic_node and stm32_mimic_node)'
    )
    is_sim = IfCondition(LaunchConfiguration('sim'))

    return LaunchDescription([
        sim_arg,

        # ── Bench Simulation Nodes (Ditchable when hardware is present) ──
        Node(
            package='lidar_localization',
            executable='lidar_mimic_node',
            name='lidar_mimic_node',
            output='screen',
            condition=is_sim
        ),
        Node(
            package='lidar_localization',
            executable='stm32_mimic_node',
            name='stm32_mimic_node',
            output='screen',
            condition=is_sim
        ),

        # ── Production Perception & Avoidance Pipeline ──
        Node(
            package='lidar_localization',
            executable='beacon_detection_node',
            name='beacon_detection_node',
            output='screen'
        ),
        Node(
            package='lidar_localization',
            executable='tracker_node',
            name='tracker_node',
            output='screen'
        ),
        Node(
            package='lidar_localization',
            executable='safety_node',
            name='safety_node',
            output='screen'
        ),
        Node(
            package='lidar_localization',
            executable='avoidance_node',
            name='avoidance_node',
            output='screen'
        ),

        # ── Visualization & Mission Studio (Pure UI) ──
        Node(
            package='lidar_localization',
            executable='rshow_node',
            name='rshow_node',
            output='screen'
        ),
    ])
