#!/usr/bin/env python3
"""
Launch file to run car_control_node with Micro-ROS Agent.
Connects microcontroller via serial interface.
"""

import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    # Declare launch arguments
    serial_port_arg = DeclareLaunchArgument(
        'serial_port',
        default_value='/dev/ttyUSB0',
        description='Serial port for Micro-ROS Agent connection'
    )
    
    baud_rate_arg = DeclareLaunchArgument(
        'baud_rate',
        default_value='115200',
        description='Serial baud rate for Micro-ROS Agent'
    )
    
    use_docker_arg = DeclareLaunchArgument(
        'use_docker',
        default_value='false',
        description='Use Docker for Micro-ROS Agent (true/false)'
    )
    
    # Get launch configuration
    serial_port = LaunchConfiguration('serial_port')
    baud_rate = LaunchConfiguration('baud_rate')
    
    # Micro-ROS Agent Node (runs from source)
    microros_agent_node = Node(
        package='micro_ros_agent',
        executable='micro_ros_agent',
        arguments=['serial', '--dev', serial_port, '-b', baud_rate],
        output='screen',
        name='micro_ros_agent',
        emulate_tty=True
    )
    
    # Car Control Node
    car_control_node = Node(
        package='car_control',
        executable='car_control_node',
        output='screen',
        name='car_control_node',
    )
    
    # Return launch description with all nodes
    return LaunchDescription([
        serial_port_arg,
        baud_rate_arg,
        use_docker_arg,
        microros_agent_node,
        car_control_node,
    ])
