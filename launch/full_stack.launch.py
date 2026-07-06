#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node


def generate_launch_description():

    # ----------------------------------------------------------------------
    # Micro XRCE Agent
    # ----------------------------------------------------------------------
    microxrce_agent = ExecuteProcess(
        cmd=[
            "MicroXRCEAgent",
            "udp4",
            "-p",
            "8888"
        ],
        output="screen"
    )

    # ----------------------------------------------------------------------
    # PX4 + Gazebo
    # ----------------------------------------------------------------------
    px4 = ExecuteProcess(
        cmd=[
            "bash",
            "-c",
            "cd ~/PX4-Autopilot && make px4_sitl gz_x500"
        ],
        output="screen"
    )

    # ----------------------------------------------------------------------
    # Gazebo Bridges
    # ----------------------------------------------------------------------

    gps_bridge = ExecuteProcess(
        cmd=[
            "ros2",
            "run",
            "ros_gz_bridge",
            "parameter_bridge",
            "/world/default/model/prius_hybrid/link/sensors/sensor/navsat_sensor/navsat@sensor_msgs/msg/NavSatFix[gz.msgs.NavSat"
        ],
        output="screen"
    )

    cmd_vel_bridge = ExecuteProcess(
        cmd=[
            "ros2",
            "run",
            "ros_gz_bridge",
            "parameter_bridge",
            "/model/prius_hybrid/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist"
        ],
        output="screen"
    )

    clock_bridge = ExecuteProcess(
        cmd=[
            "ros2",
            "run",
            "ros_gz_bridge",
            "parameter_bridge",
            "/world/default/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"
        ],
        output="screen"
    )

    # ----------------------------------------------------------------------
    # ROS2 Nodes
    # ----------------------------------------------------------------------

    car_mover = Node(
        package="drone_system",
        executable="car_mover",
        name="car_mover",
        output="screen"
    )

    car_position_bridge = Node(
        package="drone_system",
        executable="car_position_bridge",
        name="car_position_bridge",
        output="screen"
    )

    follower = Node(
        package="drone_system",
        executable="follower",
        name="follower",
        output="screen"
    )

    drone_controller = Node(
        package="drone_system",
        executable="drone_controller",
        name="drone_controller",
        output="screen"
    )

    return LaunchDescription([

        microxrce_agent,


        TimerAction(
            period=2.0,
            actions=[px4]
        ),

        # Wait for Gazebo to finish loading
        TimerAction(
            period=12.0,
            actions=[
                gps_bridge,
                cmd_vel_bridge,
                clock_bridge
            ]
        ),

        # Wait until bridges are active
        TimerAction(
            period=15.0,
            actions=[car_mover]
        ),

        TimerAction(
            period=16.0,
            actions=[car_position_bridge]
        ),

        TimerAction(
            period=17.0,
            actions=[follower]
        ),

        TimerAction(
            period=18.0,
            actions=[drone_controller]
        ),

    ])