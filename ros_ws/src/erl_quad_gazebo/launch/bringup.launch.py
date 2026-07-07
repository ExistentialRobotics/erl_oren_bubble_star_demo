"""Bring up the Gazebo Fortress quadrotor depth sim.

Starts gz-sim with the obstacle world (the drone is already spawned in it),
bridges the gz topics to ROS 2, opens RViz, and arms the flight controller.
Closing the Gazebo window shuts the whole launch down (no orphaned nodes).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory("erl_quad_gazebo")
    world = os.path.join(pkg, "worlds", "quad_depth.world")
    bridge_yaml = os.path.join(pkg, "config", "bridge.yaml")
    gui_config = os.path.join(pkg, "config", "gui.config")
    rviz_cfg = os.path.join(pkg, "rviz", "quad_depth.rviz")

    use_rviz = LaunchConfiguration("rviz")
    auto_enable = LaunchConfiguration("auto_enable")
    routine = LaunchConfiguration("routine")
    circle_duration = LaunchConfiguration("circle_duration")
    hold_after_passes = LaunchConfiguration("hold_after_passes")
    num_passes = LaunchConfiguration("num_passes")

    # Gazebo Fortress as a managed process; --gui-config forces our curated GUI.
    gz = ExecuteProcess(
        cmd=["ign", "gazebo", "-r", "-v3", "--gui-config", gui_config, world],
        output="screen",
    )

    # gz exiting (window closed / crash) shuts the whole launch down.
    gz_shutdown = RegisterEventHandler(
        OnProcessExit(
            target_action=gz,
            on_exit=[EmitEvent(event=Shutdown(reason="Gazebo exited"))],
        )
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[{"config_file": bridge_yaml}],
        output="screen",
    )

    # Gazebo emits the RGBD point cloud in the camera's *body* frame (x-fwd), not the
    # ROS optical convention, so camera_link is just base_link + 0.2 m forward, no
    # rotation (an optical rotation here would roll the cloud 90 deg).
    cam_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=["0.2", "0", "0", "0", "0", "0",
                   "quad/base_link", "quad/camera_link"],
        output="log",
    )

    # Optical frame for perception (OREN reconstructs depth in the OpenCV convention).
    # Consumers look up quad_world <- quad/camera_optical for the camera-to-world pose.
    cam_optical_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=["0", "0", "0", "-1.5708", "0", "-1.5708",
                   "quad/camera_link", "quad/camera_optical"],
        output="log",
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_cfg],
        condition=IfCondition(use_rviz),
        output="screen",
    )

    # MulticopterVelocityControl ignores twist until armed once via /quad/enable.
    enable = TimerAction(
        period=4.0,
        condition=IfCondition(auto_enable),
        actions=[
            ExecuteProcess(
                cmd=[
                    "ros2", "topic", "pub", "--once", "/quad/enable",
                    "std_msgs/msg/Bool", "{data: true}",
                ],
                output="screen",
            )
        ],
    )

    # Exploration routine (routine:=circle), delayed so odometry/bridge are up.
    circle = TimerAction(
        period=5.0,
        condition=LaunchConfigurationEquals("routine", "circle"),
        actions=[Node(
            package="erl_quad_gazebo", executable="circle_flight", output="screen",
            parameters=[{
                "duration": ParameterValue(circle_duration, value_type=float),
                "hold_after_passes": ParameterValue(hold_after_passes, value_type=bool),
                "num_passes": ParameterValue(num_passes, value_type=int),
                "use_sim_time": True,
            }])],
    )

    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("auto_enable", default_value="true"),
        DeclareLaunchArgument("routine", default_value="none"),
        DeclareLaunchArgument("circle_duration", default_value="0.0"),
        DeclareLaunchArgument("hold_after_passes", default_value="false"),
        DeclareLaunchArgument("num_passes", default_value="0"),
        gz,
        gz_shutdown,
        bridge,
        cam_tf,
        cam_optical_tf,
        rviz,
        enable,
        circle,
    ])
