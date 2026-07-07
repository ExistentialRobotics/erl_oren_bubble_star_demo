"""Fly the circle laps (OREN maps online), then plan + optimize + fly a trajectory.

bringup (circle, hold_after_passes) -> oren_mapping_node (serves /query_sdf) ->
trajectory_planner (waits for /quad/laps_done, plans + flies a tour of random circle
waypoints). The launch shuts down when the planner exits. Run: `pixi run sim-oren`.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    LogInfo,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory("erl_quad_gazebo")
    bringup = os.path.join(pkg, "launch", "bringup.launch.py")
    oren_params = os.path.join(pkg, "config", "oren_ros_params.yaml")
    default_trainer_cfg = os.path.join(pkg, "config", "oren_trainer_fast.yaml")

    rviz = LaunchConfiguration("rviz")
    trainer_config = LaunchConfiguration("trainer_config")
    planning_resolution = LaunchConfiguration("planning_resolution")
    num_passes = LaunchConfiguration("num_passes")
    sample_radius = LaunchConfiguration("sample_radius")
    num_trajectories = LaunchConfiguration("num_trajectories")

    # Sim + flight laps (hold_after_passes: the circle yields cmd_vel via /quad/laps_done).
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(bringup),
        launch_arguments={
            "routine": "circle",
            "hold_after_passes": "true",
            "num_passes": num_passes,
            "rviz": rviz,
        }.items(),
    )

    # Cuts depth to OREN after the laps so it goes idle during the flight (see depth_gate.py).
    depth_gate = Node(
        package="erl_quad_gazebo",
        executable="depth_gate",
        name="depth_gate",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    # OREN neural-SDF mapper (torch/CUDA, ~10 s warmup); serves /query_sdf.
    mapping = Node(
        package="erl_quad_gazebo",
        executable="oren_mapping_node",
        name="oren_mapping_node",
        output="screen",
        parameters=[
            oren_params,
            {"trainer_config_path": trainer_config},
            {"use_sim_time": True},
        ],
    )

    # Post-lap planner: waits for /quad/laps_done, plans + optimizes + flies. Its exit ends the run.
    planner = Node(
        package="erl_quad_gazebo",
        executable="trajectory_planner",
        name="trajectory_planner",
        output="screen",
        parameters=[
            {"planning_resolution": ParameterValue(planning_resolution, value_type=float)},
            {"sample_radius": ParameterValue(sample_radius, value_type=float)},
            {"num_trajectories": ParameterValue(num_trajectories, value_type=int)},
            {"use_sim_time": True},
        ],
    )
    shutdown_after_flight = RegisterEventHandler(
        OnProcessExit(
            target_action=planner,
            on_exit=[
                LogInfo(msg="trajectory flown; shutting down."),
                EmitEvent(event=Shutdown(reason="trajectory complete")),
            ],
        )
    )
    # Backstop: force shutdown after max_seconds even if the planner never finishes.
    backstop = TimerAction(
        period=LaunchConfiguration("max_seconds"),
        actions=[
            LogInfo(msg="max_seconds reached; shutting down."),
            EmitEvent(event=Shutdown(reason="max_seconds reached")),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("planning_resolution", default_value="0.2"),
        DeclareLaunchArgument(
            "num_passes", default_value="0",
            description="0 = all configured circle passes; 1 for a short single-lap run."),
        DeclareLaunchArgument(
            "sample_radius", default_value="3.5",
            description="Radius of the circle the planned waypoints sit on."),
        DeclareLaunchArgument(
            "num_trajectories", default_value="6",
            description="Number of random circle waypoints to plan + fly in sequence."),
        DeclareLaunchArgument(
            "max_seconds", default_value="360.0",
            description="Backstop: force shutdown after this many seconds."),
        DeclareLaunchArgument(
            "trainer_config", default_value=default_trainer_cfg,
            description="OREN TrainerConfig YAML (default: oren_trainer_fast.yaml; "
                        "pass config/oren_trainer.yaml for the denser/slower map)."),
        sim,
        depth_gate,
        mapping,
        planner,
        shutdown_after_flight,
        backstop,
    ])
