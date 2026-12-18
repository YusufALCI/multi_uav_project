#!/usr/bin/env python3

from pathlib import Path
import shutil
import sys

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from multi_uav_bringup import sitl_manager
from multi_uav_bringup.simulation_generator import (
    generate_world,
    load_config,
)


def launch_setup(context, *args, **kwargs):
    package_share = Path(
        get_package_share_directory("multi_uav_bringup")
    )

    config_path = package_share / "config" / "simulation.yaml"
    world_template = (
        package_share / "templates" / "world" / "multi_uav.sdf"
    )
    model_template = (
        package_share / "templates" / "models" / "iris_with_gimbal.sdf"
    )

    config = load_config(config_path)

    count_argument = LaunchConfiguration("uav_count").perform(context).strip()

    uav_count = (
        int(count_argument)
        if count_argument
        else int(config["uav"]["count"])
    )

    if not 1 <= uav_count <= 255:
        raise ValueError("uav_count must be between 1 and 255.")

    gz_executable = shutil.which("gz")

    if gz_executable is None:
        raise RuntimeError("Gazebo command 'gz' was not found in PATH.")

    generated_world = (
        Path.home()
        / ".ros"
        / "multi_uav"
        / "generated"
        / "multi_uav.sdf"
    )

    # Generate the world before starting any simulation process.
    generate_world(
        config_path=config_path,
        output_path=generated_world,
        uav_count=uav_count,
        world_template_path=world_template,
        model_template_path=model_template,
    )

    print(
        f"\nStarting simulation with {uav_count} UAV(s).",
        flush=True,
    )

    gazebo = ExecuteProcess(
        cmd=[
            gz_executable,
            "sim",
            "-r",
            str(generated_world),
        ],
        name="gazebo",
        output="screen",
        emulate_tty=True,
    )

    sitl = ExecuteProcess(
        cmd=[
            sys.executable,
            str(Path(sitl_manager.__file__).resolve()),
            "--config",
            str(config_path),
            "--uav-count",
            str(uav_count),
        ],
        name="ardupilot_sitl_manager",
        output="screen",
        emulate_tty=True,
    )

    mavros_launch_path = package_share / "launch" / "multi_uav.launch.py"

    mavros = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(mavros_launch_path)),
        launch_arguments={
            "uav_count": str(uav_count),
        }.items(),
    )

    # Start Gazebo first, then SITL (--no-mavproxy), then MAVROS + ROS nodes
    # so each SITL TCP server (5760, 5770, ...) is listening before MAVROS connects.
    return [
        gazebo,
        TimerAction(
            period=4.0,
            actions=[sitl],
        ),
        TimerAction(
            period=10.0,
            actions=[mavros],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "uav_count",
            default_value="",
            description=(
                "Number of UAVs. If omitted, simulation.yaml is used."
            ),
        ),
        OpaqueFunction(function=launch_setup),
    ])
