#!/usr/bin/env python3
"""Launch the rm27_heavy IMU subscriber test (gimbal_imu from /dynamic_joint_states)."""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
    default_executable = os.path.join(repo_root, "build", "heavy_imu_test")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "executable",
                default_value=default_executable,
                description="Path to the heavy IMU test executable",
            ),
            ExecuteProcess(
                cmd=[LaunchConfiguration("executable")],
                output="screen",
            ),
        ]
    )
