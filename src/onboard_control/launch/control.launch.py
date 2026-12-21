"""Launch the headless onboard control service with the shared production parameters."""

from __future__ import annotations

from pathlib import Path
import runpy
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import EqualsSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """Start the same C++ control node used by both SITL and hardware deployments."""
    root = next(parent for parent in Path(__file__).resolve().parents
                if (parent / "project_configuration.py").is_file())
    configuration = runpy.run_path(str(root / "project_configuration.py"))
    parameter_file = str(configuration["config_file"]("control.yaml", root))
    bundled_worker = str(root / "line_follow" / "run.sh")
    return LaunchDescription(
        [
            DeclareLaunchArgument("config_file", default_value=parameter_file,
                                  description="Selected project source parameter file."),
            DeclareLaunchArgument(
                "navigation_switch_script", default_value="",
                description="Absolute ground-only navigation restart script; empty disables switching.",
            ),
            DeclareLaunchArgument(
                "line_follow_worker", default_value=bundled_worker,
                description="Private camera worker. Empty or missing allows straight fallback.",
            ),
            Node(
                package="onboard_control",
                executable="onboard_control_node",
                name="onboard_control_node",
                output="screen",
                parameters=[LaunchConfiguration("config_file"), {
                    "line_follow_worker": ParameterValue(
                        LaunchConfiguration("line_follow_worker"), value_type=str,
                    ),
                    "line_follow_preload": ParameterValue(
                        EqualsSubstitution(LaunchConfiguration("line_follow_worker"), bundled_worker),
                        value_type=bool,
                    ),
                    "navigation_switch_script": ParameterValue(
                        LaunchConfiguration("navigation_switch_script"), value_type=str,
                    ),
                }],
            )
        ]
    )
