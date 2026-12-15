"""Planner-only run: the scenario (window, goal and, here, the mocap poses of the parked drones) and the planner for the first
`level` drones; no drone flies. Ask for plans by hand (README, Quick start). Arguments: level:=1|2|3, scenario:=cross|
same_side|moving."""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    config = Path(get_package_share_directory("krazy8_bringup")) / "config"
    level = int(LaunchConfiguration("level").perform(context))
    scenario = config / "scenarios" / (LaunchConfiguration("scenario").perform(context) + ".yaml")
    common = yaml.safe_load((config / "common.yaml").read_text())["/**"]["ros__parameters"]
    first = {"drone_names": common["drone_names"][:level]}
    return [
        Node(
            package="krazy8_sim",
            executable="scenario_node",
            parameters=[str(config / "common.yaml"), str(scenario), first, {"publish_poses": True}],
        ),
        Node(
            package="krazy8_control",
            executable="planner_node",
            output="screen",
            parameters=[str(config / "common.yaml"), str(config / "planner.yaml"), first],
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("level", default_value="3"),
            DeclareLaunchArgument("scenario", default_value="cross"),
            OpaqueFunction(function=nodes),
        ]
    )
