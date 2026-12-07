"""Scenario (sim) and planner for the first `level` drones. Arguments: level:=1|2|3, scenario:=cross|same_side."""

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
    first = {"drone_names": common["drone_names"][:level], "origin_topics": common["origin_topics"][:level]}
    return [Node(package="krazy8_sim", executable="scenario_node", parameters=[str(config / "common.yaml"),
                                                                                str(scenario), first]),
            Node(package="krazy8_control", executable="planner_node",
                 parameters=[str(config / "common.yaml"), str(config / "planner.yaml"), first])]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument("level", default_value="3"),
                              DeclareLaunchArgument("scenario", default_value="cross"),
                              OpaqueFunction(function=nodes)])
