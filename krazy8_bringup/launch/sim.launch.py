"""The whole sim flight: Crazyswarm2's sim server, the scenario and the mocap pose publisher, plus our nodes, which
real.launch.py starts (the same ones the lab runs, on the sim's clock, with no lab overlay and the scenario's goal).
Every drone of common.yaml exists; the mission flies the levels in a row, level N with the first N drones.
Arguments: levels:=1,2,3 (the levels to fly, in order; a single one such as 2 flies just that), scenario:=moving|cross|
same_side (moving: the window moves between levels), rviz:=true|false."""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIM_TIME = {"use_sim_time": True}  # the sim steps free of wall time and publishes /clock


def load(path, node):
    """The parameters of `node` in a params file."""
    return yaml.safe_load(Path(path).read_text())[node]["ros__parameters"]


def nodes(context):
    config = Path(get_package_share_directory("krazy8_bringup")) / "config"
    scenario = config / "scenarios" / (LaunchConfiguration("scenario").perform(context) + ".yaml")
    common = load(config / "common.yaml", "/**")

    # crazyflies.yaml of the sim server, from the scenario's start positions (the one place they live)
    flat = load(scenario, "scenario_node")["start_positions"]
    robots = {name: {"enabled": True, "initial_position": flat[3 * i:3 * i + 3], "type": "cf21"}
              for i, name in enumerate(common["drone_names"])}
    crazyflies = {"fileversion": 3, "robots": robots, "robot_types": {"cf21": {"connection": "crazyflie"}}}
    urdf = Path(get_package_share_directory("crazyflie_description")) / "urdf" / "crazyflie_description.urdf"
    server = [crazyflies, str(config / "sim" / "server.yaml"), {"robot_description": urdf.read_text()}]

    return [
        Node(package="crazyflie_sim", executable="crazyflie_server", name="crazyflie_server", output="screen",
             emulate_tty=True, parameters=server),
        Node(package="krazy8_sim", executable="scenario_node",
             parameters=[str(config / "common.yaml"), str(scenario), SIM_TIME]),
        Node(package="krazy8_sim", executable="sim_pose_node",
             parameters=[str(config / "common.yaml"), str(config / "sim_pose.yaml"), SIM_TIME]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(Path(get_package_share_directory("krazy8_bringup")) / "launch" / "real.launch.py")),
            launch_arguments={"levels": LaunchConfiguration("levels"), "rviz": LaunchConfiguration("rviz"),
                              "use_sim_time": "true", "lab": "none"}.items()),
    ]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument("levels", default_value="1,2,3"),
                              DeclareLaunchArgument("scenario", default_value="moving"),
                              DeclareLaunchArgument("rviz", default_value="true"),
                              OpaqueFunction(function=nodes)])
