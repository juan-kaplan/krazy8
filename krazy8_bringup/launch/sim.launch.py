"""The whole sim flight: Crazyswarm2's sim server, the scenario, the planner, the mocap pose publisher, the follower, the
commander, the mission, the safety node and the world view, and RViz. Every drone of common.yaml exists; the mission
flies the levels in a row, level N with the first N drones.
Arguments: levels:=1,2,3 (the levels to fly, in order; a single one such as 2 flies just that), scenario:=moving|cross|
same_side (moving: the window moves between levels), rviz:=true|false."""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIM_TIME = {"use_sim_time": True}  # the sim steps free of wall time and publishes /clock
PLANNER_VALUES_IN_WORLD_VIEW = ["room_min", "room_max", "wall_thickness", "window_radius", "drone_radius",
                                "window_normal_axis", "min_normal_horizontal"]  # the safety node takes the same ones
COMMANDER_VALUES_IN_SAFETY = ["land_height", "land_duration", "remain_valid_millisecs", "notify_wait"]  # its backup lands like the commander


def load(path, node):
    """The parameters of `node` in a params file."""
    return yaml.safe_load(Path(path).read_text())[node]["ros__parameters"]


def nodes(context):
    config = Path(get_package_share_directory("krazy8_bringup")) / "config"
    levels = [int(x) for x in LaunchConfiguration("levels").perform(context).split(",")]
    scenario = config / "scenarios" / (LaunchConfiguration("scenario").perform(context) + ".yaml")
    common = load(config / "common.yaml", "/**")
    planner = load(config / "planner.yaml", "planner_node")
    commander = load(config / "commander.yaml", "commander_node")
    own = lambda name: [str(config / "common.yaml"), str(config / name), SIM_TIME]  # noqa: E731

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
        Node(package="krazy8_sim", executable="sim_pose_node", parameters=own("sim_pose.yaml")),
        Node(package="krazy8_control", executable="planner_node",
             parameters=[str(config / "common.yaml"), str(config / "planner.yaml"), SIM_TIME]),
        Node(package="krazy8_control", executable="follower_node", output="screen", parameters=own("follower.yaml")),
        Node(package="krazy8_control", executable="commander_node", output="screen",
             parameters=own("commander.yaml") + [{"takeoff_height": planner["takeoff_height"]}]),
        Node(package="krazy8_control", executable="mission_node", output="screen",
             parameters=own("mission.yaml") + [{"levels": levels}]),
        Node(package="krazy8_control", executable="safety_node", output="screen",
             parameters=own("safety.yaml") + [{k: planner[k] for k in PLANNER_VALUES_IN_WORLD_VIEW},
                                              {k: commander[k] for k in COMMANDER_VALUES_IN_SAFETY}]),
        Node(package="krazy8_control", executable="world_view_node",
             parameters=own("world_view.yaml") + [{k: planner[k] for k in PLANNER_VALUES_IN_WORLD_VIEW}]),
        Node(package="rviz2", executable="rviz2", arguments=["-d", str(config / "rviz" / "krazy8.rviz")],
             parameters=[SIM_TIME], condition=IfCondition(LaunchConfiguration("rviz"))),
    ]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument("levels", default_value="1,2,3"),
                              DeclareLaunchArgument("scenario", default_value="moving"),
                              DeclareLaunchArgument("rviz", default_value="true"),
                              OpaqueFunction(function=nodes)])
