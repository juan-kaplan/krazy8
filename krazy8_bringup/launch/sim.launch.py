"""The whole sim flight: Crazyswarm2's sim server, the scenario, the checker and our nodes (docs/nodes.md)."""

import atexit
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIM_WINDOW = "/krazy8/sim_window"  # the scenario's window; sim_pose_node puts it in /poses as Ventana1
SIM_TIME = {"use_sim_time": True}  # the sim steps free of wall time and publishes /clock


def load(path, node):
    """The parameters of `node` in a params file."""
    return yaml.safe_load(Path(path).read_text())[node]["ros__parameters"]


def verdict(event, context):
    """The checker has finished: shut the launch down and print its verdict as the last line of `ros2 launch`."""
    line = f"REQUIREMENTS: {'PASS' if event.returncode == 0 else 'FAIL'} (requirements_checker exit code {event.returncode})"
    atexit.register(print, "\n" + line, flush=True)  # after the nodes' shutdown messages, when ros2 launch ends
    return [LogInfo(msg=line), Shutdown(reason="the requirements checker finished")]


def nodes(context):
    config = Path(get_package_share_directory("krazy8_bringup")) / "config"
    scenario = config / "scenarios" / (LaunchConfiguration("scenario").perform(context) + ".yaml")
    common = load(config / "common.yaml", "/**")

    # crazyflies.yaml of the sim server, from the scenario's start positions (the one place they live)
    flat = load(scenario, "scenario_node")["start_positions"]
    robots = {
        name: {"enabled": True, "initial_position": flat[3 * i : 3 * i + 3], "type": "cf21"}
        for i, name in enumerate(common["drone_names"])
    }
    crazyflies = {"fileversion": 3, "robots": robots, "robot_types": {"cf21": {"connection": "crazyflie"}}}
    urdf = Path(get_package_share_directory("crazyflie_description")) / "urdf" / "crazyflie_description.urdf"
    server = [crazyflies, str(config / "sim" / "server.yaml"), {"robot_description": urdf.read_text()}]

    click = LaunchConfiguration("goal").perform(context)
    if click not in ("", "rviz"):
        raise RuntimeError(f"sim.launch.py takes goal:=rviz or no goal (the scenario's), not {click}")
    # goal:=rviz: the scenario's goal goes to a topic nobody reads, so only the click sets the goal
    scenario_goal_off = [(common["goal_topic"], "/krazy8/scenario_goal_unused")] if click else []
    checker = Node(
        package="krazy8_sim",
        executable="requirements_checker",
        output="screen",
        emulate_tty=True,
        parameters=[str(config / "common.yaml"), str(config / "checker.yaml")],
    )  # use_sim_time is in checker.yaml
    return [
        GroupAction(
            [checker, RegisterEventHandler(OnProcessExit(target_action=checker, on_exit=verdict))],
            condition=IfCondition(LaunchConfiguration("check")),
        ),  # first: it must see the homes before takeoff
        Node(
            package="crazyflie_sim",
            executable="crazyflie_server",
            name="crazyflie_server",
            output="screen",
            emulate_tty=True,
            parameters=server,
        ),
        Node(
            package="krazy8_sim",
            executable="scenario_node",
            remappings=scenario_goal_off,
            parameters=[str(config / "common.yaml"), str(scenario), SIM_TIME, {"window_topic": SIM_WINDOW}],
        ),  # the window goes through /poses and window_relay, as in the lab
        Node(
            package="krazy8_sim",
            executable="sim_pose_node",
            parameters=[str(config / "common.yaml"), str(config / "sim_pose.yaml"), SIM_TIME],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(Path(get_package_share_directory("krazy8_bringup")) / "launch" / "real.launch.py")
            ),
            launch_arguments={
                "levels": LaunchConfiguration("levels"),
                "rviz": LaunchConfiguration("rviz"),
                "use_sim_time": "true",
                "lab": "none",
                "goal": click,
            }.items(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("levels", default_value="1,2,3"),
            DeclareLaunchArgument("scenario", default_value="moving"),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument("check", default_value="true"),
            DeclareLaunchArgument("goal", default_value=""),
            OpaqueFunction(function=nodes),
        ]
    )
