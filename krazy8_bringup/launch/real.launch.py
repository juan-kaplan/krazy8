"""Our nodes only, for the lab and for the sim (docs/nodes.md lists the arguments)."""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PLANNER_VALUES_IN_WORLD_VIEW = [
    "room_min",
    "room_max",
    "wall_thickness",
    "window_radius",
    "drone_radius",
    "window_normal_axis",
    "min_normal_horizontal",
]  # the safety node takes the same ones
PLANNER_VALUES_FOR_GOALS = [
    "room_margin",
    "formation_side",
    "formation_yaw",
]  # the world view draws where a goal may go
COMMANDER_VALUES_IN_SAFETY = [
    "land_height",
    "land_duration",
    "remain_valid_millisecs",
    "notify_wait",
]  # its backup lands like the commander


def section(path, node):
    """The parameters of `node` in a params file; {} if the file or the section is not there."""
    path = Path(path)
    data = (yaml.safe_load(path.read_text()) or {}) if path.is_file() else {}
    return ((data.get(node) or {}).get("ros__parameters")) or {}


def nodes(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    config = Path(get_package_share_directory("krazy8_bringup")) / "config"
    lab = {"": config / "lab.example", "none": Path("/nonexistent")}.get(arg("lab")) or Path(arg("lab")).expanduser()
    if arg("lab") != "none" and not lab.is_dir():
        raise RuntimeError(f"lab config folder {lab} does not exist")  # "none": no overlay, section() finds no file
    sim_time = {"use_sim_time": arg("use_sim_time").lower() == "true"}
    levels = [int(x) for x in arg("levels").split(",")]
    merged = lambda file, node: {**section(config / file, node), **section(lab / file, node)}  # noqa: E731
    drone_names = [d for d in arg("drones").split(",") if d] or merged("common.yaml", "/**")["drone_names"]
    if max(levels) > len(drone_names):
        raise RuntimeError(f"levels {levels} need {max(levels)} drones, drones is {drone_names}")
    planner, commander = merged("planner.yaml", "planner_node"), merged("commander.yaml", "commander_node")
    if arg("arm") not in ("", "true", "false"):
        raise RuntimeError(f"arm:=true|false, not {arg('arm')}")
    arm = {"arm": arg("arm") == "true"} if arg("arm") else {}  # empty: the config's

    def own(*files):  # each config file, then the lab's of the same name if there is one
        return [str(p) for f in files for p in (config / f, lab / f) if p.parent == config or p.is_file()]

    shared = own("common.yaml") + [{"drone_names": drone_names}, sim_time]
    node_params = lambda file, *extra: own("common.yaml", file) + [{"drone_names": drone_names}, sim_time, *extra]  # noqa: E731

    click = arg("goal") == "rviz"  # the goal comes from a click in RViz, and the click starts the level
    if click and arg("rviz").lower() != "true":
        raise RuntimeError("goal:=rviz needs rviz:=true: the goal is clicked in RViz")
    goal = (
        None
        if click
        else ([float(x) for x in arg("goal").split(",") if x] or section(lab / "goal.yaml", "goal_node").get("goal"))
    )
    source = "from a click in RViz (2D Goal Pose)" if click else goal or "from the scenario or a topic (no goal_node)"
    actions = [
        LogInfo(
            msg=f"krazy8: drones {drone_names}, levels {levels}, lab config {lab if lab.is_dir() else 'none'}, "
            f"goal {source}, arm {arm.get('arm', commander.get('arm', False))}"
        )
    ]
    if click:
        actions.append(
            Node(
                package="krazy8_bringup",
                executable="goal_click_node",
                output="screen",
                parameters=node_params("goal_click.yaml"),
            )
        )
    elif goal:
        actions.append(
            Node(
                package="krazy8_bringup",
                executable="goal_node",
                output="screen",
                parameters=shared + [{**section(lab / "goal.yaml", "goal_node"), "goal": goal}],
            )
        )
    relay = (
        [
            Node(
                package="krazy8_bringup",
                executable="window_relay",
                output="screen",
                parameters=node_params("window_relay.yaml"),
            )
        ]
        if arg("relay") != "false"
        else []
    )
    return (
        actions
        + relay
        + [
            Node(
                package="krazy8_control",
                executable="planner_node",
                output="screen",
                parameters=node_params("planner.yaml"),
            ),
            Node(
                package="krazy8_control",
                executable="follower_node",
                output="screen",
                parameters=node_params("follower.yaml"),
            ),
            Node(
                package="krazy8_control",
                executable="commander_node",
                output="screen",
                name="commander_node",
                namespace="/",
                # a full name makes launch_ros write the dict values under commander_node, not /**: so they beat
                # commander.yaml's own section (a /** value never does), and arm:= overrides the config
                parameters=node_params("commander.yaml", {"takeoff_height": planner["takeoff_height"]}, arm),
            ),
            Node(
                package="krazy8_control",
                executable="mission_node",
                output="screen",
                parameters=node_params("mission.yaml", {"levels": levels, "wait_for_goal": click}),
            ),
            Node(
                package="krazy8_control",
                executable="safety_node",
                output="screen",
                parameters=node_params(
                    "safety.yaml",
                    {k: planner[k] for k in PLANNER_VALUES_IN_WORLD_VIEW},
                    {k: commander[k] for k in COMMANDER_VALUES_IN_SAFETY},
                ),
            ),
            Node(
                package="krazy8_control",
                executable="world_view_node",
                output="screen",
                parameters=node_params(
                    "world_view.yaml", {k: planner[k] for k in PLANNER_VALUES_IN_WORLD_VIEW + PLANNER_VALUES_FOR_GOALS}
                ),
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", str(config / "rviz" / "krazy8.rviz")],
                parameters=[sim_time],
                condition=IfCondition(LaunchConfiguration("rviz")),
            ),
        ]
    )


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("levels", default_value="1,2,3"),
            DeclareLaunchArgument("drones", default_value=""),
            DeclareLaunchArgument("lab", default_value=""),
            DeclareLaunchArgument("goal", default_value=""),
            DeclareLaunchArgument("arm", default_value=""),
            DeclareLaunchArgument("relay", default_value="true"),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            OpaqueFunction(function=nodes),
        ]
    )
