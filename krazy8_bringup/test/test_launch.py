"""real.launch.py and sim.launch.py start the same krazy8 nodes with the same parameters, and the lab overlay reaches
the safety node and the world view. Node is replaced by a recorder, so nothing starts."""

import importlib.util
from pathlib import Path

import launch.event_handlers as event_handlers
import launch_ros.actions
import pytest
import yaml
from launch import Action, LaunchContext
import ament_index_python.packages as ament_packages
from launch.utilities import perform_substitutions
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction

BRINGUP = Path(__file__).parent.parent
LAUNCH = BRINGUP / "launch"
OURS = (
    "krazy8_control",
    "krazy8_bringup",
)  # everything the sim adds is krazy8_sim or crazyflie_sim; RViz is not compared


class FakeNode(Action):
    started = []

    def __init__(self, *, package, executable, parameters=(), **kwargs):
        super().__init__()
        self.package, self.executable, self.parameters = package, executable, list(parameters)
        self.kwargs = kwargs


@pytest.fixture
def launch(monkeypatch):
    real_share = ament_packages.get_package_share_directory
    monkeypatch.setattr(launch_ros.actions, "Node", FakeNode)
    monkeypatch.setattr(event_handlers, "OnProcessExit", lambda **kwargs: None)  # its target must be a real process
    monkeypatch.setattr(
        ament_packages,
        "get_package_share_directory",
        lambda name: str(BRINGUP) if name == "krazy8_bringup" else real_share(name),
    )

    def run(file, **arguments):
        """The nodes of ours that `file` starts: {executable: merged parameters}."""
        FakeNode.started = []
        spec = importlib.util.spec_from_file_location(file.replace(".", "_"), LAUNCH / file)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        context = LaunchContext()
        context.launch_configurations.update(arguments)
        expand(module.generate_launch_description().entities, context)
        return {n.executable: merged(n.parameters) for n in FakeNode.started if n.package in OURS}

    return run


def expand(entities, context):
    """Walk a launch description as the launch service would, but only record the nodes."""
    for entity in entities:
        if isinstance(entity, DeclareLaunchArgument):
            context.launch_configurations.setdefault(entity.name, perform_substitutions(context, entity.default_value))
        elif isinstance(entity, FakeNode):
            FakeNode.started.append(entity)
        elif isinstance(entity, IncludeLaunchDescription):
            sub = LaunchContext()
            text = lambda x: (
                x
                if isinstance(x, str)
                else x.perform(context)
                if hasattr(x, "perform")
                else perform_substitutions(context, x)
            )  # noqa: E731
            sub.launch_configurations.update({text(k): text(v) for k, v in entity.launch_arguments})
            expand(entity.launch_description_source.get_launch_description(context).entities, sub)
        elif isinstance(entity, GroupAction):
            if entity.condition is None or entity.condition.evaluate(context):
                expand(entity.get_sub_entities(), context)
        elif isinstance(entity, OpaqueFunction):
            expand(entity.execute(context) or [], context)


def merged(parameters):
    out = {}
    for p in parameters:
        data = yaml.safe_load(Path(p).read_text()) if isinstance(p, str) else {"x": {"ros__parameters": p}}
        for section in data.values():
            out.update(section["ros__parameters"])
    return out


def test_sim_runs_the_lab_nodes_with_the_same_parameters(launch):
    sim = launch("sim.launch.py", levels="1,2", scenario="cross", rviz="false")
    real = launch("real.launch.py", levels="1,2", lab="none", rviz="false", use_sim_time="true", drones="", goal="")
    assert set(real) == {
        "planner_node",
        "follower_node",
        "commander_node",
        "mission_node",
        "safety_node",
        "world_view_node",
        "window_relay",
    }
    assert sim == real
    assert (
        real["window_relay"]["window_topic"] == "/krazy8/window" and real["window_relay"]["window_body"] == "Ventana1"
    )
    assert (
        real["planner_node"]["window_topic"] == real["window_relay"]["window_topic"]
    )  # the consumers read the relay's topic


def test_the_lab_example_reads_the_window_from_our_relay(launch):
    real = launch(
        "real.launch.py", levels="1", rviz="false", lab=str(BRINGUP / "config" / "lab.example"), drones="", goal=""
    )
    assert real["window_relay"]["window_topic"] == real["safety_node"]["window_topic"] == "/krazy8/window"
    assert real["window_relay"]["poses_topic"] == "/poses"


def test_relay_false_starts_no_relay(launch):
    real = launch("real.launch.py", levels="1", rviz="false", lab="none", drones="", goal="", relay="false")
    assert "window_relay" not in real


def test_real_is_on_wall_time_by_default(launch):
    real = launch("real.launch.py", levels="1", rviz="false", lab="none", drones="", goal="")
    assert all(p["use_sim_time"] is False for p in real.values())


def test_lab_overlay_reaches_safety_and_world_view(launch):
    lab = yaml.safe_load((BRINGUP / "config" / "lab.example" / "planner.yaml").read_text())["planner_node"][
        "ros__parameters"
    ]
    assert lab["window_radius"] == 0.2286
    real = launch(
        "real.launch.py", levels="1", rviz="false", lab=str(BRINGUP / "config" / "lab.example"), drones="", goal=""
    )
    for node in ("planner_node", "safety_node", "world_view_node"):
        assert real[node]["window_radius"] == 0.2286 and real[node]["window_normal_axis"] == "x"
    assert real["mission_node"]["next_level_wait"] == 0.0
    assert real["commander_node"]["takeoff_height"] == real["planner_node"]["takeoff_height"]


def test_drones_and_goal_arguments(launch):
    real = launch("real.launch.py", levels="1,2", rviz="false", lab="none", drones="cf2,cf5", goal="1.0,2.0,0.5")
    assert all(p["drone_names"] == ["cf2", "cf5"] for p in real.values())
    assert real["goal_node"]["goal"] == [1.0, 2.0, 0.5] and real["goal_node"]["goal_topic"] == "/goal/pose"
    with pytest.raises(RuntimeError, match="need 3 drones"):
        launch("real.launch.py", levels="1,3", rviz="false", lab="none", drones="cf2,cf5", goal="")


def test_no_goal_node_without_a_goal(launch):
    real = launch("real.launch.py", levels="1", rviz="false", lab="none", drones="", goal="")
    assert "goal_node" not in real


def test_lab_example_has_no_network_details():
    text = "\n".join(p.read_text() for p in (BRINGUP / "config" / "lab.example").glob("*.yaml"))
    assert "radio://" not in text and "ROS_DOMAIN_ID" not in text


def checker_started(launch, **arguments):
    launch("sim.launch.py", levels="1", scenario="cross", rviz="false", **arguments)
    return [n for n in FakeNode.started if n.executable == "requirements_checker"]


def test_sim_starts_the_checker_by_default(launch):
    (checker,) = checker_started(launch)
    assert merged(checker.parameters)["use_sim_time"] is True and merged(checker.parameters)["formation_min"] == 0.25


def test_sim_check_false_starts_no_checker(launch):
    assert checker_started(launch, check="false") == []


def test_goal_rviz_starts_the_click_node_and_the_mission_waits(launch):
    real = launch("real.launch.py", levels="1,2", rviz="true", lab="none", use_sim_time="true", drones="", goal="rviz")
    assert "goal_node" not in real and real["mission_node"]["wait_for_goal"] is True
    assert real["goal_click_node"]["goal_height"] == 1.0 and real["goal_click_node"]["goal_topic"] == "/goal/pose"
    assert real["world_view_node"]["room_margin"] == real["planner_node"]["room_margin"]
    with pytest.raises(RuntimeError, match="needs rviz:=true"):
        launch("real.launch.py", levels="1", rviz="false", lab="none", drones="", goal="rviz")
    sim = launch("sim.launch.py", levels="1,2", scenario="cross", rviz="true", goal="rviz")
    assert sim == real  # the sim runs the same nodes; its scenario's goal goes nowhere (a remapping)


def test_arm_from_the_config_or_the_argument(launch):
    lab = str(BRINGUP / "config" / "lab.example")
    base = dict(levels="1", rviz="false", drones="", goal="")
    assert launch("real.launch.py", lab="none", **base)["commander_node"]["arm"] is False
    assert launch("real.launch.py", lab=lab, **base)["commander_node"]["arm"] is True  # a lab copy arms by default
    assert launch("real.launch.py", lab=lab, arm="false", **base)["commander_node"]["arm"] is False
    assert launch("real.launch.py", lab="none", arm="true", **base)["commander_node"]["arm"] is True
    assert launch("sim.launch.py", levels="1", scenario="cross", rviz="false")["commander_node"]["arm"] is False
    # launch_ros writes the dict values under /** unless the node's name and namespace are both given, and a /** value
    # loses to commander.yaml's own commander_node section: arm:= would do nothing (seen in the sim, B14)
    (commander,) = [n for n in FakeNode.started if n.executable == "commander_node"]
    assert commander.kwargs["name"] == "commander_node" and commander.kwargs["namespace"] == "/"
    with pytest.raises(RuntimeError, match="arm:=true|false"):
        launch("real.launch.py", lab="none", arm="yes", **base)
