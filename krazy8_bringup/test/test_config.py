from dataclasses import fields
from pathlib import Path

import yaml
from krazy8_core.params import Params

CONFIG = Path(__file__).parent.parent / "config"


def test_planner_yaml_holds_the_fields_of_params_plus_the_nodes_own():
    given = set(yaml.safe_load((CONFIG / "planner.yaml").read_text())["planner_node"]["ros__parameters"])
    assert given == {f.name for f in fields(Params)} | {"window_max_age", "home_max_offset"}


def test_planner_yaml_builds_params():
    given = yaml.safe_load((CONFIG / "planner.yaml").read_text())["planner_node"]["ros__parameters"]
    Params.from_dict({k: v for k, v in given.items() if k not in ("window_max_age", "home_max_offset")})


def test_scenarios_hold_the_same_parameters():
    keys = [
        set(yaml.safe_load(f.read_text())["scenario_node"]["ros__parameters"])
        for f in (CONFIG / "scenarios").glob("*.yaml")
    ]
    assert len(keys) == 3 and keys[0] == keys[1] == keys[2] == {
        "publish_rate",
        "window_centers",
        "window_quats",
        "start_positions",
        "goal",
    }
