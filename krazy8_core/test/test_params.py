import pytest
import yaml

from krazy8_core.params import Params

from conftest import CONFIG


def test_example_loads(params):
    assert params.plan_dt == 0.02 and params.room_max.shape == (3,)


def test_missing_and_unknown_keys_are_errors():
    d = yaml.safe_load((CONFIG / "example.yaml").read_text())
    with pytest.raises(ValueError, match="missing"):
        Params.from_dict({k: v for k, v in d.items() if k != "hold_time"})
    with pytest.raises(ValueError, match="unknown"):
        Params.from_dict({**d, "speling": 1})


def test_formation_side_outside_band_is_an_error():
    d = yaml.safe_load((CONFIG / "example.yaml").read_text())
    with pytest.raises(ValueError, match="formation_side"):
        Params.from_dict({**d, "formation_side": 0.5})
