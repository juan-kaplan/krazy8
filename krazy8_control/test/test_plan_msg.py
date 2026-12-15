import numpy as np
from krazy8_control.plan_msg import msg_to_plan, plan_to_msg
from krazy8_core.plan import Plan


def test_round_trip():
    rng = np.random.default_rng(0)
    plan = Plan(
        np.arange(4) * 0.02,
        rng.normal(size=(2, 4, 3)),
        rng.normal(size=(2, 4, 3)),
        rng.normal(size=(2, 4, 3)),
        np.array(["assemble", "formation", "formation", "hold"], dtype=object),
    )
    msg = plan_to_msg(plan, 7, ["a", "b"])
    back = msg_to_plan(msg)
    assert msg.plan_id == 7 and list(msg.drone_names) == ["a", "b"]
    for field in ("t", "pos", "vel", "acc"):
        np.testing.assert_allclose(getattr(back, field), getattr(plan, field), atol=1e-12)
    assert list(back.label) == list(plan.label)
