"""The "true for long enough" rule the commander uses for takeoff (at the hover point) and landing (on the floor)."""


def held_since(since, ok, now):
    """When `ok` became true and has stayed true until `now` (None while it is false); `since` is the previous answer."""
    if not ok:
        return None
    return now if since is None else since


def held(since, now, duration):
    """True when a condition that became true at `since` has lasted `duration` s by `now`."""
    return since is not None and now - since >= duration
