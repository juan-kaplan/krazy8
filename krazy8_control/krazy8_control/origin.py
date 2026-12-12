"""ORIGEN of each drone, taken from its own pose on the floor (the lab has no origin topic; a parked drone's pose is
steady to 0.1 mm). Two points per drone: `home`, the first steady pose of the launch (every return and landing go
there), and `start`, the latest steady pose on the floor (the pad a drone takes off from; a landing a few cm off
moves it). No ROS here."""

import numpy as np


class OriginFilter:
    """Feed it (time, position); whenever the last `window` s of poses were all within `max_motion` of each other (every
    axis) and at most `max_height` above the floor, `start` is their mean; the first such mean is also `home` and
    never changes. A moving drone, a missing pose (a gap longer than `max_gap`, 0.25 s, restarts the window) or a
    drone in the air never give one, so `start` keeps its last value while the drone flies: it is the pad it left."""

    def __init__(self, window, max_motion, max_height, max_gap=0.25):
        self.window, self.max_motion, self.max_height, self.max_gap = window, max_motion, max_height, max_gap
        self.samples, self.start, self.home = [], None, None

    def add(self, t, position):
        if self.samples and t - self.samples[-1][0] > self.max_gap:
            self.samples = []
        self.samples.append((t, np.asarray(position, float)))
        while len(self.samples) > 1 and self.samples[1][0] <= t - self.window:
            self.samples.pop(0)  # keep the oldest sample that is still at or past the start of the window
        if t - self.samples[0][0] < self.window:
            return
        points = np.array([p for _, p in self.samples])
        if (points.max(axis=0) - points.min(axis=0)).max() <= self.max_motion and points[:, 2].max() <= self.max_height:
            self.start = points.mean(axis=0)
            if self.home is None:
                self.home = self.start


class Origins:
    """One OriginFilter per drone; `get(name)` is the start and `home(name)` the home, or None."""

    def __init__(self, names, window, max_motion, max_height):
        self.filters = {n: OriginFilter(window, max_motion, max_height) for n in names}

    def add(self, name, t, position):
        self.filters[name].add(t, position)

    def get(self, name):
        return self.filters[name].start

    def home(self, name):
        return self.filters[name].home
