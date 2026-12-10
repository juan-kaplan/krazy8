"""The goal a node's action server is running: what it waits for, since when it holds, and how it ended."""

import threading


class Job:
    """`mode` is what was asked (a SetMode mode, a Follow segment); `start` is the node time it began."""

    def __init__(self, mode, start):
        self.mode, self.start, self.since = mode, start, None
        self.handle = None  # the goal handle, for feedback
        self.drones = []  # the drones the goal is about
        self.done = threading.Event()
        self.ok, self.message = False, ""

    def finish(self, ok, message=""):
        if not self.done.is_set():
            self.ok, self.message = ok, message
            self.done.set()
