"""Opt-in local simulator telemetry; timestamps are the PC ROS clock."""
import json
import time


class SessionLog:
    def __init__(self, path, model, **info):
        self.file = open(path, "x", encoding="utf-8")
        self.last = 0.
        self.write(model=model, **info)

    def write(self, **row):
        self.file.write(json.dumps(row, separators=(",", ":")) + "\n")
        now = time.monotonic()
        if now - self.last > .5:
            self.file.flush()
            self.last = now

    def close(self):
        self.file.close()
