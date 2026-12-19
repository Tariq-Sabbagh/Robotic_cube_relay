"""Low-speed test of forward, lateral, turn and stop on both surfaces."""

import math

from .devices import angle_error


class MotionTrial:
    def __init__(self, devices):
        self.devices = devices
        self.targets = []
        self.errors = []
        self.arrival = None
        self.deadline = 0.0
        self.result = None

    def step(self, now):
        if self.result is not None or now < 0.5:
            return
        x, y, _, yaw = self.devices.pose()
        if not self.targets:
            step = 0.24 if self.devices.robot.getName() == "robot_1" else 0.16
            forward = (math.cos(yaw) * step, math.sin(yaw) * step)
            left = (-math.sin(yaw) * step, math.cos(yaw) * step)
            self.targets = [
                (x + forward[0], y + forward[1], yaw),
                (x + forward[0] + left[0], y + forward[1] + left[1], yaw),
                (x + forward[0] + left[0], y + forward[1] + left[1], yaw + math.pi / 2),
                (x, y, yaw),
            ]
            self.deadline = now + 9.0

        target = self.targets[len(self.errors)]
        if now > self.deadline:
            self.devices.stop()
            self.result = f"FAIL dock {len(self.errors) + 1} timed out at {(x, y, yaw)} for {target}"
            return
        if self.arrival is None:
            if self.devices.dock(target):
                self.arrival = now
            return
        if now - self.arrival < 0.35:
            return
        distance = math.hypot(x - target[0], y - target[1])
        heading = abs(angle_error(target[2], yaw))
        if distance > 0.018 or heading > 0.045:
            self.result = f"FAIL drift after stop: {distance:.3f} m, {heading:.3f} rad"
            return
        self.errors.append((distance, heading))
        self.arrival = None
        self.deadline = now + 9.0
        if len(self.errors) == len(self.targets):
            self.result = (
                f"PASS max error {max(e[0] for e in self.errors):.3f} m, "
                f"{max(e[1] for e in self.errors):.3f} rad"
            )
