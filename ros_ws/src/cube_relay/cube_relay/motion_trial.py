"""Slow test of forward, lateral, turn and stop on both surfaces."""

import math

from .robot_controller import RobotController, angle_error


class MotionTrial(RobotController):
    def __init__(self, stage="motion"):
        RobotController.__init__(self, stage)
        self.targets = []
        self.errors = []
        self.arrived_at = None
        self.deadline = 0.0

    def set_targets(self, x, y, yaw):
        # forward, then left, then a quarter turn, then back to the start
        step = 0.24 if self.getName() == "robot_1" else 0.16
        forward_x, forward_y = x + math.cos(yaw) * step, y + math.sin(yaw) * step
        left_x, left_y = forward_x - math.sin(yaw) * step, forward_y + math.cos(yaw) * step
        self.targets = [
            (forward_x, forward_y, yaw),
            (left_x, left_y, yaw),
            (left_x, left_y, yaw + math.pi / 2),
            (x, y, yaw),
        ]

    def update(self, now):
        if self.result is not None or now < 0.5:
            return

        x, y, _, yaw = self.pose()
        if not self.targets:
            self.set_targets(x, y, yaw)
            self.deadline = now + 9.0

        target = self.targets[len(self.errors)]
        if now > self.deadline:
            self.stop()
            self.result = f"FAIL dock {len(self.errors) + 1} timed out at {(x, y, yaw)} for {target}"
        elif self.arrived_at is None:
            if self.dock(target):
                self.arrived_at = now
        elif now - self.arrived_at >= 0.35:
            self.check_target(x, y, yaw, target, now)

    def check_target(self, x, y, yaw, target, now):
        distance = math.hypot(x - target[0], y - target[1])
        heading = abs(angle_error(target[2], yaw))
        if distance > 0.018 or heading > 0.045:
            self.result = f"FAIL drift after stop: {distance:.3f} m, {heading:.3f} rad"
            return

        self.errors.append((distance, heading))
        self.arrived_at = None
        self.deadline = now + 9.0
        if len(self.errors) == len(self.targets):
            max_distance = max(error[0] for error in self.errors)
            max_heading = max(error[1] for error in self.errors)
            self.result = f"PASS max error {max_distance:.3f} m, {max_heading:.3f} rad"
