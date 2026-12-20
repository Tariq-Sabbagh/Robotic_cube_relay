"""Pick up the yellow cube and carry it to the near platform mark."""

import math

from .arena import CUBE_STATIONS, FLOOR_CUBE_Z, NEAR_DOCK, NEAR_PAD, STATION_Y
from .arm import Arm


class ArmTrial:
    def __init__(self, devices):
        self.devices = devices
        self.arm = Arm(devices)
        self.state = "dock at cube"
        self.deadline = 45.0
        self.result = None

    def step(self, now):
        if self.result is not None or now < 0.5:
            return
        if now > self.deadline or self.arm.error:
            self.devices.stop()
            self.result = f"FAIL {self.state}: {self.arm.error or 'timeout'}"
        elif self.state == "dock at cube":
            x = CUBE_STATIONS["yellow"]
            if self.devices.dock((x, STATION_Y - 0.36, math.pi / 2)):
                self.arm.start((x, STATION_Y, FLOOR_CUBE_Z), True, now)
                self.state = "pick"
        elif self.state == "pick":
            self.arm.step(now)
            if self.arm.done:
                self.state = "carry"
        elif self.state == "carry":
            if not self.arm.holding():
                self.devices.stop()
                self.result = "FAIL lost cube while driving"
            elif self.devices.dock(NEAR_DOCK, speed=0.12):
                self.arm.start(NEAR_PAD, False, now)
                self.state = "place"
        elif self.state == "place":
            self.arm.step(now)
            if self.arm.done:
                self.result = "PASS picked, carried, released, and cleared"
