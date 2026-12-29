"""Pick up the yellow cube and carry it to the near platform mark."""

import math

from .arena import CUBE_STATIONS, FLOOR_CUBE_Z, NEAR_DOCK, NEAR_PAD, STATION_Y
from .robot_controller import RobotController


class ArmTrial(RobotController):
    def __init__(self, stage="arm"):
        RobotController.__init__(self, stage)
        self.setup_arm()
        self.state = "dock at cube"
        self.deadline = 45.0

    def update(self, now):
        if self.result is not None or now < 0.5:
            return

        if now > self.deadline or self.arm_error:
            self.stop()
            self.result = f"FAIL {self.state}: {self.arm_error or 'timeout'}"

        elif self.state == "dock at cube":
            x = CUBE_STATIONS["yellow"]
            if self.dock((x, STATION_Y - 0.36, math.pi / 2)):
                self.start_arm((x, STATION_Y, FLOOR_CUBE_Z), True, now)
                self.state = "pick"

        elif self.state == "pick":
            self.update_arm(now)
            if self.arm_done:
                self.state = "carry"

        elif self.state == "carry":
            if not self.holding():
                self.stop()
                self.result = "FAIL lost cube while driving"
            elif self.dock(NEAR_DOCK, speed=0.12):
                self.start_arm(NEAR_PAD, False, now)
                self.state = "place"

        elif self.state == "place":
            self.update_arm(now)
            if self.arm_done:
                self.result = "PASS picked, carried, released, and cleared"
