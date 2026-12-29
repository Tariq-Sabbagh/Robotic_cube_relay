"""Check the board and the four visibly colored pickup cubes."""

import math

from .arena import CAMERA_FORWARD, CUBE_COLORS, CUBE_STATIONS, FLOOR_CUBE_Z, STATION_Y
from .robot_controller import RobotController, jobs_from_tiles


class VisionTrial(RobotController):
    def __init__(self, stage="vision"):
        RobotController.__init__(self, stage)
        self.setup_camera()
        self.cubes = []
        self.arrived_at = None

    def update(self, now):
        if self.result or now < 0.5:
            return

        if now > 80.0 or self.tile_error:
            self.stop()
            self.result = f"FAIL {self.tile_error or 'cube camera check timed out'}"
        elif len(self.tile_colors) < 8:
            self.read_tiles(now)
        elif len(self.cubes) < 4:
            self.check_cube(now)
        else:
            self.check_jobs()

    def check_cube(self, now):
        color = CUBE_COLORS[len(self.cubes)]
        x = CUBE_STATIONS[color]
        if self.arrived_at is None:
            if self.dock((x, STATION_Y - CAMERA_FORWARD, math.pi / 2)):
                self.arrived_at = now
        elif now - self.arrived_at >= 0.2:
            if self.look_for_cube(color, (x, STATION_Y, FLOOR_CUBE_Z)) is None:
                self.result = f"FAIL camera could not find {color} at its station"
            else:
                self.cubes.append(color)
                self.arrived_at = None

    def check_jobs(self):
        try:
            jobs = jobs_from_tiles(self.tile_colors)
        except ValueError as error:
            self.result = f"FAIL {error}"
        else:
            pairs = ", ".join(f"{cube}->{zone}" for cube, zone in jobs)
            self.result = f"PASS {pairs}. Four cube colors confirmed"
