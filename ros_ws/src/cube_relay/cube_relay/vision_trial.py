"""Check the board and the four visibly colored pickup cubes."""

import math

from .arena import CAMERA_FORWARD, CUBE_COLORS, CUBE_STATIONS, FLOOR_CUBE_Z, STATION_Y
from .vision import TileReader, Vision, jobs_from_tiles


class VisionTrial:
    def __init__(self, devices):
        self.devices = devices
        self.vision = Vision(devices)
        self.reader = TileReader(devices, self.vision)
        self.cubes = []
        self.settled = None
        self.result = None

    def step(self, now):
        if self.result or now < 0.5:
            return
        if now > 80.0 or self.reader.error:
            self.devices.stop()
            self.result = f"FAIL {self.reader.error or 'cube camera check timed out'}"
        elif len(self.reader.colors) < 8:
            self.reader.step(now)
        elif len(self.cubes) < 4:
            color = CUBE_COLORS[len(self.cubes)]
            x = CUBE_STATIONS[color]
            if self.settled is None:
                if self.devices.dock((x, STATION_Y - CAMERA_FORWARD, math.pi / 2)):
                    self.settled = now
            elif now - self.settled >= 0.2:
                point = self.vision.cube_position(color, (x, STATION_Y, FLOOR_CUBE_Z))
                if point is None:
                    self.result = f"FAIL camera could not find {color} at its station"
                else:
                    self.cubes.append(color)
                    self.settled = None
        else:
            try:
                jobs = jobs_from_tiles(self.reader.colors)
            except ValueError as error:
                self.result = f"FAIL {error}"
            else:
                pairs = ", ".join(f"{cube}->{zone}" for cube, zone in jobs)
                self.result = f"PASS {pairs}. Four cube colors confirmed"
