"""Simple RGB sampling for the four matte colors in the relay arena."""

import math
from collections import Counter

from .arena import CAMERA_FORWARD, CAMERA_Z, CUBE_COLORS, TILE_X, TILE_Y


def color_of(red, green, blue):
    brightest = max(red, green, blue)
    if brightest < 30 or (brightest - min(red, green, blue)) < 0.28 * brightest:
        return None
    if blue > 1.17 * max(red, green):
        return "blue"
    if green > 1.15 * max(red, blue):
        return "green"
    if red > 1.45 * green and red > 1.25 * blue:
        return "red"
    if green > 1.4 * blue and red >= 0.92 * green:
        return "yellow"
    return None


def jobs_from_tiles(colors):
    if len(colors) != 8 or set(colors[:4]) != set(CUBE_COLORS):
        raise ValueError(f"expected each pickup color once, got {colors}")
    if any(color not in CUBE_COLORS for color in colors[4:]):
        raise ValueError(f"unrecognized destination in {colors}")
    return list(zip(colors[:4], colors[4:]))


class Vision:
    def __init__(self, devices):
        self.devices = devices
        self.camera = devices.device("color_camera")
        self.camera.enable(4 * devices.timestep)
        self.width = self.camera.getWidth()
        self.height = self.camera.getHeight()

    def pixels(self, image, include_handle=False):
        for row in range(self.height):
            for column in range(self.width):
                yield column, row, self.pixel_color(image, column, row, include_handle)

    def pixel_color(self, image, column, row, include_handle=False):
        offset = 4 * (row * self.width + column)
        blue, green, red = image[offset:offset + 3]
        if include_handle and min(red, blue) > max(32, 1.45 * green) and 0.65 * red < blue < 1.5 * red:
            return "handle"
        return color_of(red, green, blue)

    def tile_color(self):
        image = self.camera.getImage()
        if not image:
            return None
        colors = Counter(
            self.pixel_color(image, column, row)
            for row in range(self.height // 2 - 3, self.height // 2 + 4)
            for column in range(self.width // 2 - 3, self.width // 2 + 4)
        )
        color, count = colors.most_common(1)[0]
        return color if count >= 35 else None

    def cube_position(self, color, point, radius=0.06, top_height=0.025):
        """Locate a cube or colored handle using its expected top height."""
        image = self.camera.getImage()
        if not image:
            return None
        x, y, z, yaw = self.devices.pose()
        # Use the cube's top plane to convert pixels to ground offsets.
        meters_per_pixel = (z + CAMERA_Z - point[2] - top_height) * (
            2 * math.tan(self.camera.getFov() / 2) / self.width
        )
        samples = []
        for column, row, observed in self.pixels(image, include_handle=color == "handle"):
            if observed != color:
                continue
            forward = CAMERA_FORWARD - (row - (self.height - 1) / 2) * meters_per_pixel
            left = -(column - (self.width - 1) / 2) * meters_per_pixel
            world_x = x + math.cos(yaw) * forward - math.sin(yaw) * left
            world_y = y + math.sin(yaw) * forward + math.cos(yaw) * left
            if math.hypot(world_x - point[0], world_y - point[1]) < radius:
                samples.append((world_x, world_y))
        if len(samples) < 8:
            return None
        return (
            sum(sample[0] for sample in samples) / len(samples),
            sum(sample[1] for sample in samples) / len(samples),
            point[2],
        )


class TileReader:
    def __init__(self, devices, vision):
        self.devices = devices
        self.vision = vision
        self.colors = []
        self.settled = None
        self.deadline = 0.0
        self.error = None

    def step(self, now):
        if self.error or len(self.colors) == 8:
            return
        if self.deadline == 0.0:
            self.deadline = now + 28.0
        index = len(self.colors)
        if now > self.deadline:
            self.devices.stop()
            self.error = f"could not read tile {index + 1}"
        elif self.settled is None:
            if self.devices.dock((TILE_X[index], TILE_Y + CAMERA_FORWARD, -math.pi / 2)):
                self.settled = now
        elif now - self.settled >= 0.16:
            color = self.vision.tile_color()
            if color is not None:
                self.colors.append(color)
                self.settled = None
                self.deadline = now + 12.0
