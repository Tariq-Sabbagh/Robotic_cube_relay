"""Read the board and locate cubes with the downward camera."""

from collections import Counter
import math

from arena import CAMERA_FORWARD, CAMERA_Z, CUBE_COLORS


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


class Camera:
    def __init__(self, movement):
        self.movement = movement
        self.camera = movement.device("color_camera")
        self.camera.enable(4 * movement.timestep)
        self.width = self.camera.getWidth()
        self.height = self.camera.getHeight()

    def pixel_color(self, image, column, row):
        offset = 4 * (row * self.width + column)
        blue, green, red = image[offset:offset + 3]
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

    def cube_position(self, color, point):
        """Locate a cube near the camera's sight line on the known surface."""
        image = self.camera.getImage()
        if not image:
            return None
        x, y, z, yaw = self.movement.pose()
        # Use the cube's top plane to convert pixels to ground offsets.
        meters_per_pixel = (z + CAMERA_Z - point[2] - 0.025) * (
            2 * math.tan(self.camera.getFov() / 2) / self.width
        )
        cosine, sine = math.cos(yaw), math.sin(yaw)
        count = 0
        sum_x, sum_y = 0.0, 0.0
        for row in range(self.height):
            forward = CAMERA_FORWARD - (row - (self.height - 1) / 2) * meters_per_pixel
            for column in range(self.width):
                if self.pixel_color(image, column, row) != color:
                    continue
                left = -(column - (self.width - 1) / 2) * meters_per_pixel
                world_x = x + cosine * forward - sine * left
                world_y = y + sine * forward + cosine * left
                if math.hypot(world_x - point[0], world_y - point[1]) < 0.06:
                    count += 1
                    sum_x += world_x
                    sum_y += world_y
        if count < 8:
            return None
        return sum_x / count, sum_y / count, point[2]
