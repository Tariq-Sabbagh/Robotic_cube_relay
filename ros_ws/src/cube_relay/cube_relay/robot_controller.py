"""RobotController for the single-arm Webots R2025a youBot."""

from collections import Counter
import json
import math

from controller import Robot, Camera, GPS, InertialUnit, Motor, PositionSensor
import rclpy
from std_msgs.msg import String

from .arena import CAMERA_FORWARD, CAMERA_Z, CUBE_COLORS, TILE_X, TILE_Y


# wheels
WHEEL_RADIUS = 0.05
WHEEL_OFFSET = 0.228 + 0.158

# dock() gains and limits
Kp_MOVE = 3.0
Kp_TURN = 2.4
MAX_TURN = 0.65

# arm links, the last length reaches the finger pads
ARM_ORIGIN_X = 0.156
SHOULDER_OFFSET = 0.033
SHOULDER_HEIGHT = 0.147
UPPER_LINK = 0.155
LOWER_LINK = 0.135
WRIST_TO_GRIP = 0.202
GRIP_ABOVE_CENTER = 0.010

# gripper
OPEN = 0.0245
CLOSED = 0.001

ARM_SPEED = 1.15
HOME = (0.0, 0.0, 0.0, 0.0, 0.0)
PLATE_SLOTS = ((-0.068, 0.054, 0.0735), (-0.068, -0.054, 0.0735))


class RobotController(Robot):
    def __init__(self, stage="devices"):
        if Robot.created:
            # ros2 launch: the Webots ROS driver already opened this robot
            self.devices = Robot.created.devices
        else:
            Robot.__init__(self)

        if self.getName() not in ("robot_1", "robot_2"):
            raise SystemExit("Name the two youBots robot_1 and robot_2 in the Webots Scene Tree.")

        # time step setup
        self.timestep = int(self.getBasicTimeStep())

        # wheel sensors
        self.front_right_sensor: PositionSensor = self.getDevice("wheel1sensor")
        self.front_right_sensor.enable(self.timestep)

        self.front_left_sensor: PositionSensor = self.getDevice("wheel2sensor")
        self.front_left_sensor.enable(self.timestep)

        self.back_right_sensor: PositionSensor = self.getDevice("wheel3sensor")
        self.back_right_sensor.enable(self.timestep)

        self.back_left_sensor: PositionSensor = self.getDevice("wheel4sensor")
        self.back_left_sensor.enable(self.timestep)

        # arm sensors
        self.arm_sensors: list[PositionSensor] = [self.getDevice(f"arm{i}sensor") for i in range(1, 6)]
        for sensor in self.arm_sensors:
            sensor.enable(self.timestep)

        # finger sensors
        self.left_finger_sensor: PositionSensor = self.getDevice("finger::leftsensor")
        self.left_finger_sensor.enable(self.timestep)

        self.right_finger_sensor: PositionSensor = self.getDevice("finger::rightsensor")
        self.right_finger_sensor.enable(self.timestep)

        # position and heading sensors
        self.gps: GPS = self.getDevice("base_gps")
        self.gps.enable(self.timestep)

        self.imu: InertialUnit = self.getDevice("base_imu")
        self.imu.enable(self.timestep)

        # wheel motors setup
        self.front_right_motor: Motor = self.getDevice("wheel1")
        self.front_right_motor.setPosition(float("inf"))

        self.front_left_motor: Motor = self.getDevice("wheel2")
        self.front_left_motor.setPosition(float("inf"))

        self.back_right_motor: Motor = self.getDevice("wheel3")
        self.back_right_motor.setPosition(float("inf"))

        self.back_left_motor: Motor = self.getDevice("wheel4")
        self.back_left_motor.setPosition(float("inf"))

        # arm motors
        self.arm_motors: list[Motor] = [self.getDevice(f"arm{i}") for i in range(1, 6)]
        self.left_finger: Motor = self.getDevice("finger::left")
        self.right_finger: Motor = self.getDevice("finger::right")

        # precautious measure
        self.stop()

        # ROS setup
        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node(f"{self.getName()}_relay")
        self.log = self.node.get_logger()
        self.report_publisher = self.node.create_publisher(String, f"/cube_relay/{self.getName()}/devices", 1)

        self.stage = stage
        self.result = None
        self.result_printed = False
        self.devices_printed = False
        self.next_report = 0.0

    def setup_arm(self):
        for motor in self.arm_motors:
            motor.setVelocity(ARM_SPEED)

        self.left_finger.setVelocity(0.04)
        self.left_finger.setAvailableForce(35)
        self.right_finger.setAvailableForce(35)
        self.left_finger.setPosition(OPEN)

        self.carry_pose = downward_pose(0.35, 0.0, 0.095, 0.0)
        self.grasp_commanded = False
        self.plate_move = False
        self.arm_moves = []
        self.arm_index = 0
        self.arm_started = 0.0
        self.arm_deadline = 0.0
        self.arm_done = False
        self.arm_error = None

    def setup_camera(self):
        self.camera: Camera = self.getDevice("color_camera")
        self.camera.enable(4 * self.timestep)
        self.width = self.camera.getWidth()
        self.height = self.camera.getHeight()

        self.tile_colors = []
        self.tile_settled = None
        self.tile_deadline = 0.0
        self.tile_error = None

    def getDevice(self, name):
        device = Robot.getDevice(self, name)
        if device is None:
            raise RuntimeError(f"{self.getName()} is missing {name}")
        return device

    # ---------------- main loop ----------------

    def run(self):
        # used when Webots starts the controller, ros2 launch calls control_step() instead
        try:
            while self.step(self.timestep) != -1:
                self.control_step()
        finally:
            self.close()
            rclpy.try_shutdown()

    def control_step(self):
        if not self.ready():
            return

        now = self.getTime()
        self.update(now)

        if self.result and not self.result_printed:
            self.log.info(f"{self.stage.upper()} {self.getName()} {self.result}")
            self.result_printed = True

        if now >= self.next_report:
            self.report_devices()
            self.next_report = now + 0.5

    def update(self, now):
        # each task writes its own update
        pass

    def close(self):
        self.node.destroy_node()

    # ---------------- sensors ----------------

    def pose(self):
        x, y, z = self.gps.getValues()
        return x, y, z, self.imu.getRollPitchYaw()[2]

    def wheel_values(self):
        return [
            self.front_right_sensor.getValue(),
            self.front_left_sensor.getValue(),
            self.back_right_sensor.getValue(),
            self.back_left_sensor.getValue(),
        ]

    def arm_values(self):
        return [sensor.getValue() for sensor in self.arm_sensors]

    def finger_values(self):
        return [self.left_finger_sensor.getValue(), self.right_finger_sensor.getValue()]

    def ready(self):
        # sensors return nan before their first reading
        values = [*self.wheel_values(), *self.arm_values(), *self.finger_values(), *self.pose()]
        return all(math.isfinite(value) for value in values)

    def report_devices(self):
        payload = {
            "robot": self.getName(),
            "wheels": len(self.wheel_values()),
            "arm": len(self.arm_values()),
            "fingers": len(self.finger_values()),
        }
        self.report_publisher.publish(String(data=json.dumps(payload)))

        if not self.devices_printed:
            self.log.info(f"DEVICES_OK {payload}")
            self.devices_printed = True

    # ---------------- wheels ----------------

    def move_wheels(self, v_front_right, v_front_left, v_back_right, v_back_left):
        self.front_right_motor.setVelocity(v_front_right)
        self.front_left_motor.setVelocity(v_front_left)
        self.back_right_motor.setVelocity(v_back_right)
        self.back_left_motor.setVelocity(v_back_left)

    def move(self, forward, left, turn):
        # forward and left in m/s, turn in rad/s counterclockwise
        turn = WHEEL_OFFSET * turn
        self.move_wheels(
            (forward + left + turn) / WHEEL_RADIUS,
            (forward - left - turn) / WHEEL_RADIUS,
            (forward - left + turn) / WHEEL_RADIUS,
            (forward + left - turn) / WHEEL_RADIUS,
        )

    def stop(self):
        self.move_wheels(0.0, 0.0, 0.0, 0.0)

    def dock(self, target, speed=0.16):
        # one P correction toward (x, y, yaw), returns True when the robot is there
        x, y, _, yaw = self.pose()
        dx = target[0] - x
        dy = target[1] - y
        distance = math.hypot(dx, dy)
        turn_error = angle_error(target[2], yaw)

        if distance <= 0.008 and abs(turn_error) <= 0.020:
            self.stop()
            return True

        gain = min(Kp_MOVE, speed / max(distance, 0.001))
        forward, left = world_to_robot(dx, dy, yaw)
        turn = limit(Kp_TURN * turn_error, -MAX_TURN, MAX_TURN)
        self.move(forward * gain, left * gain, turn)
        return False

    # ---------------- arm ----------------

    def move_arm(self, target, synchronized=False):
        for motor, angle in zip(self.arm_motors, target):
            if not motor.getMinPosition() <= angle <= motor.getMaxPosition():
                raise ValueError(f"{motor.getName()} target {angle:.3f} is outside its joint limits")

        distances = [abs(angle - value) for angle, value in zip(target, self.arm_values())]
        longest = max(max(distances), 0.001)

        for motor, angle, distance in zip(self.arm_motors, target, distances):
            # with a cube over the plate all joints should arrive together
            if synchronized:
                motor.setVelocity(max(0.08, ARM_SPEED * distance / longest))
            else:
                motor.setVelocity(ARM_SPEED)
            motor.setPosition(angle)

    def arm_reached(self, target):
        return all(abs(value - angle) < 0.014 for value, angle in zip(self.arm_values(), target))

    def stop_arm(self):
        # hold the joints where they are and keep the gripper as it is
        for motor, value in zip(self.arm_motors, self.arm_values()):
            motor.setPosition(limit(value, motor.getMinPosition(), motor.getMaxPosition()))

    def holding(self):
        gap = sum(self.finger_values()) / 2
        return self.grasp_commanded and 0.006 < gap < 0.030

    def start_arm(self, point, pick, now, heading=0.0):
        # pick up or put down a cube in front of the robot
        x, y, z, yaw = self.pose()
        forward, left = world_to_robot(point[0] - x, point[1] - y, yaw)
        height = point[2] - z + GRIP_ABOVE_CENTER
        cube_heading = angle_error(heading, yaw)

        self.reset_arm(plate_move=False)
        try:
            grip = downward_pose(forward, left, height, cube_heading)
            hover = downward_pose(forward, left, height + 0.035, cube_heading)

            if pick:
                self.arm_moves = [
                    (hover, OPEN), (grip, OPEN),
                    (grip, CLOSED), (hover, CLOSED), (self.carry_pose, CLOSED),
                ]
            else:
                self.arm_moves = [
                    (hover, CLOSED), (grip, CLOSED),
                    (grip, OPEN), (hover, OPEN), (HOME, OPEN),
                ]
            self.send_arm_move(now)
        except ValueError as error:
            self.arm_error = str(error)

    def start_plate(self, slot, pick, now):
        # pick up or put down a cube on the rear plate of the robot
        x, y, center = PLATE_SLOTS[slot]
        height = center + GRIP_ABOVE_CENTER

        self.reset_arm(plate_move=True)
        try:
            grip = downward_pose(x, y, height + (0.0 if pick else 0.004), 0.0)
            hover = downward_pose(x, y, 0.109, 0.0, tilt=0.08)
            high = downward_pose(x, y, 0.181, 0.0, tilt=0.45)
            front_high = (0.0, *high[1:4], 0.0)

            before = OPEN if pick else CLOSED
            after = CLOSED if pick else OPEN
            self.arm_moves = [
                (front_high, before), (high, before), (hover, before), (grip, before),
                (grip, after), (hover, after), (high, after), (front_high, after),
                (self.carry_pose if pick else HOME, after),
            ]
            self.send_arm_move(now)
        except ValueError as error:
            self.arm_error = str(error)

    def reset_arm(self, plate_move):
        self.stop()
        self.plate_move = plate_move
        self.arm_moves = []
        self.arm_index = 0
        self.arm_done = False
        self.arm_error = None

    def send_arm_move(self, now):
        angles, gap = self.arm_moves[self.arm_index]
        # grasp_commanded still describes the previous move here
        carrying = self.grasp_commanded and gap == CLOSED
        self.move_arm(angles, synchronized=self.plate_move and carrying)
        self.left_finger.setPosition(gap)
        self.grasp_commanded = gap == CLOSED
        self.arm_started = now
        self.arm_deadline = now + 5.0

    def update_arm(self, now):
        if self.arm_done or self.arm_error or not self.arm_moves:
            return

        angles, gap = self.arm_moves[self.arm_index]
        if gap == CLOSED:
            fingers_ready = self.holding()
        else:
            fingers_ready = all(value > 0.023 for value in self.finger_values())

        if now > self.arm_deadline:
            condition = "hold" if gap == CLOSED else "open"
            fingers = tuple(round(value, 4) for value in self.finger_values())
            errors = tuple(round(value - angle, 3) for value, angle in zip(self.arm_values(), angles))
            self.arm_error = (
                f"arm move {self.arm_index} timed out ({condition}, fingers {fingers}, joint errors {errors})"
            )
        elif now - self.arm_started >= 0.7 and self.arm_reached(angles) and fingers_ready:
            self.arm_index += 1
            if self.arm_index == len(self.arm_moves):
                self.arm_done = True
            else:
                try:
                    self.send_arm_move(now)
                except ValueError as error:
                    self.arm_error = str(error)

    # ---------------- camera ----------------

    def pixel_color(self, image, column, row):
        # Webots stores each pixel as blue, green, red, alpha
        offset = 4 * (row * self.width + column)
        blue, green, red = image[offset:offset + 3]
        return color_of(red, green, blue)

    def tile_color(self):
        # the most common color in the 7x7 pixels at the center
        image = self.camera.getImage()
        if not image:
            return None

        colors = Counter()
        for row in range(self.height // 2 - 3, self.height // 2 + 4):
            for column in range(self.width // 2 - 3, self.width // 2 + 4):
                colors[self.pixel_color(image, column, row)] += 1

        color, count = colors.most_common(1)[0]
        return color if count >= 35 else None

    def look_for_cube(self, color, point):
        # average world position of the pixels with this color near the point
        image = self.camera.getImage()
        if not image:
            return None

        x, y, z, yaw = self.pose()
        camera_height = z + CAMERA_Z - point[2] - 0.025    # above the top of the cube
        meters_per_pixel = camera_height * 2 * math.tan(self.camera.getFov() / 2) / self.width

        found_x = []
        found_y = []
        for row in range(self.height):
            for column in range(self.width):
                if self.pixel_color(image, column, row) != color:
                    continue

                forward = CAMERA_FORWARD - (row - (self.height - 1) / 2) * meters_per_pixel
                left = -(column - (self.width - 1) / 2) * meters_per_pixel
                world_x = x + math.cos(yaw) * forward - math.sin(yaw) * left
                world_y = y + math.sin(yaw) * forward + math.cos(yaw) * left

                if math.hypot(world_x - point[0], world_y - point[1]) < 0.06:
                    found_x.append(world_x)
                    found_y.append(world_y)

        if len(found_x) < 8:
            return None
        return sum(found_x) / len(found_x), sum(found_y) / len(found_y), point[2]

    def read_tiles(self, now):
        # drive over the 8 tiles in order and save their colors
        if self.tile_error or len(self.tile_colors) == 8:
            return
        if self.tile_deadline == 0.0:
            self.tile_deadline = now + 28.0

        index = len(self.tile_colors)
        if now > self.tile_deadline:
            self.stop()
            self.tile_error = f"could not read tile {index + 1}"
        elif self.tile_settled is None:
            if self.dock((TILE_X[index], TILE_Y + CAMERA_FORWARD, -math.pi / 2)):
                self.tile_settled = now
        elif now - self.tile_settled >= 0.16:
            color = self.tile_color()
            if color is not None:
                self.tile_colors.append(color)
                self.tile_settled = None
                self.tile_deadline = now + 12.0


def limit(value, low, high):
    return max(low, min(high, value))


def angle_error(target, current):
    # shortest signed turn from current to target
    return (target - current + math.pi) % math.tau - math.pi


def world_to_robot(dx, dy, yaw):
    forward = math.cos(yaw) * dx + math.sin(yaw) * dy
    left = -math.sin(yaw) * dx + math.cos(yaw) * dy
    return forward, left


def downward_pose(x, y, z, cube_heading, tilt=0.0):
    # five joint angles that point the gripper down at (x, y, z) from the robot
    x -= ARM_ORIGIN_X
    arm_yaw = math.atan2(y, x)
    pitch = -math.pi + tilt

    # wrist position in the plane of the arm
    reach = math.hypot(x, y) - SHOULDER_OFFSET + WRIST_TO_GRIP * math.sin(pitch)
    height = z - SHOULDER_HEIGHT - WRIST_TO_GRIP * math.cos(pitch)

    # law of cosines for the two links
    cosine = (reach**2 + height**2 - UPPER_LINK**2 - LOWER_LINK**2) / (2 * UPPER_LINK * LOWER_LINK)
    if not -1.0 <= cosine <= 1.0:
        raise ValueError(f"unreachable grip point {(x + ARM_ORIGIN_X, y, z)}")

    bend = math.acos(cosine)
    shoulder = -math.atan2(reach, height) + math.atan2(
        LOWER_LINK * math.sin(bend),
        UPPER_LINK + LOWER_LINK * math.cos(bend),
    )
    elbow = -bend
    wrist = pitch - shoulder - elbow

    # a cube looks the same after a quarter turn, so use the smallest finger turn
    finger_yaw = (arm_yaw - cube_heading + math.pi / 4) % (math.pi / 2) - math.pi / 4
    return arm_yaw, shoulder, elbow, wrist, finger_yaw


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
    # tiles 1-4 are the cubes, tiles 5-8 are their zones
    if len(colors) != 8 or set(colors[:4]) != set(CUBE_COLORS):
        raise ValueError(f"expected each pickup color once, got {colors}")
    if any(color not in CUBE_COLORS for color in colors[4:]):
        raise ValueError(f"unrecognized destination in {colors}")
    return list(zip(colors[:4], colors[4:]))
