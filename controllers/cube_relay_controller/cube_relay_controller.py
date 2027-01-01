"""Run the cube relay directly from Webots with ROS 2 coordination."""

import argparse
from collections import Counter
import json
import math
import re
import uuid

from controller import Robot

try:
    import rclpy
    from std_msgs.msg import String
except ImportError as error:
    raise SystemExit(
        "Source /opt/ros/jazzy/setup.bash in Bash or /opt/ros/jazzy/setup.zsh in Zsh, then open Webots."
    ) from error


# Arena positions in meters and headings in radians.
CUBE_STATIONS = {"yellow": -2.49, "red": -2.02, "green": -1.55, "blue": -1.08}
CUBE_COLORS = tuple(CUBE_STATIONS)
STATION_Y = 1.68
FLOOR_CUBE_Z = 0.025
PLATFORM_CUBE_Z = 0.145
NEAR_DOCK = (-1.075, 0.29, 0.0)
FAR_DOCK = (1.075, 0.29, math.pi)
NEAR_PAD = (-0.68, 0.29, PLATFORM_CUBE_Z)
FAR_PAD = (0.68, 0.29, PLATFORM_CUBE_Z)
TILE_X = (-2.63, -2.39, -2.15, -1.91, -1.67, -1.43, -1.19, -0.95)
TILE_Y = -2.12
CAMERA_FORWARD = 0.42
CAMERA_Z = 0.24
ZONE_CENTERS = {
    "yellow": (1.79, 1.75),
    "red": (2.41, 1.75),
    "green": (1.79, 1.13),
    "blue": (2.41, 1.13),
}
ZONE_SLOT_X = (0.0, -0.095, 0.100, -0.177)
NEAR_LOOK = (NEAR_PAD[0] + CAMERA_FORWARD, NEAR_PAD[1], math.pi)
FAR_LOOK = (FAR_PAD[0] + CAMERA_FORWARD, FAR_PAD[1], math.pi)
RELAY_NEAR = (-0.32, NEAR_PAD[1], math.pi)
RELAY_FAR = (0.32, FAR_PAD[1], 0.0)
WEST_CROSSING = (-1.32, -1.54, 0.0)
EAST_CROSSING = (1.32, -1.54, math.pi)


def destination_point(jobs, index):
    """Give repeated destination colors separate spots inside the same zone."""
    zone = jobs[index - 1][1]
    occurrence = sum(previous_zone == zone for _, previous_zone in jobs[:index - 1])
    x, y = ZONE_CENTERS[zone]
    return x + ZONE_SLOT_X[occurrence], y, FLOOR_CUBE_Z


def placement_route(point):
    x, y, _ = point
    if y > 1.5:
        return [(1.34, 0.66, -math.pi / 2), (1.34, 2.11, -math.pi / 2), (x, y + 0.36, -math.pi / 2)]
    return [(1.34, 0.66, math.pi / 2), (x, 0.66, math.pi / 2), (x, y - 0.36, math.pi / 2)]


# Drive the base using GPS and heading feedback.
WHEEL_RADIUS = 0.05
WHEEL_OFFSET = 0.228 + 0.158


def angle_error(target, current):
    return (target - current + math.pi) % math.tau - math.pi


class YouBot(Robot):
    def __init__(self):
        super().__init__()
        self.timestep = int(self.getBasicTimeStep())
        self.wheels = [self.device(f"wheel{i}") for i in range(1, 5)]
        self.wheel_sensors = [self.sensor(f"wheel{i}sensor") for i in range(1, 5)]
        self.arm = [self.device(f"arm{i}") for i in range(1, 6)]
        self.arm_sensors = [self.sensor(f"arm{i}sensor") for i in range(1, 6)]
        self.gripper = self.device("finger::left")
        self.other_finger = self.device("finger::right")
        self.finger_sensors = [
            self.sensor("finger::leftsensor"),
            self.sensor("finger::rightsensor"),
        ]
        self.gps = self.sensor("base_gps")
        self.imu = self.sensor("base_imu")
        for motor in self.wheels:
            motor.setPosition(float("inf"))
        self.stop()

    def device(self, name):
        device = self.getDevice(name)
        if device is None:
            raise RuntimeError(f"{self.getName()} is missing {name}")
        return device

    def sensor(self, name):
        sensor = self.device(name)
        sensor.enable(self.timestep)
        return sensor

    def stop(self):
        for motor in self.wheels:
            motor.setVelocity(0.0)

    def pose(self):
        x, y, z = self.gps.getValues()
        return x, y, z, self.imu.getRollPitchYaw()[2]

    def drive(self, forward, left, turn):
        """Command body-frame m/s and counterclockwise radians per second."""
        turn = WHEEL_OFFSET * turn
        velocities = (
            forward + left + turn,
            forward - left - turn,
            forward - left + turn,
            forward + left - turn,
        )
        for motor, velocity in zip(self.wheels, velocities):
            motor.setVelocity(velocity / WHEEL_RADIUS)

    def dock(self, target, speed=0.16):
        """Take one feedback step toward a world-frame (x, y, yaw) dock."""
        x, y, _, yaw = self.pose()
        dx, dy = target[0] - x, target[1] - y
        distance = math.hypot(dx, dy)
        turn_error = angle_error(target[2], yaw)
        if distance <= 0.008 and abs(turn_error) <= 0.020:
            self.stop()
            return True

        gain = min(3.0, speed / max(distance, 0.001))
        forward = (math.cos(yaw) * dx + math.sin(yaw) * dy) * gain
        left = (-math.sin(yaw) * dx + math.cos(yaw) * dy) * gain
        turn = max(-0.65, min(0.65, 2.4 * turn_error))
        self.drive(forward, left, turn)
        return False

    def read_positions(self):
        """Return wheel and arm angles in radians and finger positions in meters."""
        return (
            [sensor.getValue() for sensor in self.wheel_sensors],
            [sensor.getValue() for sensor in self.arm_sensors],
            [sensor.getValue() for sensor in self.finger_sensors],
        )

    def ready(self):
        measurements = (*self.read_positions(), self.pose())
        return all(math.isfinite(value) for values in measurements for value in values)


# Arm geometry, grasping and rear-plate moves.
# Link geometry of the R2025a arm. The final length reaches the finger pads.
ARM_ORIGIN_X = 0.156
SHOULDER_OFFSET = 0.033
SHOULDER_HEIGHT = 0.147
UPPER_LINK = 0.155
LOWER_LINK = 0.135
WRIST_TO_GRIP = 0.202
GRIP_ABOVE_CENTER = 0.010
OPEN = 0.0245
CLOSED = 0.001
PLATE_SLOTS = ((-0.068, 0.054, 0.0735), (-0.068, -0.054, 0.0735))


def downward_pose(x, y, z, cube_heading, tilt=0.0):
    """Convert a point relative to the robot into five joint angles."""
    x -= ARM_ORIGIN_X
    arm_yaw = math.atan2(y, x)
    pitch = -math.pi + tilt
    reach = math.hypot(x, y) - SHOULDER_OFFSET + WRIST_TO_GRIP * math.sin(pitch)
    height = z - SHOULDER_HEIGHT - WRIST_TO_GRIP * math.cos(pitch)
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
    # A cube has the same gripping faces after any quarter-turn.
    finger_yaw = (arm_yaw - cube_heading + math.pi / 4) % (math.pi / 2) - math.pi / 4
    return arm_yaw, shoulder, elbow, wrist, finger_yaw


CARRY = downward_pose(0.35, 0.0, 0.095, 0.0)
HOME = (0.0, 0.0, 0.0, 0.0, 0.0)


class Arm:
    def __init__(self, devices):
        self.devices = devices
        self.joints = devices.arm
        self.fingers = devices.finger_sensors
        self.gripper = devices.gripper
        for joint in self.joints:
            joint.setVelocity(1.15)
        self.gripper.setVelocity(0.04)
        self.gripper.setAvailableForce(35)
        devices.other_finger.setAvailableForce(35)
        self.gripper.setPosition(OPEN)
        self.grasp_commanded = False
        self.plate_move = False
        self.moves = []
        self.index = 0
        self.deadline = 0.0
        self.started = 0.0
        self.done = False
        self.error = None

    def command_arm(self, target, synchronized=False):
        for joint, angle in zip(self.joints, target):
            if not joint.getMinPosition() <= angle <= joint.getMaxPosition():
                raise ValueError(f"{joint.getName()} target {angle:.3f} is outside its joint limits")
        distances = [abs(angle - sensor.getValue()) for angle, sensor in zip(target, self.devices.arm_sensors)]
        longest = max(max(distances), 0.001)
        for joint, angle, distance in zip(self.joints, target, distances):
            # Coordinate the joints along each step of a loaded plate move.
            joint.setVelocity(max(0.08, 1.15 * distance / longest) if synchronized else 1.15)
            joint.setPosition(angle)

    def angles_reached(self, target):
        return all(
            abs(sensor.getValue() - angle) < 0.014
            for sensor, angle in zip(self.devices.arm_sensors, target)
        )

    def stop(self):
        # Freeze the joints without opening the gripper.
        for joint, sensor in zip(self.joints, self.devices.arm_sensors):
            position = max(joint.getMinPosition(), min(joint.getMaxPosition(), sensor.getValue()))
            joint.setPosition(position)

    def holding(self):
        gap = sum(sensor.getValue() for sensor in self.fingers) / 2
        return self.grasp_commanded and 0.006 < gap < 0.030

    def start(self, point, pick, now, heading=0.0):
        self.devices.stop()
        x, y, z, yaw = self.devices.pose()
        dx, dy = point[0] - x, point[1] - y
        forward = math.cos(yaw) * dx + math.sin(yaw) * dy
        left = -math.sin(yaw) * dx + math.cos(yaw) * dy
        try:
            grasp_height = point[2] - z + GRIP_ABOVE_CENTER
            cube_heading = angle_error(heading, yaw)
            grip = downward_pose(forward, left, grasp_height, cube_heading)
            hover = downward_pose(forward, left, grasp_height + 0.035, cube_heading)
            self.start_moves([hover], grip, pick, now)
        except ValueError as error:
            self.done = False
            self.error = str(error)

    def start_plate(self, slot, pick, now):
        """Move between the front carry pose and a slot on the stock rear plate."""
        self.devices.stop()
        x, y, center = PLATE_SLOTS[slot]
        try:
            grip = downward_pose(x, y, center + GRIP_ABOVE_CENTER + (0.0 if pick else 0.004), 0.0)
            hover = downward_pose(x, y, 0.109, 0.0, tilt=0.08)
            high = downward_pose(x, y, 0.181, 0.0, tilt=0.45)
            front_high = (0.0, *high[1:4], 0.0)
            self.start_moves([front_high, high, hover], grip, pick, now, plate_move=True)
        except ValueError as error:
            self.done = False
            self.error = str(error)

    def start_moves(self, approach, grip, pick, now, plate_move=False):
        """Approach, close or open the jaws, then reverse the approach."""
        before = OPEN if pick else CLOSED
        after = CLOSED if pick else OPEN
        self.moves = [(pose, before) for pose in approach]
        self.moves.extend([(grip, before), (grip, after)])
        self.moves.extend((pose, after) for pose in reversed(approach))
        self.moves.append((CARRY if pick else HOME, after))
        self.index = 0
        self.done = False
        self.error = None
        self.plate_move = plate_move
        self.command_move(now)

    def command_move(self, now):
        angles, gap = self.moves[self.index]
        self.command_arm(angles, synchronized=self.plate_move and self.grasp_commanded and gap == CLOSED)
        self.gripper.setPosition(gap)
        self.grasp_commanded = gap == CLOSED
        self.started = now
        self.deadline = now + 5.0

    def step(self, now):
        if self.done or self.error or not self.moves:
            return self.done
        angles, gap = self.moves[self.index]
        if gap == CLOSED:
            fingers_ready = self.holding()
        else:
            fingers_ready = all(sensor.getValue() > 0.023 for sensor in self.fingers)
        if now > self.deadline:
            openings = tuple(round(sensor.getValue(), 4) for sensor in self.fingers)
            errors = tuple(
                round(sensor.getValue() - angle, 3)
                for sensor, angle in zip(self.devices.arm_sensors, angles)
            )
            self.error = f"arm move {self.index} timed out (fingers {openings}, joint errors {errors})"
        elif now - self.started >= 0.7 and self.angles_reached(angles) and fingers_ready:
            self.index += 1
            if self.index == len(self.moves):
                self.done = True
            else:
                try:
                    self.command_move(now)
                except ValueError as error:
                    self.error = str(error)
        return self.done


# Recognize tile colors and locate a cube in the camera image.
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
    def __init__(self, devices):
        self.devices = devices
        self.camera = devices.device("color_camera")
        self.camera.enable(4 * devices.timestep)
        self.width = self.camera.getWidth()
        self.height = self.camera.getHeight()

    def pixels(self, image):
        for row in range(self.height):
            for column in range(self.width):
                yield column, row, self.pixel_color(image, column, row)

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
        x, y, z, yaw = self.devices.pose()
        # Use the cube's top plane to convert pixels to ground offsets.
        meters_per_pixel = (z + CAMERA_Z - point[2] - 0.025) * (
            2 * math.tan(self.camera.getFov() / 2) / self.width
        )
        samples = []
        for column, row, observed in self.pixels(image):
            if observed != color:
                continue
            forward = CAMERA_FORWARD - (row - (self.height - 1) / 2) * meters_per_pixel
            left = -(column - (self.width - 1) / 2) * meters_per_pixel
            world_x = x + math.cos(yaw) * forward - math.sin(yaw) * left
            world_y = y + math.sin(yaw) * forward + math.cos(yaw) * left
            if math.hypot(world_x - point[0], world_y - point[1]) < 0.06:
                samples.append((world_x, world_y))
        if len(samples) < 8:
            return None
        return (
            sum(sample[0] for sample in samples) / len(samples),
            sum(sample[1] for sample in samples) / len(samples),
            point[2],
        )


# The two ROS topics carry the current handoff status.
PHASES = {
    "start", "ready", "offered", "accepted", "far_dock",
    "presented", "received", "clear", "complete", "fault",
    "pair_offered", "pair_accepted", "pair_far_dock", "pair_presented", "pair_received",
}


def read_status(raw):
    try:
        status = json.loads(raw)
        run, index, color, phase = (status[key] for key in ("run", "index", "color", "phase"))
    except (ValueError, KeyError, TypeError):
        return None
    if not isinstance(run, str) or not re.fullmatch(r"[a-f0-9]{32}", run):
        return None
    if type(index) is not int or not 0 <= index <= 4:
        return None
    if not isinstance(color, str) or color not in (*CUBE_COLORS, ""):
        return None
    if not isinstance(phase, str) or phase not in PHASES:
        return None
    return status


class Radio:
    def __init__(self, node, role):
        self.latest = None
        self.last_sent = None
        self.next_send = 0.0
        self.publisher = node.create_publisher(String, f"/cube_relay/robot{role}/status", 10)
        self.subscription = node.create_subscription(
            String, f"/cube_relay/robot{3 - role}/status", self.receive, 10
        )

    def receive(self, message):
        status = read_status(message.data)
        if status is not None:
            self.latest = status

    def matches(self, run, index, phase, color=None):
        status = self.latest
        return bool(
            status and status["run"] == run and status["index"] == index
            and status["phase"] == phase and (color is None or status["color"] == color)
        )

    def send(self, run, index, color, phase, now):
        current = (run, index, color, phase)
        if current != self.last_sent or now >= self.next_send:
            payload = dict(zip(("run", "index", "color", "phase"), current))
            self.publisher.publish(String(data=json.dumps(payload)))
            self.next_send = now + 0.28
            self.last_sent = current


# Both robots use the same mission. Their names select the role.
PAIR_INDEX = 2
PAD_OFFSET = 0.09


def pair_pad(near, slot):
    """Two side-by-side drop spots on each edge of the raised platform."""
    x, y, z = NEAR_PAD if near else FAR_PAD
    return x, y + (-PAD_OFFSET if slot == 0 else PAD_OFFSET), z


def facing_dock(point, heading, reach):
    """Base stop for a gripper that faces east or west."""
    return point[0] - math.cos(heading) * reach, point[1], heading


class Mission:
    def __init__(self, robot, node, stage, cargo):
        self.robot = robot
        self.log = node.get_logger()
        self.role = 1 if robot.getName() == "robot_1" else 2
        self.total = 1 if stage == "one" else 4
        self.pair = stage == "bonus"
        self.cargo = cargo
        self.offer_timeout = 290.0 if self.pair else 150.0
        self.arm = Arm(robot)
        self.camera = Camera(robot)
        self.radio = Radio(node, self.role)

        self.run_id = uuid.uuid4().hex if self.role == 1 else None
        self.outgoing = (0, "", "start")
        self.state = "read board" if self.role == 1 else "wait for start"
        self.deadline = 110.0
        self.route_index = 0
        self.arrived_at = None
        self.result = None

        self.tiles = []
        self.tile_arrival = None
        self.tile_deadline = None
        self.jobs = []
        self.index = 1
        self.color = ""
        self.zone = ""
        self.cube_position = None
        self.unused_stations = list(CUBE_STATIONS.values())
        self.stations_to_check = []
        self.station_read_until = 0.0

        self.on_plate = set()
        self.delivery_entry = []

    def go(self, state, now, timeout=65.0):
        self.state = state
        self.deadline = now + timeout
        self.route_index = 0
        self.arrived_at = None
        self.log.info(f"STATE robot_{self.role} {self.index} {state}")

    def report(self, phase, color=""):
        self.outgoing = (self.index, color, phase)

    def report_handoff(self, phase):
        if self.pair:
            self.report("pair_" + phase)
        else:
            self.report(phase, self.color)

    def peer_handoff(self, phase):
        if self.pair:
            return self.radio.matches(self.run_id, PAIR_INDEX, "pair_" + phase, "")
        return self.radio.matches(self.run_id, self.index, phase, self.color)

    def fail(self, reason):
        self.robot.stop()
        self.arm.stop()
        self.report("fault", self.color)
        self.result = f"FAIL {self.state}: {reason}"

    def finish(self):
        self.robot.stop()
        self.result = f"PASS {self.total} cube(s)"

    def drive(self, targets, now, speed=0.20, loaded=False):
        """Follow one base target at a time and let the pose settle at each one."""
        if loaded and not self.arm.holding():
            self.fail("gripper feedback indicates a lost cube")
            return False
        if self.arrived_at is None:
            if self.robot.dock(targets[self.route_index], speed):
                self.arrived_at = now
            return False
        if now - self.arrived_at < 0.20:
            return False
        self.arrived_at = None
        self.route_index += 1
        return self.route_index == len(targets)

    def read_board(self, now):
        """Move the camera over each of the eight tiles and wait for a clear color."""
        if len(self.tiles) == 8:
            return True
        if self.tile_deadline is None:
            self.tile_deadline = now + 28.0
        tile = len(self.tiles)
        if now > self.tile_deadline:
            self.fail(f"could not read tile {tile + 1}")
        elif self.tile_arrival is None:
            if self.robot.dock((TILE_X[tile], TILE_Y + CAMERA_FORWARD, -math.pi / 2)):
                self.tile_arrival = now
        elif now - self.tile_arrival >= 0.16:
            color = self.camera.tile_color()
            if color is not None:
                self.tiles.append(color)
                self.tile_arrival = None
                self.tile_deadline = now + 12.0
        return len(self.tiles) == 8

    def start_pickup(self, now):
        self.color, self.zone = self.jobs[self.index - 1]
        self.stations_to_check = self.unused_stations.copy()
        first_station = CUBE_STATIONS[self.color]
        if first_station in self.stations_to_check:
            self.stations_to_check.remove(first_station)
            self.stations_to_check.insert(0, first_station)
        self.go("look at station", now)

    def see_cube(self, point, next_state, now):
        position = self.camera.cube_position(self.color, point)
        if position is None:
            return False
        self.cube_position = position
        self.go(next_state, now)
        return True

    def start_pair_pad(self, state, near, picking, now):
        """Prepare to load or unload both cubes at one platform edge."""
        self.pad_near = near
        self.pad_pick = picking
        # In split mode the held cube must be set down before retrieving the plate cube.
        self.pad_slots = [0, 1] if picking or self.cargo == "plate" else [1, 0]
        self.pad_step = "look" if picking else "dock"
        self.go(state, now, 115.0)

    def next_pad_slot(self):
        self.pad_slots.pop(0)
        self.route_index = 0
        self.arrived_at = None
        self.pad_step = "look" if self.pad_pick else "dock"
        return not self.pad_slots

    def step_pair_pad(self, now):
        """Look, dock and handle one cube at a time, keeping both in the batch."""
        slot = self.pad_slots[0]
        point = pair_pad(self.pad_near, slot)
        if self.role == 1:
            heading = 0.0 if self.pad_near else math.pi
            reach = 0.395
        else:
            heading = math.pi if self.pad_near else 0.0
            reach = 0.36

        if self.pad_step == "look":
            if self.drive([facing_dock(point, heading, 0.42)], now, 0.12):
                self.route_index = 0
                self.pad_step = "find"
        elif self.pad_step == "find":
            colors = (self.jobs[slot][0],) if self.role == 1 else CUBE_COLORS
            for color in colors:
                position = self.camera.cube_position(color, point)
                if position is not None:
                    self.cube_position = position
                    self.pad_step = "dock"
                    break
        elif self.pad_step == "dock":
            holding_for_placement = not self.pad_pick and slot not in self.on_plate
            if self.drive([facing_dock(point, heading, reach)], now, 0.12, loaded=holding_for_placement):
                if self.pad_pick:
                    self.arm.start(self.cube_position, True, now)
                    self.pad_step = "pick"
                elif slot in self.on_plate:
                    self.arm.start_plate(slot, True, now)
                    self.pad_step = "retrieve"
                else:
                    self.arm.start(point, False, now)
                    self.pad_step = "place"
        elif self.arm.step(now):
            if self.pad_step == "pick" and (slot == 0 or self.cargo == "plate"):
                self.arm.start_plate(slot, False, now)
                self.pad_step = "store"
            elif self.pad_step == "retrieve":
                self.on_plate.remove(slot)
                self.arm.start(point, False, now)
                self.pad_step = "place"
            else:
                if self.pad_step == "store":
                    self.on_plate.add(slot)
                return self.next_pad_slot()
        return False

    def start_pair_delivery(self, now):
        self.index = 1
        self.color, self.zone = self.jobs[0]
        self.delivery_entry = []
        self.go("deliver", now)

    def step_robot_1(self, now):
        # Read the task and collect the requested cube from a visually verified station.
        if self.state == "read board":
            if self.read_board(now) and self.radio.matches(self.run_id, 1, "ready"):
                try:
                    self.jobs = jobs_from_tiles(self.tiles)
                except ValueError as error:
                    self.fail(str(error))
                    return
                self.log.info(f"BOARD {self.jobs}")
                self.start_pickup(now)
        elif self.state == "look at station":
            x = self.stations_to_check[0]
            if self.drive([(x, STATION_Y - CAMERA_FORWARD, math.pi / 2)], now):
                self.station_read_until = now + 1.0
                self.go("verify station cube", now)
        elif self.state == "verify station cube":
            x = self.stations_to_check[0]
            if self.see_cube((x, STATION_Y, FLOOR_CUBE_Z), "dock at cube", now):
                self.unused_stations.remove(x)
            elif now >= self.station_read_until:
                self.stations_to_check.pop(0)
                if self.stations_to_check:
                    self.go("look at station", now)
                else:
                    self.fail(f"could not find {self.color} at a pickup station")
        elif self.state == "dock at cube":
            x, y, _ = self.cube_position
            if self.drive([(x, y - 0.36, math.pi / 2)], now, 0.12):
                self.arm.start(self.cube_position, True, now)
                self.go("pick", now)
        elif self.state == "pick":
            if self.arm.step(now):
                if not self.pair:
                    self.go("near dock", now)
                elif self.index == PAIR_INDEX and self.cargo == "split":
                    self.start_pair_pad("offer", near=True, picking=False, now=now)
                else:
                    self.arm.start_plate(self.index - 1, False, now)
                    self.go("store picked cube", now)
        elif self.state == "store picked cube":
            if self.arm.step(now):
                self.on_plate.add(self.index - 1)
                if self.index == 1:
                    self.index = PAIR_INDEX
                    self.start_pickup(now)
                else:
                    self.start_pair_pad("offer", near=True, picking=False, now=now)

        # Offer the load and cross only when Robot 2 accepts it.
        elif self.state == "near dock":
            if self.drive([NEAR_DOCK], now, 0.14, loaded=True):
                self.arm.start(NEAR_PAD, False, now)
                self.go("offer", now)
        elif self.state == "offer":
            ready = self.step_pair_pad(now) if self.pair else self.arm.step(now)
            if ready:
                self.go("clear near handoff", now)
        elif self.state == "clear near handoff":
            if self.drive([(-1.31, NEAR_PAD[1], 0.0)], now, 0.12):
                self.report_handoff("offered")
                self.go("wait for acceptance", now)
        elif self.state == "wait for acceptance":
            if self.peer_handoff("accepted"):
                if self.on_plate or self.arm.holding():
                    self.fail("crossing requires an empty plate and gripper")
                else:
                    self.go("cross empty", now)
        elif self.state == "cross empty":
            if self.drive([WEST_CROSSING, EAST_CROSSING, FAR_LOOK], now):
                self.report_handoff("far_dock")
                self.go("wait for returned load", now)
        elif self.state == "wait for returned load":
            if self.peer_handoff("presented"):
                if self.pair:
                    self.start_pair_pad("receive", near=False, picking=True, now=now)
                else:
                    self.see_cube(FAR_PAD, "far dock", now)
        elif self.state == "far dock":
            if self.drive([FAR_DOCK], now, 0.12):
                self.arm.start(self.cube_position, True, now)
                self.go("receive", now)
        elif self.state == "receive":
            ready = self.step_pair_pad(now) if self.pair else self.arm.step(now)
            if ready:
                self.report_handoff("received")
                self.go("carry pair away" if self.pair else "deliver", now)

        # Deliver in board order. The first two share one crossing in bonus mode.
        elif self.state == "carry pair away":
            if self.drive([(1.36, 0.66, math.pi / 2)], now, 0.12, loaded=self.cargo == "split"):
                if self.cargo == "split":
                    self.arm.start_plate(1, False, now)
                    self.go("store second cube", now)
                else:
                    self.start_pair_delivery(now)
        elif self.state == "store second cube":
            if self.arm.step(now):
                self.on_plate.add(1)
                self.start_pair_delivery(now)
        elif self.state == "deliver":
            point = destination_point(self.jobs, self.index)
            route = placement_route(point)
            if self.pair:
                if self.drive(self.delivery_entry + route, now, 0.13):
                    self.arm.start_plate(self.index - 1, True, now)
                    self.go("retrieve for delivery", now)
            elif self.drive(route, now, 0.14, loaded=True):
                self.arm.start(point, False, now)
                self.go("place", now)
        elif self.state == "retrieve for delivery":
            if self.arm.step(now):
                self.on_plate.remove(self.index - 1)
                self.arm.start(destination_point(self.jobs, self.index), False, now)
                self.go("place", now)
        elif self.state == "place":
            if self.arm.step(now):
                self.log.info(f"DELIVERED {self.index} {self.color} -> {self.zone}")
                if self.index == self.total:
                    self.go("finish", now)
                elif self.pair and self.index == 1:
                    route = placement_route(destination_point(self.jobs, self.index))
                    self.delivery_entry = list(reversed(route[:-1]))
                    self.index = PAIR_INDEX
                    self.color, self.zone = self.jobs[1]
                    self.go("deliver", now)
                else:
                    self.go("return empty", now)
        elif self.state == "return empty":
            route = placement_route(destination_point(self.jobs, self.index))
            if self.drive([*reversed(route[:-1]), EAST_CROSSING, WEST_CROSSING], now):
                self.go("wait for next cube", now)
        elif self.state == "wait for next cube":
            if self.radio.matches(self.run_id, self.index + 1, "ready"):
                self.index += 1
                self.pair = False
                self.start_pickup(now)
        elif self.state == "finish":
            if self.radio.matches(self.run_id, self.index, "clear"):
                self.report("complete", self.color)
                self.finish()

    def step_robot_2(self, now):
        if self.state == "wait for start":
            start = self.radio.latest
            if start and start["phase"] == "start" and start["index"] == 0:
                self.run_id = start["run"]
                self.report("ready")
                self.go("near observation dock", now)
        elif self.state == "near observation dock":
            if self.drive([(0, 0.10, math.pi), NEAR_LOOK], now, 0.12):
                self.report("ready")
                self.go("wait for offer", now, self.offer_timeout)

        # The driving and ROS sequence is shared by the single cube and the pair.
        elif self.state == "wait for offer":
            if self.pair:
                if self.peer_handoff("offered"):
                    self.index = PAIR_INDEX
                    self.start_pair_pad("accept", near=True, picking=True, now=now)
            elif self.radio.matches(self.run_id, self.index, "offered"):
                self.color = self.radio.latest["color"]
                self.see_cube(NEAR_PAD, "near dock", now)
        elif self.state == "near dock":
            if self.drive([RELAY_NEAR], now, 0.12):
                self.arm.start(self.cube_position, True, now)
                self.go("accept", now)
        elif self.state == "accept":
            ready = self.step_pair_pad(now) if self.pair else self.arm.step(now)
            if ready:
                self.report_handoff("accepted")
                self.go("relay on platform", now)
        elif self.state == "relay on platform":
            speed = 0.10 if self.pair else 0.12
            carrying_in_gripper = not self.pair or self.cargo == "split"
            if self.drive([(0, 0.12, 0.0), RELAY_FAR], now, speed, loaded=carrying_in_gripper):
                self.go("wait for far dock", now)
        elif self.state == "wait for far dock":
            if self.peer_handoff("far_dock"):
                if self.pair:
                    self.start_pair_pad("present", near=False, picking=False, now=now)
                else:
                    self.arm.start(FAR_PAD, False, now)
                    self.go("present", now)
        elif self.state == "present":
            ready = self.step_pair_pad(now) if self.pair else self.arm.step(now)
            if ready:
                self.go("clear far handoff", now)
        elif self.state == "clear far handoff":
            if self.drive([(0.10, FAR_PAD[1], 0.0)], now, 0.12):
                self.report_handoff("presented")
                self.go("wait for receipt", now)
        elif self.state == "wait for receipt":
            if self.peer_handoff("received"):
                self.go("reset relay", now)
        elif self.state == "reset relay":
            if self.index == self.total:
                if self.drive([(0, 0, math.pi)], now, 0.12):
                    self.report("clear")
                    self.go("wait for completion", now)
            elif self.drive([(0, 0.10, math.pi), NEAR_LOOK], now, 0.12):
                self.index += 1
                self.pair = False
                self.report("ready")
                self.go("wait for offer", now, self.offer_timeout)
        elif self.state == "wait for completion":
            if self.radio.matches(self.run_id, self.index, "complete", self.color):
                self.finish()

    def step(self, now):
        if self.run_id is not None:
            self.radio.send(self.run_id, *self.outgoing, now)
        if self.result or now < 0.5:
            return
        if self.radio.latest and self.radio.latest["run"] == self.run_id and self.radio.latest["phase"] == "fault":
            self.fail("peer reported a fault")
        elif now > self.deadline:
            self.fail("timed out")
        elif self.arm.error:
            self.fail(self.arm.error)
        elif self.role == 1:
            self.step_robot_1(now)
        else:
            self.step_robot_2(now)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("stage", nargs="?", default="relay", choices=["relay", "bonus", "one"])
    parser.add_argument("cargo", nargs="?", default="plate", choices=["plate", "split"])
    args = parser.parse_args()

    robot = YouBot()
    name = robot.getName()
    if name not in ("robot_1", "robot_2"):
        raise SystemExit("Set the youBot names to robot_1 and robot_2 in the Webots Scene Tree.")

    rclpy.init(args=[])
    node = rclpy.create_node(f"{name}_relay")
    mission = Mission(robot, node, args.stage, args.cargo)
    devices = node.create_publisher(String, f"/cube_relay/{name}/devices", 1)
    counts = {
        "robot": name, "wheels": len(robot.wheels), "arm": len(robot.arm), "fingers": len(robot.finger_sensors),
    }
    next_report = 0.0
    printed_result = False
    try:
        while robot.step(robot.timestep) != -1:
            if not robot.ready():
                continue
            now = robot.getTime()
            rclpy.spin_once(node, timeout_sec=0)
            mission.step(now)
            if now >= next_report:
                if next_report == 0.0:
                    node.get_logger().info(f"DEVICES_OK {counts}")
                devices.publish(String(data=json.dumps(counts)))
                next_report = now + 0.5
            if mission.result and not printed_result:
                node.get_logger().info(f"{args.stage.upper()} {name} {mission.result}")
                printed_result = True
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
