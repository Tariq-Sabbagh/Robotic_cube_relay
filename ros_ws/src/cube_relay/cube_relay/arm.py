"""One downward gripper approach, with position feedback between actions."""

import math

from .devices import angle_error


# Link geometry of the R2025a arm. The final length reaches the finger pads.
ARM_ORIGIN_X = 0.156
SHOULDER_OFFSET = 0.033
SHOULDER_HEIGHT = 0.147
UPPER_LINK = 0.155
LOWER_LINK = 0.135
WRIST_TO_GRIP = 0.202
GRIP_ABOVE_CENTER = 0.010
OPEN = 0.0245
# A held 50 mm cube leaves each finger near 0.0138. Closing just past that keeps the cube
# centered. With a much smaller target, both fingers push equally and slide sideways together.
CLOSED = 0.0115
HOLDING_GAP = (0.0125, 0.030)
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
        return self.grasp_commanded and HOLDING_GAP[0] < gap < HOLDING_GAP[1]

    def start(self, point, pick, now, heading=0.0):
        self.devices.stop()
        self.index = 0
        self.done = False
        self.error = None
        self.moves = []
        self.plate_move = False
        x, y, z, yaw = self.devices.pose()
        dx, dy = point[0] - x, point[1] - y
        forward = math.cos(yaw) * dx + math.sin(yaw) * dy
        left = -math.sin(yaw) * dx + math.cos(yaw) * dy
        try:
            grasp_height = point[2] - z + GRIP_ABOVE_CENTER
            cube_heading = angle_error(heading, yaw)
            grip = downward_pose(forward, left, grasp_height, cube_heading)
            hover = downward_pose(forward, left, grasp_height + 0.035, cube_heading)
            self.moves = [
                (hover, OPEN if pick else CLOSED, "open" if pick else "hold"),
                (grip, OPEN if pick else CLOSED, "open" if pick else "hold"),
                (grip, CLOSED if pick else OPEN, "hold" if pick else "open"),
                (hover, CLOSED if pick else OPEN, "hold" if pick else "open"),
                (CARRY if pick else HOME, CLOSED if pick else OPEN, "hold" if pick else "open"),
            ]
            self.command_move(now)
        except ValueError as error:
            self.error = str(error)

    def start_plate(self, slot, pick, now):
        """Move between the front carry pose and a slot on the stock rear plate."""
        self.devices.stop()
        self.index = 0
        self.done = False
        self.error = None
        self.moves = []
        self.plate_move = True
        x, y, center = PLATE_SLOTS[slot]
        try:
            grip = downward_pose(x, y, center + GRIP_ABOVE_CENTER + (0.0 if pick else 0.004), 0.0)
            hover = downward_pose(x, y, 0.109, 0.0, tilt=0.08)
            high = downward_pose(x, y, 0.181, 0.0, tilt=0.45)
            front_high = (0.0, *high[1:4], 0.0)
            before = (OPEN, "open") if pick else (CLOSED, "hold")
            after = (CLOSED, "hold") if pick else (OPEN, "open")
            self.moves = [
                (front_high, *before), (high, *before), (hover, *before), (grip, *before),
                (grip, *after), (hover, *after), (high, *after), (front_high, *after),
                (CARRY if pick else HOME, *after),
            ]
            self.command_move(now)
        except ValueError as error:
            self.error = str(error)

    def command_move(self, now):
        angles, gap, _ = self.moves[self.index]
        self.command_arm(angles, synchronized=self.plate_move and self.grasp_commanded and gap == CLOSED)
        self.gripper.setPosition(gap)
        self.grasp_commanded = gap == CLOSED
        self.started = now
        self.deadline = now + 5.0

    def step(self, now):
        if self.done or self.error or not self.moves:
            return
        angles, _, condition = self.moves[self.index]
        open_fingers = all(sensor.getValue() > 0.023 for sensor in self.fingers)
        fingers_ready = self.holding() if condition == "hold" else open_fingers
        if now > self.deadline:
            openings = tuple(round(sensor.getValue(), 4) for sensor in self.fingers)
            errors = tuple(
                round(sensor.getValue() - angle, 3)
                for sensor, angle in zip(self.devices.arm_sensors, angles)
            )
            self.error = f"arm move {self.index} timed out ({condition}, fingers {openings}, joint errors {errors})"
        elif now - self.started >= 0.7 and self.angles_reached(angles) and fingers_ready:
            self.index += 1
            if self.index == len(self.moves):
                self.done = True
            else:
                try:
                    self.command_move(now)
                except ValueError as error:
                    self.error = str(error)
