"""Arm geometry, gripper feedback and rear-plate moves."""

import math

from movement import angle_error, robot_offset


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
    def __init__(self, movement):
        self.movement = movement
        self.joints = [movement.device(f"arm{i}") for i in range(1, 6)]
        self.joint_sensors = [movement.sensor(f"arm{i}sensor") for i in range(1, 6)]
        self.fingers = [movement.sensor("finger::leftsensor"), movement.sensor("finger::rightsensor")]
        self.gripper = movement.device("finger::left")
        for joint in self.joints:
            joint.setVelocity(1.15)
        self.gripper.setVelocity(0.04)
        self.gripper.setAvailableForce(35)
        movement.device("finger::right").setAvailableForce(35)
        self.gripper.setPosition(OPEN)
        self.grasp_commanded = False
        self.plate_move = False
        self.moves = []
        self.index = 0
        self.deadline = 0.0
        self.started = 0.0
        self.done = False
        self.error = None

    def ready(self):
        return all(math.isfinite(sensor.getValue()) for sensor in self.joint_sensors + self.fingers)

    def command_arm(self, target, synchronized=False):
        for joint, angle in zip(self.joints, target):
            if not joint.getMinPosition() <= angle <= joint.getMaxPosition():
                raise ValueError(f"{joint.getName()} target {angle:.3f} is outside its joint limits")
        speeds = [1.15] * len(self.joints)
        if synchronized:
            # Coordinate the joints along each step of a loaded plate move.
            distances = [abs(angle - sensor.getValue()) for angle, sensor in zip(target, self.joint_sensors)]
            longest = max(max(distances), 0.001)
            speeds = [max(0.08, 1.15 * distance / longest) for distance in distances]
        for joint, angle, speed in zip(self.joints, target, speeds):
            joint.setVelocity(speed)
            joint.setPosition(angle)

    def angles_reached(self, target):
        return all(
            abs(sensor.getValue() - angle) < 0.014
            for sensor, angle in zip(self.joint_sensors, target)
        )

    def stop(self):
        # Freeze the joints without opening the gripper.
        for joint, sensor in zip(self.joints, self.joint_sensors):
            position = max(joint.getMinPosition(), min(joint.getMaxPosition(), sensor.getValue()))
            joint.setPosition(position)

    def holding(self):
        gap = sum(sensor.getValue() for sensor in self.fingers) / 2
        return self.grasp_commanded and 0.006 < gap < 0.030

    def start(self, point, pick, now, heading=0.0):
        self.movement.stop()
        x, y, z, yaw = self.movement.pose()
        forward, left = robot_offset(point[0] - x, point[1] - y, yaw)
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
        self.movement.stop()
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
                for sensor, angle in zip(self.joint_sensors, angles)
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
