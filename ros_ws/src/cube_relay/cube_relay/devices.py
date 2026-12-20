"""Device names and units for the single-arm Webots R2025a youBot."""

import math


WHEEL_RADIUS = 0.05
WHEEL_OFFSET = 0.228 + 0.158


def angle_error(target, current):
    return (target - current + math.pi) % math.tau - math.pi


class YouBotDevices:
    def __init__(self, robot):
        self.robot = robot
        self.timestep = int(robot.getBasicTimeStep())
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
        device = self.robot.getDevice(name)
        if device is None:
            raise RuntimeError(f"{self.robot.getName()} is missing {name}")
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
