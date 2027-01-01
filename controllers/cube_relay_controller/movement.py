"""Wheel commands, pose feedback and waypoint navigation."""

import math


WHEEL_RADIUS = 0.05
WHEEL_OFFSET = 0.228 + 0.158


def angle_error(target, current):
    return (target - current + math.pi) % math.tau - math.pi


def robot_offset(dx, dy, yaw):
    """Convert a world offset into forward and left offsets for the robot."""
    cosine, sine = math.cos(yaw), math.sin(yaw)
    return cosine * dx + sine * dy, -sine * dx + cosine * dy


class Movement:
    def __init__(self, robot):
        self.robot = robot
        self.timestep = int(robot.getBasicTimeStep())
        self.wheels = [self.device(f"wheel{i}") for i in range(1, 5)]
        self.wheel_sensors = [self.sensor(f"wheel{i}sensor") for i in range(1, 5)]
        self.gps = self.sensor("base_gps")
        self.imu = self.sensor("base_imu")
        self.reset_route()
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
        forward, left = robot_offset(dx, dy, yaw)
        turn = max(-0.65, min(0.65, 2.4 * turn_error))
        self.drive(forward * gain, left * gain, turn)
        return False

    def reset_route(self):
        self.waypoint = 0
        self.arrived_at = None

    def follow(self, targets, now, speed=0.20, settle=0.20):
        """Follow a route over several ticks and wait briefly at each stop."""
        if self.waypoint == len(targets):
            return True
        if self.arrived_at is None:
            if self.dock(targets[self.waypoint], speed):
                self.arrived_at = now
        elif now - self.arrived_at >= settle:
            self.waypoint += 1
            self.arrived_at = None
        return self.waypoint == len(targets)

    def ready(self):
        return all(math.isfinite(value) for value in self.pose()) and all(
            math.isfinite(sensor.getValue()) for sensor in self.wheel_sensors
        )
